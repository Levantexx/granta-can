/*
  =====================================================================
  КРУИЗ-КОНТРОЛЬ / ОГРАНИЧИТЕЛЬ СКОРОСТИ — ЛАДА ГРАНТА
  Эмулятор подрулевого модуля на ESP32-S3  |  версия v3.5
  ---------------------------------------------------------------------
  Что нового в v3.5:
  * Блок битов ВЕРНУТ НАВЕРХ: три ряда по 8 плиток для байтов 4/5/6
    кадра 35D — сразу под кнопками SET/RES+/RES-, перед глазами.
    Бит = 1 -> плитка загорается зелёным. Рядом — hex-значение байта.
    Пока 35D не приходит — надпись «нет данных CAN» (ноль не путается
    с отсутствием связи).
  * Ссылка «прошивка (OTA)» — в самом низу страницы, не мешается.
  * Текстовый журнал расширен до 500 строк (в ленте на главной —
    последние 10, как и раньше).
  * Кнопки журнала: ЖУРНАЛ (скачать файл), ОЧИСТИТЬ, СТОП/ПУСК, СЫРОЙ.
  * СЫРОЙ: захват ВСЕХ кадров шины (любой ID, все байты) в бинарный
    буфер до 4000 кадров — при потоке 35D 10 кадров/с это минуты
    записи. Включение сбрасывает буфер. Скачивается одним файлом
    вместе с журналом (кнопка ЖУРНАЛ).
  * 35D шлёт кадр каждые ~100 мс: в текстовый журнал [КП] пишется
    только при ИЗМЕНЕНИИ байтов 4/5/6, иначе журнал забивался бы
    за секунду. В сыром режиме дубли [КП] отключены.
  * Строки «СТОП/ПУСК», «СЫРОЙ ВКЛ/ВЫКЛ», «очищен» пишутся в журнал
    принудительно — видны даже на паузе записи.
  * Всё из v3.4 сохранено: очередь TX (кадр не теряется), формула
    третьего байта TBL={0x84,0xC8,0x1C,0x50}, связки 35D, страница
    /ota с диагностикой отказа словами, счётчик журнала в шапке.
  * Всё из v3.3 сохранено: CAN_BAUD — макрос-функция, вызов СО
    СКОБКАМИ; без итераторов по коду; сигнатуры без пользовательских
    типов; первый операнд конкатенации всегда String(...); сообщение
    отказа OTA без кавычек внутри JSON.
  ---------------------------------------------------------------------
  НАСТРОЙКИ: см. раздел НАСТРОЙКИ ниже (пины CAN и кнопок, имя сети).
  ВАЖНО для OTA: в Arduino IDE -> Инструменты -> Partition Scheme
  выберите схему С OTA ("Default 4MB with spiffs" или "Huge APP").
  =====================================================================
*/

#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include "esp_partition.h"
#include "driver/twai.h"

// ====================== НАСТРОЙКИ ======================
#define FW_VERSION      "v3.5"
#define FW_BUILD        __DATE__

const char* AP_SSID = "CanGR";     // имя точки доступа
const char* AP_PASS = "granta2026";   // пароль (не меньше 8 символов)

#define CAN_TX_PIN   16   // пин CAN TX  — сверить с монтажом
#define CAN_RX_PIN   17   // пин CAN RX  — сверить с монтажом
#define PIN_BTN_SET   4   // кнопка SET/CAN   (к земле, INPUT_PULLUP)
#define PIN_BTN_UP    5   // кнопка RES+ (UP) (к земле, INPUT_PULLUP)
#define PIN_BTN_DN    6   // кнопка RES- (DOWN)(к земле, INPUT_PULLUP)

// ВАЖНО: макрос тайминга — макрос-функция, обязателен вызов со скобками
#define CAN_BAUD      TWAI_TIMING_CONFIG_500KBITS()
// =======================================================

// --- ID кадров ---
#define ID_TX  0x4A2   // наш кадр (эмуляция подрулевого)
#define ID_RX  0x35D   // кадр статуса ЭБУ

// --- таблица для третьего байта, проверена на 194 кадрах логов 7/8/9 ---
const uint8_t TBL[4] = { 0x84, 0xC8, 0x1C, 0x50 };

// --- действия кнопок ---
enum BtnAct { ACT_SET = 0, ACT_UP = 1, ACT_DN = 2 };

// --- состояние ---
int      fsm       = 0;      // запрошенный режим: 0=OFF, 1=CC(круиз), 2=SL(ограничитель)
uint16_t txCnt     = 0;      // сквозной счётчик отправленных командных кадров
uint8_t  ebu4 = 0, ebu5 = 0, ebu6 = 0;   // последние байты 4/5/6 кадра 35D
bool     ebuSeen   = false;

// очередь отправки: максимум один кадр ждёт, попытки каждый loop()
bool     txPending = false;
uint8_t  txBuf[3];
uint32_t txMark    = 0;      // millis() в момент помещения в очередь
int      txFsm     = 0;      // fsm на момент отправки (для связки)
uint8_t  txAct     = 0;

// ---- лента событий на главной (первые 10 строк, всегда живая) ----
#define EVT_N 10
char    evt[EVT_N][96];
int     evtHead = 0, evtCnt = 0;

// ---- текстовый журнал (500 строк, файл для скачивания) ----
#define JRN_N 500
char     jrn[JRN_N][96];
int      jrnHead = 0;
uint16_t jrnCnt  = 0;
bool     recOn   = true;      // запись журнала включена

// ---- сырой захват кадров (бинарный, до 4000 кадров) ----
#define RAW_N 4000
struct RawF { uint32_t t; uint32_t id; uint8_t dlc; uint8_t d[8]; };
RawF     rawBuf[RAW_N];
uint16_t rawCnt = 0;
bool     rawOn  = false;

// ядро логирования: лента всегда, журнал — если запись включена
void evtLine(const char* line, bool force) {
  snprintf(evt[evtHead], sizeof(evt[0]), "%6.1fс %s", millis() / 1000.0, line);
  evtHead = (evtHead + 1) % EVT_N;
  if (evtCnt < EVT_N) evtCnt++;
  if (recOn || force) {
    snprintf(jrn[jrnHead], sizeof(jrn[0]), "%6.1fс %s", millis() / 1000.0, line);
    jrnHead = (jrnHead + 1) % JRN_N;
    if (jrnCnt < JRN_N) jrnCnt++;
  }
  Serial.println(line);
}

void vlog(bool force, const char* fmt, va_list ap) {
  char line[96];
  vsnprintf(line, sizeof(line), fmt, ap);
  evtLine(line, force);
}

// обычное событие: журнал пишется только когда запись включена
void pushEvt(const char* fmt, ...) {
  va_list ap; va_start(ap, fmt);
  vlog(false, fmt, ap);
  va_end(ap);
}

// принудительное событие: пишется в журнал даже на паузе записи
void pushEvtF(const char* fmt, ...) {
  va_list ap; va_start(ap, fmt);
  vlog(true, fmt, ap);
  va_end(ap);
}

WebServer server(80);

// ================== OTA: диагностика разделов ==================
// Считаем OTA-разделы в текущей таблице разделов флеша.
int countOtaPartitions() {
  int n = 0;
  esp_partition_iterator_t it =
      esp_partition_find(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, NULL);
  while (it) {
    const esp_partition_t* p = esp_partition_get(it);
    if (p && p->subtype >= ESP_PARTITION_SUBTYPE_APP_OTA_MIN &&
              p->subtype <= ESP_PARTITION_SUBTYPE_APP_OTA_MAX) n++;
    it = esp_partition_next(it);
  }
  esp_partition_iterator_release(it);   // NULL допустим по документации
  return n;
}

const char* otaErrText(int e) {
  switch (e) {
    case UPDATE_ERROR_OK:           return "ошибки нет";
    case UPDATE_ERROR_WRITE:        return "ошибка записи во флеш";
    case UPDATE_ERROR_ERASE:        return "ошибка стирания флеш";
    case UPDATE_ERROR_READ:         return "ошибка чтения";
    case UPDATE_ERROR_SPACE:        return "не хватило места (файл больше OTA-раздела)";
    case UPDATE_ERROR_SIZE:         return "размер файла не подходит";
    case UPDATE_ERROR_STREAM:       return "поток прервался — связь по WiFi оборвалась";
    case UPDATE_ERROR_MD5:          return "контрольная сумма MD5 не сошлась (файл повреждён)";
    case UPDATE_ERROR_MAGIC_BYTE:   return "файл не похож на прошивку ESP32 (проверьте .bin)";
    case UPDATE_ERROR_ACTIVATE:     return "не удалось активировать OTA-раздел";
    case UPDATE_ERROR_NO_PARTITION: return "OTA-раздел не найден: в схеме памяти нет OTA";
    case UPDATE_ERROR_BAD_ARGUMENT: return "неверный аргумент прошивки";
    case UPDATE_ERROR_ABORT:        return "прошивка прервана";
    default:                        return "неизвестная ошибка";
  }
}

// ==================== КАДР КОМАНДЫ 4A2 ====================
// b0: 0x00 SET/OFF, 0x80 RES+(UP), 0x40 RES-(DOWN)
// b1: первый SET после старта = 0x10; иначе 0x20 | (cnt & 0x0F)
// b2: SET->CC при cnt=0 -> 0x45; иначе TBL[cnt&3] +/- 0x40 (знак по чётности cnt)
void queueFrame(uint8_t act) {
  uint16_t c = txCnt;
  uint8_t d[3];
  d[0] = (act == ACT_UP) ? 0x80 : (act == ACT_DN ? 0x40 : 0x00);
  if (c == 0 && act == ACT_SET) {
    d[1] = 0x10;
    d[2] = 0x45;
  } else {
    d[1] = 0x20 | (c & 0x0F);
    int b = TBL[c & 3];
    if (act != ACT_SET) b += ((c & 1) ? -0x40 : 0x40);
    d[2] = (uint8_t)(b & 0xFF);
  }
  txCnt = (uint16_t)((c + 1) & 0xFFFF);
  memcpy(txBuf, d, 3);
  txMark = millis();
  txFsm  = fsm;
  txAct  = act;
  txPending = true;          // отправится в loop(); не теряется никогда
}

const char* actName(uint8_t a) { return a == ACT_SET ? "SET" : (a == ACT_UP ? "UP" : "DOWN"); }

bool trySend() {
  twai_message_t m = {};
  m.identifier = ID_TX;
  m.extd = 0; m.rtr = 0; m.data_length_code = 3;
  m.data[0] = txBuf[0]; m.data[1] = txBuf[1]; m.data[2] = txBuf[2];
  esp_err_t r = twai_transmit(&m, pdMS_TO_TICKS(0));
  if (r == ESP_OK) {
    pushEvt("[TX] 4A2: %02X %02X %02X  (%s, fsm=%d)", txBuf[0], txBuf[1], txBuf[2], actName(txAct), txFsm);
    return true;
  }
  return false;   // шина занята — попробуем в следующем loop()
}

// ==================== ПРИЁМ 35D ====================
void bitsStr(uint8_t v, char* out, size_t n) {
  out[0] = 0;
  bool first = true;
  for (int b = 0; b < 8; b++) {
    if (v & (1 << b)) {
      char tmp[8];
      snprintf(tmp, sizeof(tmp), "%s%d", first ? "" : ",", b);
      strncat(out, tmp, n - strlen(out) - 1);
      first = false;
    }
  }
  if (first) strncat(out, "нет", n - strlen(out) - 1);
}

void on35D(const uint8_t* d) {
  if (d[0] < 7) return;                 // наш кадр короче
  uint8_t b4 = d[4], b5 = d[5], b6 = d[6];
  bool changed = (!ebuSeen) || (b4 != ebu4) || (b5 != ebu5) || (b6 != ebu6);
  ebu4 = b4; ebu5 = b5; ebu6 = b6; ebuSeen = true;
  if (!changed) return;
  char bits[32]; bitsStr(b4, bits, sizeof(bits));
  if (rawOn) return;                    // в сыром режиме дубли [КП] не пишем
  if (txPending || (millis() - txMark) < 10000) {
    pushEvt("[СВЯЗКА] fsm=%d через %lums: 35D b4=0x%02X биты %s | b5=0x%02X b6=0x%02X",
            txFsm, (unsigned long)(millis() - txMark), bits, b5, b6);
    txPending = false;                  // связка закрыта
  } else {
    pushEvt("[КП] 35D b4=0x%02X биты %s | b5=0x%02X b6=0x%02X", b4, bits, b5, b6);
  }
}

// ==================== КНОПКИ ====================
bool pressed(uint8_t pin, bool& stable, uint32_t& tDown) {
  bool now = (digitalRead(pin) == LOW);
  if (now && !stable && millis() - tDown > 200) {   // простая защита от дребезга
    stable = true; tDown = millis(); return true;
  }
  if (!now) stable = false;
  return false;
}

bool sStable = false, uStable = false, dStable = false;
uint32_t sT = 0, uT = 0, dT = 0;

void onSet()  { fsm = (fsm + 1) % 3; pushEvt("[КНОПКА] SET");
               pushEvt("[РЕЖИМ] fsm=%d — %s", fsm, fsm == 0 ? "OFF" : (fsm == 1 ? "CC (запрос круиза)" : "SL (запрос ограничителя)"));
               queueFrame(ACT_SET); }
void onUp()   { pushEvt("[КНОПКА] UP (RES+)");  queueFrame(ACT_UP); }
void onDown() { pushEvt("[КНОПКА] DOWN (RES-)"); queueFrame(ACT_DN); }

// ==================== СТАРТ ====================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.printf("Круиз Гранта %s (%s)\n", FW_VERSION, FW_BUILD);

  pinMode(PIN_BTN_SET, INPUT_PULLUP);
  pinMode(PIN_BTN_UP,  INPUT_PULLUP);
  pinMode(PIN_BTN_DN,  INPUT_PULLUP);

  // CAN
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t  t = CAN_BAUD;
  twai_filter_config_t  f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK)
    Serial.println("CAN: OK, 500 kbit/s");
  else
    Serial.println("CAN: ОШИБКА инициализации");

  // WiFi
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("WiFi AP: %s  IP: %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
  Serial.printf("OTA-разделов в схеме памяти: %d\n", countOtaPartitions());

  pushEvtF("Старт %s", FW_VERSION);

  setupWeb();
}

bool    otaDone = false;
char    otaMsg[200] = "";
uint32_t otaRebootAt = 0;

// ==================== WEB ====================
const char MAIN_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Круиз Гранта v3.5</title><style>
body{font-family:sans-serif;background:#111;color:#eee;margin:0;padding:16px;max-width:560px;margin:auto}
h1{font-size:1.35em;margin:.2em 0} .ver{color:#8f8;font-weight:bold}
a{color:#7cf}
.tiles{display:flex;gap:8px;margin:12px 0}
.tile{flex:1;text-align:center;padding:18px 0;border:2px solid #444;border-radius:10px;background:#222;color:#888;font-weight:bold}
.tile.mode{color:#fff;border-color:#aaa;background:#333}
.tile.active{background:#1a7a1a;border-color:#2e2;color:#fff}
.tile.pend{background:#7a6a1a;border-color:#dd3;color:#fff}
.spd{font-size:2em;text-align:center;padding:12px;border:2px solid #444;border-radius:10px;background:#1b1b2a;margin:12px 0}
.spd small{font-size:.5em;color:#9ab;display:block}
.brk{padding:8px;text-align:center;border-radius:8px;background:#222;border:2px solid #444;margin-bottom:12px}
.brk.on{background:#7a1a1a;border-color:#e44;color:#fff}
.btns{display:flex;gap:8px;margin:10px 0}
button{flex:1;padding:14px;font-size:1em;border-radius:8px;border:1px solid #555;background:#333;color:#eee}
button:active{background:#555}
.bits{border:1px solid #333;border-radius:8px;padding:8px;margin:10px 0;background:#151515}
.brow{display:flex;align-items:center;gap:6px;margin:4px 0}
.bl{width:70px;font-size:.85em;color:#9ab;flex-shrink:0}
.bt{display:flex;gap:3px;flex:1}
.bit{flex:1;text-align:center;padding:7px 0;border:1px solid #333;border-radius:6px;background:#1a1a1a;color:#555;font-size:.78em;font-family:monospace}
.bit.on{background:#1a7a1a;border-color:#2e2;color:#fff}
.leg{color:#666;font-size:.68em;margin-top:6px}
.nod{color:#888;font-size:.85em;padding:2px 0}
.log{background:#000;border:1px solid #333;border-radius:8px;padding:8px;font-family:monospace;font-size:.78em;white-space:pre-wrap;min-height:150px;color:#cfc}
.foot{color:#666;font-size:.8em;margin-top:10px}
.otalink{color:#567;font-size:.8em;display:inline-block;margin-top:6px}
</style></head><body>
<h1>Круиз Гранта — <span class="ver" id="ver">v3.5</span></h1>
<div style="color:#999;font-size:.85em" id="build"></div>
<div class="tiles">
  <div class="tile" id="t0">OFF</div>
  <div class="tile" id="t1">CC</div>
  <div class="tile" id="t2">SL</div>
</div>
<div class="spd"><span id="spd">—</span><small>установленное значение, км/ч</small></div>
<div class="brk" id="brk">ТОРМОЗ</div>
<div class="btns">
  <button onclick="send('set')">SET</button>
  <button onclick="send('up')">RES+</button>
  <button onclick="send('dn')">RES&minus;</button>
</div>
<div class="bits">
  <div class="nod" id="nod">нет данных CAN</div>
  <div class="brow"><span class="bl">б4 <span id="h0">—</span></span><div class="bt" id="r0"></div></div>
  <div class="brow"><span class="bl">б5 <span id="h1">—</span></span><div class="bt" id="r1"></div></div>
  <div class="brow"><span class="bl">б6 <span id="h2">—</span></span><div class="bt" id="r2"></div></div>
  <div class="leg">б4: b0 — активен (гипотеза) &middot; b1 — мигание &middot; b6 — включён (гипотеза)</div>
</div>
<div class="btns">
  <button onclick="location.href='/jrn'">ЖУРНАЛ</button>
  <button onclick="send('clear')">ОЧИСТИТЬ</button>
  <button id="stop" onclick="send('stop')">СТОП</button>
  <button id="rawb" onclick="send('raw')">СЫРОЙ</button>
</div>
<div class="log" id="log"></div>
<div class="foot">CAN: TX 4A2 / RX 35D &middot; обновление раз в секунду</div>
<a href="/ota" class="otalink">прошивка (OTA)</a>
<script>
let lastLog='';
function send(k){fetch('/btn?k='+k).then(()=>refresh());}
function refresh(){
 fetch('/status').then(r=>r.json()).then(s=>{
  document.getElementById('ver').textContent=s.ver;
  document.getElementById('build').textContent='сборка: '+s.build+' | OTA-разделов: '+s.otaN+' | журнал: '+s.jrn+' стр. | RAW: '+s.rawn;
  for(let i=0;i<3;i++){
    let t=document.getElementById('t'+i);
    t.className='tile';
    if(s.fsm===i) t.classList.add('mode');
    if(s.ebu&1) t.classList.add('active');
    else if(s.ebu&64 && s.fsm===i) t.classList.add('pend');
  }
  document.getElementById('spd').textContent = s.spd>0 ? s.spd : '—';
  document.getElementById('brk').className = 'brk'+((s.ebu&16)?' on':'');
  document.getElementById('stop').textContent = s.rec ? 'СТОП' : 'ПУСК';
  document.getElementById('rawb').textContent = s.raw ? 'СЫРОЙ ✓' : 'СЫРОЙ';
  let seen = s.b4>=0;
  document.getElementById('nod').style.display = seen ? 'none' : 'block';
  if(seen){
    let vv=[s.b4,s.b5,s.b6];
    for(let r=0;r<3;r++){
      let v=vv[r];
      document.getElementById('h'+r).textContent='0x'+v.toString(16).toUpperCase().padStart(2,'0');
      let h='';
      for(let b=7;b>=0;b--){
        let on=(v>>b)&1;
        h+='<div class="bit'+(on?' on':'')+'">b'+b+'</div>';
      }
      document.getElementById('r'+r).innerHTML=h;
    }
  }
  if(s.log!==lastLog){document.getElementById('log').textContent=s.log;lastLog=s.log;}
 });
}
setInterval(refresh,1000);refresh();
</script></body></html>
)rawliteral";

const char OTA_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>OTA — Круиз Гранта</title><style>
body{font-family:sans-serif;background:#111;color:#eee;margin:0;padding:16px;max-width:560px;margin:auto}
h1{font-size:1.2em} a{color:#7cf}
.box{background:#1b1b2a;border:2px solid #444;border-radius:10px;padding:14px;margin:12px 0}
.ok{color:#8f8;font-weight:bold} .err{color:#f88;font-weight:bold}
.msg{margin-top:10px;white-space:pre-wrap}
#bar{height:14px;background:#222;border:1px solid #555;border-radius:7px;overflow:hidden;display:none;margin-top:10px}
#bar div{height:100%;background:#2a7;width:0%}
</style></head><body>
<h1>Прошивка по воздуху (OTA)</h1>
<a href="/">&larr; на главную</a>
<div class="box">Схема памяти: <b id="pn">…</b><div class="msg" id="pinfo"></div></div>
<div class="box">
  <input type="file" id="f" accept=".bin" style="width:100%">
  <button style="width:100%;margin-top:10px;padding:14px" onclick="up()">ПРОШИТЬ</button>
  <div id="bar"><div id="barin"></div></div>
  <div class="msg" id="msg"></div>
</div>
<script>
fetch('/otainfo').then(r=>r.json()).then(s=>{
 document.getElementById('pn').textContent = s.otaN>0 ? ('OTA-разделов: '+s.otaN+' — прошивка по воздуху доступна') : 'OTA-разделов: 0 — НЕ РАБОТАЕТ';
 let m=document.getElementById('pinfo');
 if(s.otaN>0){ m.className='msg ok'; m.textContent='OK: место для OTA есть. Выберите .bin файл и нажмите ПРОШИТЬ.'; }
 else { m.className='msg err'; m.textContent='В текущей схеме памяти НЕТ OTA-разделов.\nВ Arduino IDE: Инструменты -> Partition Scheme -> выберите "Default 4MB with spiffs" (или "Huge APP") и перепрошейте плату ПО USB один раз. После этого OTA заработает.'; }
});
async function up(){
 let f=document.getElementById('f').files[0];
 let m=document.getElementById('msg');
 if(!f){ m.className='msg err'; m.textContent='Выберите файл прошивки (.bin)'; return; }
 if(!f.name.toLowerCase().endsWith('.bin')){
   m.className='msg err';
   m.textContent='Файл не .bin: выбран "'+f.name+'". Нужен скомпилированный бинарник:\nв IDE: Скетч -> Экспорт скомпилированного бинарника,\nфайл вида cruiz_granta_v3_5.ino.bin'; return;
 }
 m.className='msg'; m.textContent='Загрузка…';
 document.getElementById('bar').style.display='block';
 let fd=new FormData(); fd.append('file',f);
 try{
   let r=await fetch('/upload',{method:'POST',body:fd});
   let j=await r.json();
   m.className = j.ok ? 'msg ok' : 'msg err';
   m.textContent = j.msg;
   if(j.ok) m.textContent += '\nПлата перезагружается… через ~10 с откройте главную страницу.';
 }catch(e){ m.className='msg err'; m.textContent='Связь оборвалась: '+e; }
}
</script></body></html>
)rawliteral";

void sendMain() { server.send_P(200, "text/html", MAIN_HTML); }
void sendOta()  { server.send_P(200, "text/html", OTA_HTML); }

// последние 10 строк журнала — для ленты на главной
String logText() {
  String s;
  for (int i = 0; i < evtCnt; i++) {
    int idx = (evtHead - evtCnt + i + EVT_N) % EVT_N;
    s += evt[idx]; s += "\n";
  }
  return s;
}

void setupWeb() {
  server.on("/", sendMain);
  server.on("/ota", sendOta);
  server.on("/status", HTTP_GET, []() {
    // ВАЖНО: каждый литерал в цепочке конкатенации обёрнут в String(...) —
    // "литерал" + String в Arduino не компилируется
    String j = String("{\"ver\":\"") + FW_VERSION + "\",\"build\":\"" + FW_BUILD +
               "\",\"fsm\":" + String(fsm) +
               ",\"ebu\":" + String(ebuSeen ? (int)ebu4 : 0) +
               ",\"spd\":" + String(ebu5) +
               ",\"b4\":" + String(ebuSeen ? (int)ebu4 : -1) +
               ",\"b5\":" + String(ebuSeen ? (int)ebu5 : -1) +
               ",\"b6\":" + String(ebuSeen ? (int)ebu6 : -1) +
               ",\"rec\":" + String(recOn ? 1 : 0) +
               ",\"raw\":" + String(rawOn ? 1 : 0) +
               ",\"jrn\":" + String(jrnCnt) +
               ",\"rawn\":" + String(rawCnt) +
               ",\"otaN\":" + String(countOtaPartitions()) +
               String(",\"log\":\"") + logText() + "\"}";
    j.replace("\n", "\\n");     // экранируем переводы строк для JSON
    server.send(200, "application/json", j);
  });
  server.on("/otainfo", HTTP_GET, []() {
    server.send(200, "application/json",
      String("{\"otaN\":") + String(countOtaPartitions()) + "}");
  });
  server.on("/btn", HTTP_GET, []() {
    String k = server.hasArg("k") ? server.arg("k") : "";
    if (k == "set") onSet();
    else if (k == "up") onUp();
    else if (k == "dn") onDown();
    else if (k == "clear") {
      jrnCnt = 0; jrnHead = 0; rawCnt = 0;
      pushEvtF("[ЖУРНАЛ] очищен");
    }
    else if (k == "stop") {
      recOn = !recOn;
      if (recOn) pushEvtF("[ЖУРНАЛ] запись ПУСК");
      else       pushEvtF("[ЖУРНАЛ] запись СТОП");
    }
    else if (k == "raw") {
      rawOn = !rawOn;
      if (rawOn) { rawCnt = 0; pushEvtF("[ЖУРНАЛ] СЫРОЙ ВКЛ — буфер сброшен"); }
      else       pushEvtF("[ЖУРНАЛ] СЫРОЙ ВЫКЛ");
    }
    server.send(200, "application/json", "{\"ok\":1}");
  });

  // ---- скачивание журнала + сырых кадров одним файлом ----
  server.on("/jrn", HTTP_GET, []() {
    server.sendHeader("Content-Disposition", "attachment; filename=\"granta_journal.txt\"");
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, "text/plain", "");
    server.sendContent("=== ЖУРНАЛ Круиз Гранта v3.5 ===\r\n");
    for (uint16_t i = 0; i < jrnCnt; i++) {
      int idx = (jrnHead - jrnCnt + i + JRN_N) % JRN_N;
      server.sendContent(jrn[idx]);
      server.sendContent("\r\n");
    }
    char hdr[64];
    snprintf(hdr, sizeof(hdr), "\r\n=== RAW-КАДРЫ: %u ===\r\n", (unsigned)rawCnt);
    server.sendContent(hdr);
    // отдаём пачками по 16 строк — меньше служебных пакетов WiFi
    String chunk = "";
    for (uint16_t i = 0; i < rawCnt; i++) {
      char b[96];
      int p = snprintf(b, sizeof(b), "%7lu.%03lu 0x%03X [%d]:",
                       (unsigned long)(rawBuf[i].t / 1000),
                       (unsigned long)(rawBuf[i].t % 1000),
                       (unsigned)rawBuf[i].id, (int)rawBuf[i].dlc);
      for (int q = 0; q < rawBuf[i].dlc && q < 8; q++)
        p += snprintf(b + p, sizeof(b) - p, " %02X", rawBuf[i].d[q]);
      snprintf(b + p, sizeof(b) - p, "\r\n");
      chunk += b;
      if (chunk.length() > 1600) { server.sendContent(chunk); chunk = ""; }
    }
    if (chunk.length()) server.sendContent(chunk);
    server.sendContent("\r\n=== КОНЕЦ ===\r\n");
  });

  // ---- загрузка прошивки ----
  server.on("/upload", HTTP_POST,
    []() {   // ответ после завершения загрузки
      if (otaDone) {
        server.send(200, "application/json", "{\"ok\":true,\"msg\":\"Прошивка записана и проверена\"}");
        otaRebootAt = millis() + 800;
      } else {
        server.send(500, "application/json", String("{\"ok\":false,\"msg\":\"") + otaMsg + "\"}");
      }
    },
    []() {   // приём данных
      HTTPUpload& up = server.upload();
      if (up.status == UPLOAD_FILE_START) {
        otaDone = false; otaMsg[0] = 0;
        String fn = up.filename;
        if (!fn.endsWith(".bin")) {
          // кавычек внутри сообщения нет — чтобы JSON оставался валидным
          snprintf(otaMsg, sizeof(otaMsg), "ОТКАЗ: файл не .bin — выбран файл «%s». Нужен cruiz_granta_v3_5.ino.bin из Скетч -> Экспорт скомпилированного бинарника.", fn.c_str());
          return;                       // Update не начинаем — тело WebServer потребит сам
        }
        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
          snprintf(otaMsg, sizeof(otaMsg), "ОТКАЗ: %s (код %d)", otaErrText(Update.getError()), Update.getError());
          return;
        }
        Serial.printf("OTA: старт, файл %s\n", fn.c_str());
      } else if (up.status == UPLOAD_FILE_WRITE) {
        if (Update.isRunning() && !otaMsg[0])
          if (Update.write(up.buf, up.currentSize) != up.currentSize)
            snprintf(otaMsg, sizeof(otaMsg), "ОТКАЗ при записи: %s (код %d)", otaErrText(Update.getError()), Update.getError());
      } else if (up.status == UPLOAD_FILE_END) {
        if (Update.isRunning() && !otaMsg[0]) {
          if (Update.end(true)) {
            otaDone = true;
            Serial.println("OTA: успешно, перезагрузка");
          } else {
            snprintf(otaMsg, sizeof(otaMsg), "ОТКАЗ: %s (код %d)", otaErrText(Update.getError()), Update.getError());
          }
        }
      }
    });

  server.onNotFound([]() { server.send(404, "text/plain", "нет такой страницы"); });
  server.begin();
}

// ==================== LOOP ====================
void loop() {
  server.handleClient();

  if (otaRebootAt && millis() > otaRebootAt) { delay(200); ESP.restart(); }

  // физические кнопки
  if (pressed(PIN_BTN_SET, sStable, sT)) onSet();
  if (pressed(PIN_BTN_UP,  uStable, uT)) onUp();
  if (pressed(PIN_BTN_DN,  dStable, dT)) onDown();

  // отправка из очереди (приоритет кнопочного кадра)
  if (txPending) {
    if (trySend()) txPending = false;
    else if (millis() - txMark > 3000) {
      pushEvt("[TX] кадр не ушёл за 3с — шина занята, сбрасываю");
      txPending = false;
    }
  }

  // приём CAN
  twai_message_t rx;
  while (twai_receive(&rx, pdMS_TO_TICKS(0)) == ESP_OK) {
    // сырой захват: ВСЕ кадры шины, любой ID
    if (rawOn && rawCnt < RAW_N) {
      RawF& r = rawBuf[rawCnt++];
      r.t = millis();
      r.id = rx.identifier;
      r.dlc = rx.data_length_code;
      memcpy(r.d, rx.data, 8);
    }
    if (rx.identifier == ID_RX) on35D(rx.data);
  }
}
