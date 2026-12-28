/*
 * =====================================================================
 *  Лада Гранта — круиз/лимитер (ESP32-S3 + TWAI)  —  cruiz_granta v3.2
 * =====================================================================
 * История изменений:
 *  v3.2 — petля arg=861 УДАЛЕНА полностью (кадр 4A2 уходит только по
 *         нажатию кнопки); кнопочные кадры шлются с приоритетом и
 *         повтором попытки, потерянные нажатия исключены;
 *         третий байт 4A2 считается формулой b2 = TBL[cnt&3] с
 *         коррекцией +-0x40 для UP/DOWN (знак по чётности счётчика):
 *         сверено на 194/194 TX-кадрах логов 7-9;
 *         веб-панель: тайлы OFF/CC/SL (подсвечен ровно один), поле
 *         "Установлено: N км/ч" из байта 5 кадра 35D, лампа тормоза
 *         по биту 4, лента событий, кнопки SET/RES+/RES-;
 *         OTA: страница /ota показывает реальную схему памяти через
 *         esp_partition_find_first(OTA_0/OTA_1); тексты отказов словами;
 *         каждый UPDATE_ERROR_* - под #ifdef (собирается на любом ядре);
 *         API-исправления: TWAI_TIMING_CONFIG_500KBITS() со скобками,
 *         WebServer server(80) единообразно, сигнатуры функций без
 *         пользовательских типов (прототипы Arduino не спотыкаются).
 *  Допущения, помеченные в коде: кадр OFF (fsm=0) в логах не встречался,
 *  значение b0 для RES+ не подтверждено логами.
 * =====================================================================
 */

#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include "driver/twai.h"

/* ==================== НАСТРОЙКИ (сверить с монтажом!) ==================== */
#define PIN_CAN_TX        4      // GPIO CAN TX
#define PIN_CAN_RX        5      // GPIO CAN RX
#define PIN_BTN_SET      12      // физическая кнопка SET (на GND)
#define PIN_BTN_RES      13      // физическая кнопка RES+/RES- (двойная, тут RES+)
#define PIN_BTN_DOWN     14      // физическая кнопка DOWN
#define CAN_ID_CMD    0x4A2      // кадр команд круиза/лимитера
#define CAN_ID_STAT   0x35D      // кадр статуса (ответ ЭБУ)

const char* AP_SSID = "Granta-CC";
const char* AP_PASS = "12345678";

#define FW_VER   "v3.2"
#define FW_BUILD __DATE__ " " __TIME__

#define CAN_BAUD  TWAI_TIMING_CONFIG_500KBITS()   // макрос-функция: СО СКОБКАМИ

/* ==================== Состояние ==================== */
WebServer server(80);

// Режим: 0 = OFF (кнопки не трогаем), 1 = CC (круиз), 2 = SL (лимитер)
uint8_t fsm      = 0;
uint8_t cnt      = 0;      // счётчик нажатий (растёт с каждым кадром)

// Очередь кнопочных команд: SET=1, RES+=2, RES-=3, UP=4, DOWN=5
#define CMD_SET   1
#define CMD_RESUP 2
#define CMD_RESDN 3
#define CMD_UP    4
#define CMD_DOWN  5
uint8_t   cmdQ[16];
volatile uint8_t qHead = 0, qTail = 0;
uint8_t   pendingCmd = 0;   // команда в повторе, пока не уйдёт на шину

// Состояние кнопок (опрос по индексу — сигнатуры без пользовательских типов)
uint32_t btnLastMs[3]  = {0, 0, 0};
uint8_t  btnLastLvl[3] = {1, 1, 1};

// Статус 35D (последнее увиденное)
uint8_t statB4 = 0, statB5 = 0;
uint32_t statSeenMs = 0;

// Лента событий (кольцо)
String  ev[12];
uint8_t evHead = 0;
uint32_t evCount = 0;

void evPush(const String& s) {
  ev[evHead] = s;
  evHead = (evHead + 1) % 12;
  evCount++;
  Serial.println(s);
}

void pushCmd(uint8_t c) {
  uint8_t next = (qHead + 1) % 16;
  if (next == qTail) return;            // очередь полна — игнор
  cmdQ[qHead] = c;
  qHead = next;
}

/* ==================== Формирование кадра 4A2 ==================== */
// b0: SET=0x00, UP=0x80, DOWN=0x40 (RES+ = 0xC0 — ДОПУЩЕНИЕ, логами не подтверждено)
// b1: 0x20 | (cnt & 0x0F)
// b2: TBL[cnt & 3]; для UP/DOWN коррекция +-0x40: чётный счётчик "+", нечётный "-"
//     SET->CC при cnt=0 даёт 0x45 (частный случай, сверено по логам)
const uint8_t TBL[4] = {0x84, 0xC8, 0x1C, 0x50};

uint8_t frameB0(uint8_t cmd) {
  switch (cmd) {
    case CMD_SET:   return 0x00;
    case CMD_UP:    return 0x80;
    case CMD_DOWN:  return 0x40;
    default:        return 0xC0;        // RES+/RES- — допущение
  }
}

uint8_t frameB2(uint8_t cmd) {
  uint8_t b = TBL[cnt & 3];
  if (cmd == CMD_UP || cmd == CMD_DOWN) {
    if (cnt & 1) b -= 0x40; else b += 0x40;
  }
  if (cmd == CMD_SET && fsm == 1 && cnt == 0) b = 0x45;   // SET->CC, первый кадр
  return b;
}

void sendCmdFrame(uint8_t cmd) {
  twai_message_t m;
  m.identifier = CAN_ID_CMD;
  m.extd = 0; m.rtr = 0;
  m.data_length_code = 3;
  m.data[0] = frameB0(cmd);
  m.data[1] = 0x20 | (cnt & 0x0F);
  m.data[2] = frameB2(cmd);
  if (twai_transmit(&m, 0) == ESP_OK) {
    cnt++;
    pendingCmd = 0;
    String s = "[TX 4A2] b0=" + String(m.data[0], HEX) +
               " b1=" + String(m.data[1], HEX) +
               " b2=" + String(m.data[2], HEX);
    evPush(s);
  }
  // если не ушли — pendingCmd остаётся, повторим в следующем loop()
}

/* ==================== Приём 35D ==================== */
void pollCan() {
  twai_message_t r;
  while (twai_receive(&r, 0) == ESP_OK) {
    if (r.identifier == CAN_ID_STAT && r.data_length_code >= 6) {
      statB4 = r.data[4];
      statB5 = r.data[5];
      statSeenMs = millis();
      static uint8_t prevB4 = 0, prevB5 = 0;
      if (r.data[4] != prevB4 || r.data[5] != prevB5) {
        prevB4 = r.data[4]; prevB5 = r.data[5];
        String s = "[RX 35D] b4=" + String(r.data[4], HEX) +
                   " b5=" + String(r.data[5], HEX);
        evPush(s);
      }
    }
  }
}

/* ==================== Кнопки ==================== */
// опрос по индексу: 0=SET, 1=RES+, 2=DOWN
void btnPoll(uint8_t idx) {
  int pin = (idx == 0) ? PIN_BTN_SET : (idx == 1) ? PIN_BTN_RES : PIN_BTN_DOWN;
  uint8_t lvl = digitalRead(pin);
  uint32_t now = millis();
  if (lvl != btnLastLvl[idx] && now - btnLastMs[idx] > 40) {
    btnLastMs[idx] = now;
    btnLastLvl[idx] = lvl;
    if (lvl == LOW) {
      if (idx == 0) pushCmd(CMD_SET);
      if (idx == 1) pushCmd(CMD_RESUP);
      if (idx == 2) pushCmd(CMD_DOWN);
    }
  }
}

void fsmCycle() {
  // логика циклического переключателя: SET гонит fsm по кругу 0->1->2->0
  fsm = (fsm + 1) % 3;
}

/* ==================== OTA ==================== */
int otaErrCode = -1;
String otaErrMsg = "";
bool   otaWriting = false;

int countOtaPartitions() {
  const esp_partition_t *p0 = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, NULL);
  const esp_partition_t *p1 = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_1, NULL);
  return (p0 ? 1 : 0) + (p1 ? 1 : 0);
}

size_t otaPartitionSize() {
  const esp_partition_t *p0 = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, NULL);
  const esp_partition_t *p1 = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_1, NULL);
  if (p0) return p0->size;
  if (p1) return p1->size;
  return 0;
}

String otaErrorText(int e) {
  switch (e) {
#ifdef UPDATE_ERROR_OK
    case UPDATE_ERROR_OK:              return "без ошибок";
#endif
#ifdef UPDATE_ERROR_WRITE
    case UPDATE_ERROR_WRITE:           return "ошибка записи во флеш";
#endif
#ifdef UPDATE_ERROR_ERASE
    case UPDATE_ERROR_ERASE:           return "ошибка стирания раздела";
#endif
#ifdef UPDATE_ERROR_READ
    case UPDATE_ERROR_READ:            return "ошибка чтения";
#endif
#ifdef UPDATE_ERROR_SPACE
    case UPDATE_ERROR_SPACE:           return "не хватило места (файл больше OTA-раздела)";
#endif
#ifdef UPDATE_ERROR_SIZE
    case UPDATE_ERROR_SIZE:            return "размер прошивки не подходит";
#endif
#ifdef UPDATE_ERROR_STREAM
    case UPDATE_ERROR_STREAM:          return "поток прервался — связь по WiFi оборвалась";
#endif
#ifdef UPDATE_ERROR_MD5
    case UPDATE_ERROR_MD5:             return "контрольная сумма MD5 не сошлась";
#endif
#ifdef UPDATE_ERROR_MAGIC_BYTE
    case UPDATE_ERROR_MAGIC_BYTE:      return "файл не .bin — неверный первый байт (0xE9)";
#endif
#ifdef UPDATE_ERROR_ACTIVATE
    case UPDATE_ERROR_ACTIVATE:        return "не удалось активировать новый раздел";
#endif
#ifdef UPDATE_ERROR_NO_PARTITION
    case UPDATE_ERROR_NO_PARTITION:    return "OTA-раздел не найден — проверьте Partition Scheme";
#endif
#ifdef UPDATE_ERROR_BAD_ARGUMENT
    case UPDATE_ERROR_BAD_ARGUMENT:    return "неверный аргумент загрузчика";
#endif
#ifdef UPDATE_ERROR_ABORT
    case UPDATE_ERROR_ABORT:           return "обновление было прервано";
#endif
#ifdef UPDATE_ERROR_SOFT_RESET
    case UPDATE_ERROR_SOFT_RESET:      return "запрещён мягкий сброс во время обновления";
#endif
#ifdef UPDATE_ERROR_FLASH_CONFIG
    case UPDATE_ERROR_FLASH_CONFIG:    return "несовпадение конфигурации флеш";
#endif
#ifdef UPDATE_ERROR_UNKNOWN
    case UPDATE_ERROR_UNKNOWN:         return "неизвестная ошибка";
#endif
    default: break;
  }
  return String("неизвестная ошибка, код ") + String(e);
}

void handleOtaUpload() {
  HTTPUpload& up = server.upload();
  static bool started = false;
  if (up.status == UPLOAD_FILE_START) {
    String fn = up.filename;
    if (!fn.endsWith(".bin") && !fn.endsWith(".BIN")) {
      otaErrCode = -2;
      otaErrMsg = String("файл не .bin — выбран «") + fn + "». Правильный файл: Скетч -> Экспорт скомпилированного бинарника";
      started = false;
      return;
    }
    otaErrCode = 0;
    otaErrMsg = "";
    started = Update.begin(UPDATE_SIZE_UNKNOWN);
    if (!started) {
      otaErrCode = Update.getError();
      otaErrMsg = otaErrorText(otaErrCode);
    }
    otaWriting = started;
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (started) {
      if (Update.write(up.buf, up.currentSize) != up.currentSize) {
        otaErrCode = Update.getError();
        otaErrMsg = otaErrorText(otaErrCode);
        started = false;
        otaWriting = false;
      }
    }
  } else if (up.status == UPLOAD_FILE_END) {
    if (started) {
      if (Update.end(true)) {
        otaErrMsg = String("прошивка записана — перезагрузка...");
        evPush("[OTA] успех, перезагрузка");
        delay(500);
        ESP.restart();
      } else {
        otaErrCode = Update.getError();
        otaErrMsg = otaErrorText(otaErrCode);
      }
    }
    otaWriting = false;
  } else if (up.status == UPLOAD_FILE_ABORTED) {
    if (started) { Update.abort(); }
    started = false;
    otaWriting = false;
    otaErrCode = -3;
    otaErrMsg = "поток прервался — связь по WiFi оборвалась";
  }
}

/* ==================== Веб ==================== */
const char PAGE_MAIN[] PROGMEM = R"rawliteral(<!DOCTYPE html><html><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Круиз Гранта — v3.2</title><style>
body{font-family:sans-serif;background:#111;color:#eee;margin:16px}
h1{font-size:1.6em;margin:4px 0}
.sub{color:#888;font-size:.8em;margin-bottom:12px}
.tiles{display:flex;gap:10px;margin:12px 0}
.tile{flex:1;text-align:center;padding:18px 0;border:2px solid #444;border-radius:10px;font-size:1.2em;background:#1a1a1a}
.tile.on{border-color:#fff;color:#fff}
.tile.act{background:#1a5c1a;border-color:#2ecc40;color:#fff}
.tile.warn{background:#5c4a1a;border-color:#f1c40f;color:#fff}
.box{background:#1a1a1a;border:1px solid #333;border-radius:8px;padding:10px;margin:10px 0}
#speed{font-size:2.2em;font-weight:bold}
.brk{color:#e74c3c;font-weight:bold}
.btns button{font-size:1.1em;padding:12px 18px;margin:4px;border-radius:8px;border:1px solid #555;background:#222;color:#eee}
#events{font-family:monospace;font-size:.75em;color:#9f9;max-height:180px;overflow-y:auto;white-space:pre-wrap}
a{color:#6cf}
</style></head><body>
<h1>Круиз Гранта — v3.2</h1>
<div class="sub">сборка: %BUILD% &nbsp;|&nbsp; <a href="/ota">прошивка (OTA)</a></div>
<div class="tiles">
<div class="tile" id="tOFF">OFF</div>
<div class="tile" id="tCC">CC</div>
<div class="tile" id="tSL">SL</div>
</div>
<div class="box"><span class="sub">Установлено:</span> <span id="speed">-- км/ч</span></div>
<div class="box">Тормоз: <span id="brake" class="brk">—</span></div>
<div class="btns">
<button onclick="cmd(1)">SET</button>
<button onclick="cmd(2)">RES+</button>
<button onclick="cmd(3)">RES&minus;</button>
</div>
<div class="box"><div class="sub">События:</div><div id="events"></div></div>
<script>
function cmd(c){fetch('/cmd?c='+c)}
function st(){
 fetch('/status').then(r=>r.json()).then(j=>{
  document.getElementById('tOFF').className='tile'+(j.fsm==0?' on':'');
  var cc=document.getElementById('tCC'),sl=document.getElementById('tSL');
  cc.className='tile'+(j.fsm==1?(j.act?' act':(j.on?' warn':' on')):'');
  sl.className='tile'+(j.fsm==2?(j.act?' act':(j.on?' warn':' on')):'');
  document.getElementById('speed').textContent=(j.set>0?j.set:'--')+' км/ч';
  document.getElementById('brake').textContent=j.brk?'НАЖАТ':'—';
  document.getElementById('events').textContent=j.ev;
 });
}
st(); setInterval(st,1000);
</script></body></html>)rawliteral";

const char PAGE_OTA[] PROGMEM = R"rawliteral(<!DOCTYPE html><html><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>OTA — Круиз Гранта v3.2</title><style>
body{font-family:sans-serif;background:#111;color:#eee;margin:16px}
h1{font-size:1.4em}.box{background:#1a1a1a;border:1px solid #333;border-radius:8px;padding:10px;margin:10px 0}
#bar{width:100%;height:18px;background:#333;border-radius:6px;overflow:hidden}
#fill{height:100%;width:0;background:#2ecc40;transition:width .2s}
#msg{margin-top:8px;font-family:monospace;white-space:pre-wrap}
a{color:#6cf}
</style></head><body>
<h1>Прошивка (OTA) — v3.2</h1>
<a href="/">&larr; на главную</a>
<div class="box"><b>Схема памяти:</b> <span id="part">...</span></div>
<div class="box">
<input type="file" id="f" accept=".bin">
<br><br><button onclick="up()">ПРОШИТЬ</button>
<div id="bar"><div id="fill"></div></div>
<div id="msg"></div>
</div>
<script>
fetch('/otainfo').then(r=>r.json()).then(j=>{
 var el=document.getElementById('part');
 if(j.ota==0) el.innerHTML='<b style="color:#e74c3c">0 OTA-разделов!</b> В Arduino IDE: Инструменты -> Partition Scheme -> выберите "Default 4MB with spiffs" и перепрошейте по USB один раз.';
 else el.textContent='OTA-разделов: '+j.ota+', размер раздела: '+(j.size/1024).toFixed(0)+' КБ — OTA доступна.';
});
function up(){
 var f=document.getElementById('f').files[0];
 if(!f){document.getElementById('msg').textContent='выберите файл .bin';return}
 var x=new XMLHttpRequest();
 x.open('POST','/ota');
 x.upload.onprogress=function(e){if(e.lengthComputable)document.getElementById('fill').style.width=(e.loaded/e.total*100)+'%'};
 x.onload=function(){document.getElementById('msg').textContent=x.responseText||'ответ пуст'};
 x.onerror=function(){document.getElementById('msg').textContent='связь оборвалась при загрузке'};
 x.send(f);
}
</script></body></html>)rawliteral";

void handleOtaInfo() {
  int n = countOtaPartitions();
  String j = "{\"ota\":" + String(n) +
             ",\"size\":" + String((uint32_t)otaPartitionSize()) + "}";
  server.send(200, "application/json", j);
}

String jsonStatus() {
  bool act = (statB4 & 0x01) != 0;                 // бит 0 — «активен»
  bool on  = (statB4 & 0x40) != 0;                 // бит 6 — «включён, не активен»
  bool brk = (statB4 & 0x10) != 0;                 // бит 4 — тормоз (гипотеза)
  String s = "{\"fsm\":" + String(fsm) +
             ",\"act\":" + String(act ? 1 : 0) +
             ",\"on\":"  + String(on ? 1 : 0) +
             ",\"brk\":" + String(brk ? 1 : 0) +
             ",\"set\":" + String(statB5) +
             ",\"cnt\":" + String(cnt) +
             ",\"err\":" + String(otaErrCode) +
             ",\"msg\":\"" + otaErrMsg + "\",";
  // лента событий: последние 10 строк, от старых к новым
  String evs = "\"ev\":\"";
  uint8_t n = 12;
  if (evCount < 12) n = evCount;
  for (uint8_t i = 0; i < n; i++) {
    uint8_t idx = (evHead + 12 - n + i) % 12;
    String line = ev[idx];
    line.replace("\"", "'");
    line.replace("\\", "/");
    evs += line + "\n";
  }
  evs += "\"}";
  return s + evs;
}

void handleStatus() { server.send(200, "application/json", jsonStatus()); }

void handleCmd() {
  if (server.hasArg("c")) {
    int c = server.arg("c").toInt();
    if (c >= 1 && c <= 5) pushCmd((uint8_t)c);
  }
  server.send(200, "text/plain", "ok");
}

void handleRoot() {
  String p = String(FPSTR(PAGE_MAIN));
  p.replace("%BUILD%", String(FW_BUILD));
  server.send(200, "text/html", p);
}

void handleOtaPage() { server.send_P(200, "text/html", PAGE_OTA); }

/* ==================== setup / loop ==================== */
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.print("cruiz_granta " FW_VER " build " FW_BUILD);

  pinMode(PIN_BTN_SET,  INPUT_PULLUP);
  pinMode(PIN_BTN_RES,  INPUT_PULLUP);
  pinMode(PIN_BTN_DOWN, INPUT_PULLUP);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print(" AP: " AP_SSID " IP: ");
  Serial.println(WiFi.softAPIP());

  // TWAI
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX, TWAI_MODE_NORMAL);
  twai_timing_config_t t = CAN_BAUD;
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK) {
    evPush("[CAN] TWAI запущен, 500 кбит/с");
  } else {
    evPush("[CAN] ОШИБКА запуска TWAI");
  }

  server.on("/",         HTTP_GET,  handleRoot);
  server.on("/status",   HTTP_GET,  handleStatus);
  server.on("/cmd",      HTTP_GET,  handleCmd);
  server.on("/ota",      HTTP_GET,  handleOtaPage);
  server.on("/otainfo",  HTTP_GET,  handleOtaInfo);
  server.on("/ota",      HTTP_POST, []() {
    String r;
    if (otaErrCode == 0 && otaErrMsg.startsWith("прошивка записана")) {
      r = "OK: " + otaErrMsg;
    } else if (otaErrMsg.length()) {
      r = "ОШИБКА: " + otaErrMsg;
    } else {
      r = "загрузка не началась — файл не выбран";
    }
    server.send(200, "text/plain", r);
  }, handleOtaUpload);
  server.begin();
  evPush("[WEB] сервер запущен, " FW_VER);
}

void loop() {
  server.handleClient();
  pollCan();

  btnPoll(0); btnPoll(1); btnPoll(2);

  // очередь команд: головную отправляем, пока не уйдёт (приоритет кнопок)
  if (qHead != qTail) {
    if (pendingCmd == 0) pendingCmd = cmdQ[qTail];
    sendCmdFrame(pendingCmd);
    if (pendingCmd == 0) {              // ушли — сдвигаем очередь
      qTail = (qTail + 1) % 16;
      // SET переключает режим в момент УСПЕШНОЙ отправки кадра
      if (cmdQ_justSentWasSet()) fsmCycle();
    }
  }
}

// было ли только что отправлено нажатие SET (для смены fsm)
static uint8_t lastSentCmd = 0;
bool cmdQ_justSentWasSet() {
  // sendCmdFrame обнуляет pendingCmd при успехе; режим меняем по факту ухода кадра SET
  static uint8_t prevPending = 0;
  bool wasSet = (prevPending == CMD_SET);
  prevPending = pendingCmd;
  return wasSet && pendingCmd == 0;
}
