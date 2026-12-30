/*
  =====================================================================
  GRANTA CAN PROBE v2.2 — испытательный стенд кадра 4A2 (ЭБУ Лада Гранта)
  ---------------------------------------------------------------------
  Изменения v2.2 относительно v2.1:
  * АВТОСТАРТА НЕТ: прогон запускается ТОЛЬКО кнопкой «Прогнать все тесты»
    на веб-странице. Подал питание — плата ждёт, фон шлёт, тестов нет.
  * «СТОП» исправлен: прогон неблокирующий (машина состояний на millis()),
    веб-сервер не замирает, «Стоп» останавливает прогон в любой момент,
    в том числе посреди тишины T9 (фон возвращается сразу).
  * «СКАЧАТЬ ЛОГ» отдаёт ФАЙЛ, а не страницу: Content-Disposition:
    attachment + charset=utf-8. Кракозябры в браузере ушли.
  * Флуд «TX ОШИБКА передачи» убран: ошибка пишется один раз при первом
    отказе и напоминание раз в ~30 попыток. (На столе без машины это норма:
    кадр никто не подтверждает ACK. В машине с подключённым CAN ошибки нет.)
  * Всё из v2.1 сохранено: 39 шагов (T0a-c, T1-T4, T5a-l, T6a/b, T7a-d,
    T8a-l, T9, T10), автоКС base[б1&3] (XOR 0x40 при б0=40/80; 00 -> чистая
    base; б1=0x10 -> 0x45), фон 00 20 84 каждые 100 мс, HB раз в 10 с,
    журнал 500 строк + копия в LittleFS (ротация 200 КБ), /bgms, коррелятор
    [СВЯЗКА], OTA из v3.5 один в один (диагностика разделов и отказов словами).
  ВАЖНО для OTA: Partition Scheme = «8M with spiffs (3MB APP/1.5MB SPIFFS)»
  — та же схема, что в CI. Не менять после первой прошивки по USB!
  =====================================================================
*/

#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <FS.h>
#include <LittleFS.h>
#include "esp_partition.h"
#include "driver/twai.h"

// ====================== НАСТРОЙКИ ======================
#define FW_VERSION      "v2.2"
#define FW_BUILD        __DATE__

const char* AP_SSID = "CanGR";        // имя точки доступа
const char* AP_PASS = "granta2026";   // пароль (не меньше 8 символов)

#define CAN_TX_PIN   16   // пин CAN TX  — сверить с монтажом
#define CAN_RX_PIN   17   // пин CAN RX  — сверить с монтажом

// макрос-функции: вызов СО СКОБКАМИ обязателен
#define CAN_BAUD      TWAI_TIMING_CONFIG_500KBITS()
#define CAN_FILTER    TWAI_FILTER_CONFIG_ACCEPT_ALL()

// --- ID кадров ---
#define ID_TX  0x4A2   // наш кадр (эмуляция подрулевого)
#define ID_RX  0x35D   // кадр статуса ЭБУ

// --- тайминги прогона ---
#define CMD_GAP_MS    250    // между повторами внутри шага
#define STAGE_GAP_MS  5000   // между шагами
#define T9_SILENCE_MS 10000  // тишина в T9
#define BG_PERIOD_MS  100    // период фонового кадра
#define FS_LOG_MAX    200000 // ротация файла лога, байт

// --- таблица третьего байта (194 кадра логов 7/8/9) ---
const uint8_t TBL[4] = { 0x84, 0xC8, 0x1C, 0x50 };

// --- таблица тестов: 39 шагов, НЕ МЕНЯТЬ БЕЗ СНАЧАЛА ---
// поля: имя, б0, б1, б2 (0xFF и 0 — явные значения для КС-тестов),
//       число повторов (0 = шаг-тишина T9)
struct TestStep { const char* name; uint8_t b0; uint8_t b1; int16_t b2; uint8_t reps; };
const TestStep TESTS[] = {
  {"T0a б0=40 голый (лампа круиза?)", 0x40, 0x00, 0x00, 3},
  {"T0b б0=80 голый (лампа ограничителя?)", 0x80, 0x00, 0x00, 3},
  {"T0c б0=00 голый (сброс ламп?)", 0x00, 0x00, 0x00, 3},
  {"T1 40 21 автоКС (выбор круиза)", 0x40, 0x21, -1, 3},
  {"T2 40 25 автоКС", 0x40, 0x25, -1, 3},
  {"T3 40 29 автоКС", 0x40, 0x29, -1, 3},
  {"T4 40 2D автоКС", 0x40, 0x2D, -1, 3},
  {"T5a 40 20 автоКС", 0x40, 0x20, -1, 2},
  {"T5b 40 21 автоКС", 0x40, 0x21, -1, 2},
  {"T5c 40 22 автоКС", 0x40, 0x22, -1, 2},
  {"T5d 40 23 автоКС", 0x40, 0x23, -1, 2},
  {"T5e 40 24 автоКС", 0x40, 0x24, -1, 2},
  {"T5f 40 25 автоКС", 0x40, 0x25, -1, 2},
  {"T5g 40 26 автоКС", 0x40, 0x26, -1, 2},
  {"T5h 40 27 автоКС", 0x40, 0x27, -1, 2},
  {"T5i 40 28 автоКС", 0x40, 0x28, -1, 2},
  {"T5j 40 29 автоКС", 0x40, 0x29, -1, 2},
  {"T5k 40 2A автоКС", 0x40, 0x2A, -1, 2},
  {"T5l 40 2B автоКС", 0x40, 0x2B, -1, 2},
  {"T6a 00 20 б2=00 (КС нулевая)", 0x00, 0x20, 0x00, 3},
  {"T6b 40 21 б2=FF (битая КС)", 0x40, 0x21, 0xFF, 3},
  {"T7a 80 21 автоКС (выбор ограничителя)", 0x80, 0x21, -1, 3},
  {"T7b 80 25 автоКС", 0x80, 0x25, -1, 3},
  {"T7c 80 29 автоКС", 0x80, 0x29, -1, 3},
  {"T7d 80 2D автоКС", 0x80, 0x2D, -1, 3},
  {"T8a 80 20 автоКС", 0x80, 0x20, -1, 2},
  {"T8b 80 21 автоКС", 0x80, 0x21, -1, 2},
  {"T8c 80 22 автоКС", 0x80, 0x22, -1, 2},
  {"T8d 80 23 автоКС", 0x80, 0x23, -1, 2},
  {"T8e 80 24 автоКС", 0x80, 0x24, -1, 2},
  {"T8f 80 25 автоКС", 0x80, 0x25, -1, 2},
  {"T8g 80 26 автоКС", 0x80, 0x26, -1, 2},
  {"T8h 80 27 автоКС", 0x80, 0x27, -1, 2},
  {"T8i 80 28 автоКС", 0x80, 0x28, -1, 2},
  {"T8j 80 29 автоКС", 0x80, 0x29, -1, 2},
  {"T8k 80 2A автоКС", 0x80, 0x2A, -1, 2},
  {"T8l 80 2B автоКС", 0x80, 0x2B, -1, 2},
  {"T9 тишина 10 с (фон ВЫКЛ)", 0x00, 0x00, 0x00, 0},
  {"T10 контрольный 40 21 автоКС", 0x40, 0x21, -1, 3},
};
const int N_STEPS = sizeof(TESTS) / sizeof(TESTS[0]);

// ==================== СОСТОЯНИЕ ====================
WebServer server(80);

int      runStep = -1;      // индекс шага, -1 = прогон не идёт
uint8_t  repDone = 0;
uint32_t stepMark = 0, repMark = 0;
bool     bgOn = true;       // фоновый кадр вкл/выкл
uint32_t bgPeriodMs = BG_PERIOD_MS;
uint32_t bgMark = 0;
bool     bgLogged = false;  // чтобы не спамить о фоне
bool     bgSuspended = false; // T9 глушит фон
int      txErrStreak = 0;
uint32_t hbMark = 0;

// 35D и коррелятор
bool     ebuSeen = false;
uint8_t  ebu4 = 0, ebu5 = 0, ebu6 = 0;
uint32_t lastCmdMark = 0;
char     lastCmdDesc[48] = "-";

// журнал
#define EVT_N 10
char evt[EVT_N][96];
int  evtHead = 0, evtCnt = 0;
#define JRN_N 500
char     jrn[JRN_N][96];
int      jrnHead = 0;
uint16_t jrnCnt = 0;
bool     fsOk = false;

// OTA
bool     otaDone = false;
char     otaMsg[200] = "";
uint32_t otaRebootAt = 0;

// ==================== ЖУРНАЛ ====================
void evtLine(const char* line) {
  char full[112];
  snprintf(full, sizeof(full), "[T+%lu] %s", (unsigned long)millis(), line);
  snprintf(evt[evtHead], sizeof(evt[0]), "%s", full);
  evtHead = (evtHead + 1) % EVT_N;
  if (evtCnt < EVT_N) evtCnt++;
  snprintf(jrn[jrnHead], sizeof(jrn[0]), "%s", full);
  jrnHead = (jrnHead + 1) % JRN_N;
  if (jrnCnt < JRN_N) jrnCnt++;
  Serial.println(full);
  if (fsOk) {
    File f = LittleFS.open("/log.txt", "a");
    if (f) {
      f.println(full);
      f.close();
      f = LittleFS.open("/log.txt", "r");
      if (f) {
        if (f.size() > FS_LOG_MAX) { f.close(); LittleFS.remove("/log.txt"); }
        else f.close();
      }
    }
  }
}

void vlog(const char* fmt, va_list ap) {
  char line[96];
  vsnprintf(line, sizeof(line), fmt, ap);
  evtLine(line);
}

void pushEvt(const char* fmt, ...) {
  va_list ap; va_start(ap, fmt);
  vlog(fmt, ap);
  va_end(ap);
}

void pushEvtF(const char* fmt, ...) {
  va_list ap; va_start(ap, fmt);
  vlog(fmt, ap);
  va_end(ap);
}

// ==================== КАДРЫ 4A2 ====================
// автоКС: б1=0x10 -> 0x45; б0=00 -> чистая base; б0=40/80 -> base XOR 0x40
uint8_t autoKS(uint8_t b0, uint8_t b1) {
  if (b1 == 0x10) return 0x45;
  uint8_t base = TBL[b1 & 3];
  return (b0 == 0x00) ? base : (uint8_t)(base ^ 0x40);
}

// отправка кадра 8 байт. logOk=true — логировать сам кадр (не спамим фоном)
bool send4a2(uint8_t b0, uint8_t b1, uint8_t b2, bool logOk) {
  twai_message_t m = {};
  m.identifier = ID_TX;
  m.extd = 0; m.rtr = 0; m.data_length_code = 8;
  m.data[0] = b0; m.data[1] = b1; m.data[2] = b2;
  // б3..б7 остаются нулями
  esp_err_t r = twai_transmit(&m, pdMS_TO_TICKS(0));
  if (r == ESP_OK) {
    txErrStreak = 0;
    if (logOk) pushEvt("[TX] 4A2: %02X %02X %02X", b0, b1, b2);
    return true;
  }
  txErrStreak++;
  if (txErrStreak == 1)
    pushEvt("[TX] ОШИБКА передачи (шина не отвечает — ACK нет; на столе без машины это норма)");
  else if (txErrStreak % 30 == 0)
    pushEvt("[TX] шина всё ещё не отвечает (%d попыток)", txErrStreak);
  return false;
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
  if (d[0] < 7) return;
  uint8_t b4 = d[4], b5 = d[5], b6 = d[6];
  bool changed = (!ebuSeen) || (b4 != ebu4) || (b5 != ebu5) || (b6 != ebu6);
  ebu4 = b4; ebu5 = b5; ebu6 = b6; ebuSeen = true;
  if (!changed) return;
  char bits[32]; bitsStr(b4, bits, sizeof(bits));
  if (millis() - lastCmdMark < 10000) {
    pushEvtF("[СВЯЗКА] %s -> через %lums: б4=0x%02X (%s) | б5=0x%02X б6=0x%02X",
             lastCmdDesc, (unsigned long)(millis() - lastCmdMark), b4, bits, b5, b6);
  } else {
    pushEvt("[КП] 35D б4=0x%02X биты %s | б5=0x%02X б6=0x%02X", b4, bits, b5, b6);
  }
}

// ==================== ПРОГОН: неблокирующая машина состояний ====================
void startRun() {
  bool was = (runStep >= 0);
  runStep = 0; repDone = 0;
  stepMark = millis();
  repMark = millis() - CMD_GAP_MS;
  pushEvtF(was ? "[ПРОГОН] перезапущен с шага 1" : "[ПРОГОН] ЗАПУЩЕН кнопкой: 39 шагов, ~4 мин");
}

void stopRun() {
  if (runStep >= 0) {
    runStep = -1;
    bgSuspended = false;   // если остановили посреди T9 — фон вернётся
    pushEvtF("[ПРОГОН] ОСТАНОВЛЕН кнопкой");
  } else {
    pushEvtF("[ПРОГОН] не идёт — останавливать нечего");
  }
}

void nextStep() {
  runStep++;
  if (runStep >= N_STEPS) {
    runStep = -1;
    pushEvtF("[ПРОГОН] ЗАВЕРШЁН");
  } else {
    repDone = 0;
    repMark = millis() - CMD_GAP_MS;
    stepMark = millis();
  }
}

void runTick() {
  if (runStep < 0) return;
  const TestStep& s = TESTS[runStep];
  if (s.reps == 0) {  // шаг тишины T9
    if (!bgSuspended) {
      bgSuspended = true;
      pushEvtF("--- %s: фон ВЫКЛ ---", s.name);
    }
    if (millis() - stepMark >= T9_SILENCE_MS) {
      bgSuspended = false;
      pushEvtF("--- фон снова ВКЛ ---");
      nextStep();
    }
    return;
  }
  if (repDone < s.reps) {
    if (millis() - repMark >= CMD_GAP_MS) {
      repMark = millis();
      if (repDone == 0) pushEvtF("--- %s ---", s.name);
      uint8_t b2 = (s.b2 >= 0) ? (uint8_t)s.b2 : autoKS(s.b0, s.b1);
      send4a2(s.b0, s.b1, b2, repDone == 0);
      lastCmdMark = millis();
      snprintf(lastCmdDesc, sizeof(lastCmdDesc), "%s", s.name);
      repDone++;
    }
  } else if (millis() - stepMark >= STAGE_GAP_MS) {
    nextStep();
  }
}

// ==================== ФОН И HB ====================
void bgTick() {
  if (!bgOn || bgSuspended) return;
  if (millis() - bgMark < bgPeriodMs) return;
  bgMark = millis();
  if (!bgLogged) {
    pushEvtF("[ФОН] 00 20 84 каждые %lums", (unsigned long)bgPeriodMs);
    bgLogged = true;
  }
  send4a2(0x00, 0x20, TBL[0], false);
}

void hbTick() {
  if (millis() - hbMark < 10000) return;
  hbMark = millis();
  if (ebuSeen) pushEvtF("[HB] 35D: б4=0x%02X б5=0x%02X б6=0x%02X", ebu4, ebu5, ebu6);
  else         pushEvtF("[HB] 35D нет");
}

// ==================== OTA: диагностика разделов ====================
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
  esp_partition_iterator_release(it);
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

// ==================== СТАРТ ====================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.printf("Granta CAN probe %s (%s)\n", FW_VERSION, FW_BUILD);

  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t  t = CAN_BAUD;
  twai_filter_config_t  f = CAN_FILTER;
  if (twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK)
    Serial.println("CAN: OK, 500 kbit/s");
  else
    Serial.println("CAN: ОШИБКА инициализации");

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("WiFi AP: %s  IP: %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
  Serial.printf("OTA-разделов в схеме памяти: %d\n", countOtaPartitions());

  fsOk = LittleFS.begin(true);
  Serial.printf("LittleFS: %s\n", fsOk ? "OK" : "нет (лог только в памяти)");

  pushEvtF("Старт %s — прогон ТОЛЬКО по кнопке", FW_VERSION);

  setupWeb();
}

// ==================== WEB ====================
const char MAIN_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Granta CAN probe v2.2</title><style>
body{font-family:sans-serif;background:#111;color:#eee;margin:0;padding:16px;max-width:560px;margin:auto}
h1{font-size:1.3em;margin:.2em 0} .ver{color:#8f8}
button{padding:12px 10px;font-size:1em;border-radius:8px;border:1px solid #555;background:#333;color:#eee;margin:3px 2px;min-width:120px}
button:active{background:#555}
.st{color:#9ab;font-size:.9em;margin:6px 0}
.st b{color:#fff}
.log{background:#000;border:1px solid #333;border-radius:8px;padding:8px;font-family:monospace;font-size:.78em;white-space:pre-wrap;min-height:220px;color:#cfc;max-height:60vh;overflow-y:auto}
.foot{color:#666;font-size:.8em;margin-top:10px}
a{color:#7cf}
</style></head><body>
<h1>Granta CAN probe <span class="ver" id="ver">v2.2</span></h1>
<button onclick="send('run')">Прогнать все тесты</button>
<button onclick="send('stop')">Стоп</button>
<button onclick="send('bg')">Фон вкл/выкл</button>
<button onclick="send('clear')">Очистить</button>
<a href="/dl"><button>Скачать лог</button></a>
<a href="/ota"><button>Прошивка (OTA)</button></a>
<div class="st" id="st1">…</div>
<div class="st" id="st2">…</div>
<div class="st" id="st3">…</div>
<div class="log" id="log"></div>
<div class="foot">CAN: TX 4A2 / RX 35D &middot; обновление раз в секунду</div>
<script>
let lastLog='';
function send(k){fetch('/btn?k='+k).then(()=>refresh());}
function refresh(){
 fetch('/status').then(r=>r.json()).then(s=>{
  document.getElementById('ver').textContent=s.ver;
  document.getElementById('st1').innerHTML='Фон: <b>'+(s.bg?'вкл':'выкл')+'</b>, период <b>'+s.bgms+' мс</b> | журнал: '+s.jrn+' стр. | OTA-разделов: '+s.otaN;
  document.getElementById('st2').innerHTML = s.run>=0
    ? 'Прогон: <b>шаг '+(s.run+1)+'/39</b>: '+s.stepName
    : 'Прогон: <b>простой</b> — тесты запускаются кнопкой';
  document.getElementById('st3').textContent = s.ebu ? ('35D: б4=0x'+s.b4.toString(16)+' б5=0x'+s.b5.toString(16)+' б6=0x'+s.b6.toString(16)) : '35D нет';
  if(s.log!==lastLog){document.getElementById('log').textContent=s.log;lastLog=s.log;}
 });
}
setInterval(refresh,1000);refresh();
</script></body></html>
)rawliteral";

const char OTA_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>OTA — Granta CAN probe</title><style>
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
 if(s.otaN>0){ m.className='msg ok'; m.textContent='OK: место для OTA есть. Выберите .bin файл и нажмите ПРОШИТЬ.\nСхема памяти: 8M with spiffs (3MB APP/1.5MB SPIFFS) — не меняйте её!'; }
 else { m.className='msg err'; m.textContent='В текущей схеме памяти НЕТ OTA-разделов.\nВ Arduino IDE: Инструменты -> Partition Scheme -> выберите "8M with spiffs (3MB APP/1.5MB SPIFFS)" и перепрошейте плату ПО USB один раз. После этого OTA заработает.\nСхему после этого НЕ МЕНЯТЬ — иначе OTA слетает.'; }
});
async function up(){
 let f=document.getElementById('f').files[0];
 let m=document.getElementById('msg');
 if(!f){ m.className='msg err'; m.textContent='Выберите файл прошивки (.bin)'; return; }
 if(!f.name.toLowerCase().endsWith('.bin')){
   m.className='msg err';
   m.textContent='Файл не .bin: выбран "'+f.name+'". Нужен скомпилированный бинарник:\nв IDE: Скетч -> Экспорт скомпилированного бинарника,\nили скачайте granta_logger.ino.bin из артефактов GitHub CI'; return;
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
    String j = String("{\"ver\":\"") + FW_VERSION + "\",\"build\":\"" + FW_BUILD +
               "\",\"run\":" + String(runStep) +
               ",\"stepName\":\"" + (runStep >= 0 ? TESTS[runStep].name : "") + "\"" +
               ",\"bg\":" + String(bgOn ? 1 : 0) +
               ",\"bgms\":" + String((unsigned long)bgPeriodMs) +
               ",\"jrn\":" + String(jrnCnt) +
               ",\"ebu\":" + String(ebuSeen ? 1 : 0) +
               ",\"b4\":" + String(ebuSeen ? (int)ebu4 : -1) +
               ",\"b5\":" + String(ebuSeen ? (int)ebu5 : -1) +
               ",\"b6\":" + String(ebuSeen ? (int)ebu6 : -1) +
               ",\"otaN\":" + String(countOtaPartitions()) +
               String(",\"log\":\"") + logText() + "\"}";
    j.replace("\n", "\\n");
    server.send(200, "application/json", j);
  });

  server.on("/otainfo", HTTP_GET, []() {
    server.send(200, "application/json",
      String("{\"otaN\":") + String(countOtaPartitions()) + "}");
  });

  server.on("/btn", HTTP_GET, []() {
    String k = server.hasArg("k") ? server.arg("k") : "";
    if (k == "run") startRun();
    else if (k == "stop") stopRun();
    else if (k == "bg") {
      bgOn = !bgOn;
      if (bgOn) bgLogged = false;
      pushEvtF("[ФОН] %s", bgOn ? "ВКЛ" : "ВЫКЛ");
    }
    else if (k == "clear") {
      evtCnt = 0; evtHead = 0; jrnCnt = 0; jrnHead = 0;
      if (fsOk) LittleFS.remove("/log.txt");
      pushEvtF("[ЖУРНАЛ] очищен");
    }
    server.send(200, "application/json", String("{\"ok\":1}"));
  });

  server.on("/bgms", HTTP_GET, []() {
    if (server.hasArg("ms")) {
      long v = server.arg("ms").toInt();
      if (v >= 20 && v <= 10000) {
        bgPeriodMs = (uint32_t)v;
        bgLogged = false;
        pushEvtF("[ФОН] период %lums", (unsigned long)v);
      }
    }
    server.send(200, "application/json", String("{\"bgms\":") + String((unsigned long)bgPeriodMs) + "}");
  });

  // ---- скачивание журнала ФАЙЛОМ (не страница): attachment + utf-8 ----
  server.on("/dl", HTTP_GET, []() {
    server.sendHeader("Content-Disposition", "attachment; filename=\"granta_log.txt\"");
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, "text/plain; charset=utf-8", "");
    server.sendContent("=== Granta CAN probe v2.2, журнал ===\r\n");
    String chunk = "";
    for (uint16_t i = 0; i < jrnCnt; i++) {
      int idx = (jrnHead - jrnCnt + i + JRN_N) % JRN_N;
      chunk += jrn[idx];
      chunk += "\r\n";
      if (chunk.length() > 1600) { server.sendContent(chunk); chunk = ""; }
    }
    if (chunk.length()) server.sendContent(chunk);
    server.sendContent("=== КОНЕЦ ===\r\n");
  });

  // ---- загрузка прошивки (OTA из v3.5, дословно) ----
  server.on("/upload", HTTP_POST,
    []() {
      if (otaDone) {
        server.send(200, "application/json", "{\"ok\":true,\"msg\":\"Прошивка записана и проверена\"}");
        otaRebootAt = millis() + 800;
      } else {
        server.send(500, "application/json", String("{\"ok\":false,\"msg\":\"") + otaMsg + "\"}");
      }
    },
    []() {
      HTTPUpload& up = server.upload();
      if (up.status == UPLOAD_FILE_START) {
        otaDone = false; otaMsg[0] = 0;
        String fn = up.filename;
        if (!fn.endsWith(".bin")) {
          snprintf(otaMsg, sizeof(otaMsg), "ОТКАЗ: файл не .bin — выбран файл «%s». Нужен granta_logger.ino.bin из артефактов CI или Экспорт скомпилированного бинарника.", fn.c_str());
          return;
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

  bgTick();     // фоновый кадр (кроме T9)
  runTick();    // шаги прогона
  hbTick();     // HB раз в 10 с

  twai_message_t rx;
  while (twai_receive(&rx, pdMS_TO_TICKS(0)) == ESP_OK) {
    if (rx.identifier == ID_RX) on35D(rx.data);
  }
}
