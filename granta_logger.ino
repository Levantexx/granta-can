/*
 *  mmc_core 1.6.5-test  —  Lada Granta FL, круиз-контроль на ESP32-S3 N16R8
 *  ------------------------------------------------------------------
 *  Что изменилось в 1.6.5-test относительно 1.6.4-test:
 *   1. Машина состояний запроса: один запрос в шину -> ждём ответ до 3 с
 *      (WAIT продлевает ожидание), тишина -> пауза 500 мс -> повтор.
 *      Раньше запросы сыпались каждые 500 мс поверх ещё неотвеченных.
 *   2. После открытого сеанса (50 03) периодика шлёт 01 0D, до сеанса — 10 03.
 *   3. ОПРОС ЭБУ: 10 03 -> пауза 150 мс -> 01 0D (последовательность).
 *   4. При повторяющихся WAIT красная строка подсказывает выключить зажигание.
 *   5. Сохранено: буферная запись, СТОП, AP_SSID "cangr", разбор 50/41/7F/FC.
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <FS.h>
#include <LittleFS.h>
#include <driver/twai.h>

#define FW_VERSION     "1.6.5-test"
#define AP_SSID        "cangr"
#define CAN_TX_PIN     GPIO_NUM_16
#define CAN_RX_PIN     GPIO_NUM_17
#define LOG_PATH       "/mmc_log.txt"
#define LOG_MAX_BYTES  (1400UL * 1024UL)
#define RAM_LOG_LINES  150
#define FLUSH_INTERVAL 1000
#define FLUSH_SIZE     1500
#define RESP_TIMEOUT   3000      // мс ожидания ответа на запрос
#define RETRY_PAUSE    500       // мс паузы после тишины
#define POLL_PERIOD    500       // мс период опроса при открытом сеансе

WebServer server(80);

// ================= СОСТОЯНИЕ =================
struct St {
  bool  sessionOpen = false;
  bool  cruiseMain  = false;
  bool  cruiseSl    = false;
  int   speed    = 0;
  int   setpoint = 0;
  bool  lampCruise = false;
  bool  lampSl     = false;
  bool  recording  = false;
  bool  modeFull   = true;
  uint8_t fsm = 0;
  String e2c = "--";
  String e2d = "0";
  String ad8 = "0x0";
  String idCmd = "1003";
  String lastErr = "";
} st;

// --- машина состояний UDS-транзакции ---
enum TxState { TX_IDLE, TX_AWAIT };
TxState txState = TX_IDLE;
uint32_t txNextAt = 0;       // когда можно послать следующий запрос
uint32_t txDeadline = 0;     // до какого момента ждём ответ
uint8_t  waitCount = 0;
bool     pollPending = false;
uint32_t pollAt = 0;

uint32_t recBytes = 0;
String ramLog[RAM_LOG_LINES];
int ramHead = 0, ramCount = 0;

String flushBuf = "";
uint32_t lastFlush = 0;
File logFile;

// ================= CAN =================
static const uint32_t ID_ECU_REQ = 0x7E0;
static const uint32_t ID_ECU_RSP = 0x7E8;
static const uint32_t ID_LAMPS   = 0x35D;
static const uint32_t ID_EXTRA   = 0x4A2;

static const uint8_t FRM_HANDSHAKE[8] = {0x02,0x10,0x03,0x00,0x00,0x00,0x00,0x00};
static const uint8_t FRM_POLL[8]      = {0x02,0x01,0x0D,0x00,0x00,0x00,0x00,0x00};

static const uint8_t CMD_MAIN_ON[8]   = {0};
static const uint8_t CMD_MAIN_OFF[8]  = {0};
static const uint8_t CMD_SET[8]       = {0};
static const uint8_t CMD_SET_SL[8]    = {0};
static const uint8_t CMD_UP[8]        = {0};
static const uint8_t CMD_DOWN[8]      = {0};
static const uint8_t CMD_OFF[8]       = {0};

bool isCruiseId(uint32_t id) {
  return (id == ID_ECU_REQ || id == ID_ECU_RSP || id == ID_LAMPS || id == ID_EXTRA);
}

String hex8(uint8_t b) {
  char buf[3];
  sprintf(buf, "%02X", b);
  return String(buf);
}

// ================= ЖУРНАЛ =================
void ramLogPush(const String& line) {
  ramLog[ramHead] = line;
  ramHead = (ramHead + 1) % RAM_LOG_LINES;
  if (ramCount < RAM_LOG_LINES) ramCount++;
}

void flushLog() {
  if (flushBuf.length() == 0) return;
  if (logFile) {
    logFile.print(flushBuf);
    logFile.flush();
  }
  recBytes += flushBuf.length();
  flushBuf = "";
  lastFlush = millis();
}

void logStartRecording() {
  if (!LittleFS.exists(LOG_PATH)) {
    File f = LittleFS.open(LOG_PATH, "w");
    if (f) f.close();
  }
  logFile = LittleFS.open(LOG_PATH, "a");
  recBytes = 0;
  flushBuf = "";
  st.recording = (bool)logFile;
  if (!st.recording) st.lastErr = "Не открыть файл журнала";
}

void logStopRecording() {
  flushLog();
  if (logFile) logFile.close();
  st.recording = false;
}

void fileLogAppend(const String& line) {
  if (!st.recording) return;
  flushBuf += line;
  flushBuf += "\n";
  if (flushBuf.length() >= FLUSH_SIZE || millis() - lastFlush >= FLUSH_INTERVAL)
    flushLog();
  if (recBytes > LOG_MAX_BYTES) {
    logStopRecording();
    st.lastErr = "Журнал заполнен, запись остановлена";
  }
}

void logFrame(const char* tag, uint32_t id, const uint8_t* d, uint8_t len) {
  char line[100];
  int pos = snprintf(line, sizeof(line), "%lu [%s] %03X:", (unsigned long)millis(), tag, (unsigned)id);
  for (uint8_t i = 0; i < len && pos < (int)sizeof(line) - 4; i++)
    pos += snprintf(line + pos, sizeof(line) - pos, " %02X", d[i]);
  ramLogPush(String(line));
  fileLogAppend(String(line));
}

void logMsg(const String& msg) {
  char line[100];
  snprintf(line, sizeof(line), "%lu === %s ===", (unsigned long)millis(), msg.c_str());
  ramLogPush(String(line));
  fileLogAppend(String(line));
}

// ================= CAN TX / RX =================
void canSend(uint32_t id, const uint8_t* d, uint8_t len) {
  if (len == 0) return;
  twai_message_t m = {};
  m.identifier = id;
  m.extd = 0;
  m.data_length_code = len;
  memcpy(m.data, d, len);
  if (twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK)
    logFrame("TX", id, d, len);
  else
    st.lastErr = "Ошибка передачи CAN";
}

void parseUds(const uint8_t* d, uint8_t len) {
  if (len < 2) return;
  uint8_t pci = d[0] >> 4;

  if (pci == 3) {                        // Flow Control от ЭБУ
    uint8_t fs = d[0] & 0x0F;
    st.e2c = "FC";
    st.e2d = hex8(d[1]);
    if (fs == 1) {
      waitCount++;
      txDeadline = millis() + 2000;      // WAIT продлевает ожидание
      st.lastErr = "ЭБУ: WAIT (STmin " + String(d[2]) + " мс)";
      if (waitCount >= 4)
        st.lastErr = "ЭБУ держит WAIT x" + String(waitCount) +
                     " — выключи зажигание на 30 с и попробуй снова";
    } else if (fs == 0) {
      st.lastErr = "ЭБУ: CTS (BS=" + hex8(d[1]) + " STmin " + String(d[2]) + " мс)";
    } else {
      st.lastErr = "ЭБУ: Overflow";
    }
    return;
  }
  if (pci != 0) return;                  // одиночные кадры (SF)

  uint8_t n = d[0] & 0x0F;
  const uint8_t* p = d + 1;
  if (n >= 2 && p[0] == 0x50) {
    st.sessionOpen = true;
    st.e2c = "50";
    st.e2d = hex8(p[1]);
    st.fsm = 1;
    st.lastErr = "СЕАНС ОТКРЫТ (50 " + hex8(p[1]) + ")";
    txState = TX_IDLE;
    txNextAt = millis() + POLL_PERIOD;
    waitCount = 0;
  } else if (n >= 3 && p[0] == 0x41 && p[1] == 0x0D) {
    st.speed = p[2];
    st.e2c = "41";
    st.e2d = hex8(p[2]);
    txState = TX_IDLE;
    txNextAt = millis() + POLL_PERIOD;
  } else if (n >= 3 && p[0] == 0x7F) {
    st.e2c = "7F";
    st.e2d = hex8(p[1]);
    st.lastErr = "UDS NRC 0x" + hex8(p[2]) + " (сервис 0x" + hex8(p[1]) + ")";
    txState = TX_IDLE;
    txNextAt = millis() + RETRY_PAUSE;
  }
}

void rxProcess(const twai_message_t& rx) {
  if (st.recording && (st.modeFull || isCruiseId(rx.identifier)))
    logFrame("RX", rx.identifier, rx.data, rx.data_length_code);

  const uint8_t* d = rx.data;

  if (rx.identifier == ID_ECU_RSP)
    parseUds(d, rx.data_length_code);

  if (rx.identifier == ID_LAMPS && rx.data_length_code >= 7) {
    st.e2d = hex8(rx.data[0]);
    st.ad8 = "0x" + hex8(rx.data[6]);
  }
}

void canTask() {
  twai_message_t rx;
  while (twai_receive(&rx, 0) == ESP_OK)
    rxProcess(rx);
}

// ================= ВЕБ =================
String jsonEscape(const String& s) {
  String o;
  o.reserve(s.length() + 8);
  for (unsigned int i = 0; i < s.length(); i++) {
    char c = s.charAt(i);
    if      (c == '"')  o += "\\\"";
    else if (c == '\\') o += "\\\\";
    else if (c == '\n') o += "\\n";
    else if (c == '\r') o += "\\r";
    else if (c == '/')  o += "\\/";
    else                o += c;
  }
  return o;
}

const char PAGE[] PROGMEM = R"HTML(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>mmc_core %VER%</title><style>
body{background:#111;color:#ddd;font-family:sans-serif;margin:12px}
.card{background:#1d1d1d;border-radius:10px;padding:12px;margin-bottom:12px}
h1{color:#fff;font-size:24px}
b{color:#fff}
.pill{background:#444;border-radius:12px;padding:2px 10px;color:#fff;font-weight:bold}
.dot{display:inline-block;width:12px;height:12px;border-radius:50%;background:#555;margin:0 4px 0 12px;vertical-align:middle}
.dot.on{background:#2ecc71}
.grid{display:grid;grid-template-columns:1fr 1fr 1fr 1fr;gap:8px}
button{background:#37424c;color:#eee;border:0;border-radius:8px;padding:14px 4px;font-size:14px;font-weight:bold}
button.act{border:2px solid #4a9eff;background:#37424c}
#log{background:#000;color:lime;font-family:monospace;font-size:12px;
height:280px;overflow-y:auto;padding:8px;white-space:pre-wrap;border-radius:6px}
.err{color:#ff5555;font-weight:bold;min-height:18px}
a{color:#6cf}
</style></head><body>
<h1>mmc_core %VER%</h1>
<div class="card">
 <div>Состояние: <span class="pill" id="fsm">state_0</span> лампы:
   <span class="dot" id="dCr"></span>КРУИЗ<span class="dot" id="dSl"></span>SL</div>
 <div>скорость <b id="spd">0</b> км/ч | уставка <b id="set">0</b> км/ч</div>
 <div>Регистры: e2c=<span id="e2c">--</span> e2d=<span id="e2d">0</span>
   fsm=<span id="fsmr">0</span> ad8=<span id="ad8">0x0</span> id=<span id="idc">1003</span></div>
 <div>Память журнала (LittleFS): свободно <b id="mem">?</b> КБ из <b id="memt">?</b> КБ</div>
 <div>Запись: <b id="rec">ВЫКЛ</b> | режим: <b id="mode">ПОЛНЫЙ ДАМП</b></div>
 <div class="err" id="err"></div>
</div>
<div class="card"><div class="grid">
 <button onclick="b('MAIN')">MAIN</button><button onclick="b('SET')">SET</button>
 <button onclick="b('SETSL')">SET SL</button><button onclick="b('UP')">UP +1</button>
 <button onclick="b('DOWN')">DOWN -1</button><button onclick="b('OFF')">OFF</button>
 <button onclick="b('CLOSE')">CLOSE</button><button onclick="b('POLL')">ОПРОС ЭБУ</button>
</div></div>
<div class="card"><div class="grid">
 <button onclick="rec('start')">СТАРТ ЗАПИСИ</button>
 <button onclick="rec('stop')">СТОП</button>
 <button id="mFull" onclick="rec('full')">ПОЛНЫЙ ДАМП</button>
 <button id="mCr" onclick="rec('cruise')">ТОЛЬКО КРУИЗ</button>
 <button onclick="rec('clear')">ОЧИСТИТЬ</button>
</div></div>
<div class="card"><div id="log"></div>
 <a href="/log" download="mmc_log.txt">скачать журнал</a> |
 <a href="/ota">OTA-прошивка</a></div>
<script>
function b(x){fetch('/btn?b='+x).then(r=>r.json()).then(refresh)}
function rec(x){fetch('/rec?act='+x).then(r=>r.json()).then(refresh)}
function refresh(j){
 document.getElementById('fsm').textContent='state_'+j.fsm;
 d('dCr',j.lc);d('dSl',j.sl);
 document.getElementById('spd').textContent=j.spd;
 document.getElementById('set').textContent=j.set;
 document.getElementById('e2c').textContent=j.e2c;
 document.getElementById('e2d').textContent=j.e2d;
 document.getElementById('fsmr').textContent=j.fsm;
 document.getElementById('ad8').textContent=j.ad8;
 document.getElementById('idc').textContent=j.idc;
 document.getElementById('mem').textContent=j.mem;
 document.getElementById('memt').textContent=j.memt;
 document.getElementById('rec').textContent=j.rec?'ЗАПИСЬ':'ВЫКЛ';
 document.getElementById('mode').textContent=j.mode?'ПОЛНЫЙ ДАМП':'ТОЛЬКО КРУИЗ';
 document.getElementById('err').textContent=j.err;
 document.getElementById('log').textContent=j.tail;
 document.getElementById('mFull').className=j.mode?'act':'';
 document.getElementById('mCr').className=j.mode?'':'act';
}
function d(id,on){document.getElementById(id).className='dot'+(on?' on':'')}
setInterval(()=>fetch('/api').then(r=>r.json()).then(refresh).catch(()=>{}),1000);
fetch('/api').then(r=>r.json()).then(refresh);
</script></body></html>
)HTML";

void buildApi(String& out) {
  uint32_t total = LittleFS.totalBytes() / 1024;
  uint32_t used  = LittleFS.usedBytes() / 1024;
  String tail = "";
  for (int i = 0; i < ramCount; i++) {
    int idx = (ramHead - ramCount + i + RAM_LOG_LINES) % RAM_LOG_LINES;
    tail += ramLog[idx] + "\n";
  }
  out = "{";
  out += "\"fsm\":" + String(st.fsm) + ",";
  out += "\"lc\":" + String(st.lampCruise ? 1 : 0) + ",";
  out += "\"sl\":" + String(st.lampSl ? 1 : 0) + ",";
  out += "\"spd\":" + String(st.speed) + ",";
  out += "\"set\":" + String(st.setpoint) + ",";
  out += "\"e2c\":\"" + jsonEscape(st.e2c) + "\",";
  out += "\"e2d\":\"" + jsonEscape(st.e2d) + "\",";
  out += "\"ad8\":\"" + jsonEscape(st.ad8) + "\",";
  out += "\"idc\":\"" + jsonEscape(st.idCmd) + "\",";
  out += "\"mem\":" + String(total - used) + ",";
  out += "\"memt\":" + String(total) + ",";
  out += "\"rec\":" + String(st.recording ? 1 : 0) + ",";
  out += "\"mode\":" + String(st.modeFull ? 1 : 0) + ",";
  out += "\"err\":\"" + jsonEscape(st.lastErr) + "\",";
  out += "\"tail\":\"" + jsonEscape(tail) + "\"}";
}

void handleRoot() {
  String p = PAGE;
  p.replace("%VER%", FW_VERSION);
  server.send(200, "text/html; charset=utf-8", p);
}

void handleApi() {
  String j;
  buildApi(j);
  server.send(200, "application/json; charset=utf-8", j);
}

void handleBtn() {
  String b = server.arg("b");
  if (b == "MAIN") {
    st.cruiseMain = !st.cruiseMain;
    if (st.cruiseMain) { if (st.sessionOpen) st.fsm = 2; else st.lastErr = "MAIN: нет сеанса с ЭБУ"; }
    else { st.setpoint = 0; st.cruiseSl = false; }
    // canSend(ID_ECU_REQ, CMD_MAIN_ON / CMD_MAIN_OFF, 8);  // TODO: байты из DLL
  } else if (b == "SET") {
    if (st.cruiseMain && st.speed > 0) st.setpoint = st.speed;
  } else if (b == "SETSL") {
    if (st.cruiseMain && st.speed > 0) { st.setpoint = st.speed; st.cruiseSl = true; }
  } else if (b == "UP") {
    if (st.cruiseMain) st.setpoint++;
  } else if (b == "DOWN") {
    if (st.cruiseMain) st.setpoint--;
  } else if (b == "OFF") {
    st.cruiseMain = false; st.cruiseSl = false; st.setpoint = 0; st.fsm = 0;
  } else if (b == "CLOSE") {
    st.sessionOpen = false; st.fsm = 0; st.e2c = "--";
  } else if (b == "POLL") {
    // правильная последовательность: рукопожатие -> пауза 150 мс -> опрос
    canSend(ID_ECU_REQ, FRM_HANDSHAKE, 8);
    pollPending = true;
    pollAt = millis() + 150;
    txState = TX_AWAIT;
    txDeadline = millis() + RESP_TIMEOUT;
    waitCount = 0;
    st.idCmd = "010D";
  }
  String j; buildApi(j);
  server.send(200, "application/json; charset=utf-8", j);
}

void handleRec() {
  String a = server.arg("act");
  if (a == "start") {
    logStartRecording();
    if (st.recording)
      logMsg(st.modeFull ? "ЗАПИСЬ СТАРТ | режим: ПОЛНЫЙ ДАМП"
                         : "ЗАПИСЬ СТАРТ | режим: ТОЛЬКО КРУИЗ");
  } else if (a == "stop") {
    logStopRecording();
    logMsg("ЗАПИСЬ СТОП");
  } else if (a == "full")   { st.modeFull = true; }
  else if (a == "cruise")   { st.modeFull = false; }
  else if (a == "clear") {
    logStopRecording();
    LittleFS.remove(LOG_PATH);
    ramCount = 0; ramHead = 0;
    logMsg("Журнал очищен");
  }
  String j; buildApi(j);
  server.send(200, "application/json; charset=utf-8", j);
}

void handleLogDownload() {
  logStopRecording();
  if (!LittleFS.exists(LOG_PATH)) {
    server.send(200, "text/plain; charset=utf-8", "журнал пуст");
    return;
  }
  File f = LittleFS.open(LOG_PATH, "r");
  server.sendHeader("Content-Disposition", "attachment; filename=\"mmc_log.txt\"");
  server.streamFile(f, "application/octet-stream");
  f.close();
}

// ================= OTA =================
void handleOtaGet() {
  server.send(200, "text/html; charset=utf-8",
    "<!DOCTYPE html><html><head><meta charset='utf-8'><title>OTA</title></head>"
    "<body style='background:#111;color:#ddd;font-family:sans-serif'>"
    "<h2>OTA-прошивка mmc_core</h2>"
    "<form method='POST' action='/ota' enctype='multipart/form-data'>"
    "<input type='file' name='firmware' accept='.bin'><br><br>"
    "<button style='padding:12px 24px'>ПРОШИТЬ</button></form>"
    "<p><a style='color:#6cf' href='/'>назад</a></p></body></html>");
}

void handleOtaUpload() {
  static bool otaBusy = false;
  HTTPUpload& up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    otaBusy = true;
    st.lastErr = "OTA: приём прошивки...";
    logStopRecording();
    if (!Update.begin(UPDATE_SIZE_UNKNOWN))
      st.lastErr = "OTA: не начать обновление";
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (Update.write(up.buf, up.currentSize) != up.currentSize)
      st.lastErr = "OTA: ошибка записи";
  } else if (up.status == UPLOAD_FILE_END) {
    if (Update.end(true)) {
      LittleFS.end();
      delay(300);
      ESP.restart();
    } else {
      st.lastErr = "OTA: " + String(Update.getError());
    }
    otaBusy = false;
  }
}

void setupWeb() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/api", HTTP_GET, handleApi);
  server.on("/btn", HTTP_GET, handleBtn);
  server.on("/rec", HTTP_GET, handleRec);
  server.on("/log", HTTP_GET, handleLogDownload);
  server.on("/ota", HTTP_GET, handleOtaGet);
  server.on("/ota", HTTP_POST, []() {
    server.send(200, "text/html; charset=utf-8",
      "<p>Прошивка принята, плата перезагружается...</p>");
  }, handleOtaUpload);
  server.begin();
}

// ================= SETUP / LOOP =================
void setup() {
  Serial.begin(115200);
  if (!LittleFS.begin(true)) Serial.println("LittleFS: ошибка монтирования");

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID);
  Serial.print("AP: "); Serial.print(AP_SSID);
  Serial.print("  IP: "); Serial.println(WiFi.softAPIP());

  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t  t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t  flt = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &flt) == ESP_OK && twai_start() == ESP_OK)
    logMsg(String("mmc_core ") + FW_VERSION + " запущен, AP " AP_SSID);
  else
    st.lastErr = "Ошибка инициализации TWAI";

  setupWeb();
}

uint32_t lastFlushCheck = 0;
void loop() {
  canTask();

  // ОПРОС ЭБУ: досылаем вторую ступень последовательности
  if (pollPending && (int32_t)(millis() - pollAt) >= 0) {
    pollPending = false;
    canSend(ID_ECU_REQ, FRM_POLL, 8);
  }

  // Периодика: один запрос -> ждём ответ -> тишина -> пауза -> повтор
  if (txState == TX_IDLE && (int32_t)(millis() - txNextAt) >= 0) {
    const uint8_t* frm = st.sessionOpen ? FRM_POLL : FRM_HANDSHAKE;
    canSend(ID_ECU_REQ, frm, 8);
    st.idCmd = st.sessionOpen ? "010D" : "1003";
    txState = TX_AWAIT;
    txDeadline = millis() + RESP_TIMEOUT;
  }
  if (txState == TX_AWAIT && (int32_t)(millis() - txDeadline) >= 0) {
    txState = TX_IDLE;
    txNextAt = millis() + RETRY_PAUSE;
  }

  if (st.recording && flushBuf.length() > 0 && millis() - lastFlush >= FLUSH_INTERVAL) {
    lastFlush = millis();
    flushLog();
  }
  server.handleClient();
}
