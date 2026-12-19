// ============================================================================
//  Гранта CAN — логгер + эмулятор круиза            CC 2.5  (20.12.2026)
//  ESP32 (TWAI), шина Гранты (M74CAN), 500 кбит/с
//
//  Что нового в 2.5:
//   - TX-кадры попадают в CSV (метка TX): посылки 0x4A2 впервые видны в логе
//   - атомарный лог: строка целиком в кольцевой буфер — порча строк исключена
//   - честный счётчик «записей» на странице
//   - режим слота переключается со страницы:
//       Одиночный / Пакет 3x50 мс / Цикл 100 мс
//   - панель bus-off удалена (решение от 19.12 — тема закрыта)
//   - приём в приоритете: флаш лога не глушит приём (RX-очередь 128)
//
//  Тест (первая поездка): GATES_ENABLE 0, зажигание, Старт -> 5 c тишины ->
//  кнопки по одной (CC ON, SET, +5, -5, OFF) с паузой 3-5 c -> Стоп -> CSV.
// ============================================================================

#include <WiFi.h>
#include <WebServer.h>
#include <SPIFFS.h>
#include "driver/twai.h"

// ----------------------------- настройки -----------------------------------
#define FW_VERSION    "2.5"
#define WIFI_AP_NAME  "Granta-CAN"
#define WIFI_AP_PASS  "granta2024"
#define TWAI_TX_PIN   4        // ESP32 TX -> TXD трансивера (как в 2.2/2.3)
#define TWAI_RX_PIN   5        // ESP32 RX -> RXD трансивера
#define LOG_FILE      "/log.csv"

#define GATES_ENABLE  0        // 0 = кнопки шлются безусловно

// --- ID кадров ---
#define ID_BTN        0x4A2    // слот кнопок круиза (наш TX / ответ ЭБУ RX)
#define ID_STATUS     0x35D    // статус ЭБУ: d4 лампы/допуск, d5 режим
#define ID_ALIVE      0x2DE    // живость шины, счётчик в старшем нибле d6
#define ID_SETPOINT   0x555    // уставка: d1 - 0x28 = км/ч
#define ID_SESSION    0x551    // поля сессии круиза
#define ID_UDS_REQ    0x7E0
#define ID_UDS_RSP    0x7E8

// --- маски кнопок (гипотеза DLL — сверить первой поездкой) ---
#define BIT_CC_ON  0x01
#define BIT_SET    0x02
#define BIT_SL     0x04
#define BIT_OFF    0x08
#define BIT_UP     0x10   // подтверждено живым кадром 10 00 E9
#define BIT_DOWN   0x20

// --- биты d4 кадра 0x35D ---
#define LAMP_CRUISE  0x80
#define LAMP_SL      0x40
#define LAMP_STOP    0x20
#define ALLOW_C0     0xC0

// --- защитный байт 0x4A2: d2 = (~d0) ^ LUT[счётчик = d1 >> 4] ---
// Подтверждено живыми кадрами (5 совпадений с DLL): LUT[0],[4],[5],[8],[9].
// Остальные значения — из дампа, до первой реакции ЭБУ считать гипотезой.
static const uint8_t CC_CHECK_LUT[16] = {
  0x06, 0x9F, 0x41, 0xA8, 0xE4, 0x58,
  0xB3, 0x1C, 0xC7, 0x73, 0xD2, 0x2B,
  0x86, 0x39, 0xF0, 0x4D
};

// ----------------------------- состояние -----------------------------------
WebServer server(80);

uint8_t  statusD4 = 0, statusD5 = 0;      // из 0x35D
uint8_t  statusNibble = 0;                // младший нибл d5 — идёт в d1 4A2
int16_t  setpointKmh = -1;                // из 0x555
uint32_t last2DEat = 0;
uint8_t  last2DEcnt = 0xFF;
uint32_t lost2DE = 0;

uint32_t rxCount = 0, txCount = 0, respCount = 0;
uint32_t lastTxAt = 0;
char     lastTxStr[24] = "-";

// --- слот 0x4A2 ---
// 0 = одиночный (1 кадр на нажатие), 1 = пакет 3 кадра по 50 мс,
// 2 = цикл 100 мс (маска держится до OFF)
#define SLOT_SINGLE 0
#define SLOT_BURST  1
#define SLOT_CYCLE  2
uint8_t  slotMode = SLOT_SINGLE;
uint8_t  pendingMask = 0;
int8_t   pendingLeft = 0;
uint32_t nextSlotAt = 0;
uint8_t  cycleMask = 0;
uint32_t nextCycleAt = 0;
uint8_t  txCounter = 0;

// --- лог (атомарный кольцевой буфер) ---
#define LOG_LINE_MAX 100
#define LOG_RING     512
static char     logRing[LOG_RING][LOG_LINE_MAX];
static uint16_t logHead = 0, logTail = 0;
static uint32_t recCount = 0, logLost = 0;
static bool     recording = false;
static uint8_t  logFilter = 0;   // 0 = полный стек, 1 = только круизные
static File     logFile;

// --- лента (живой просмотр, последние кадры) ---
#define TAPE_N  48
static char    tapeBuf[TAPE_N][LOG_LINE_MAX];
static uint8_t tapePos = 0;
static bool    tapeFull = false;

// ----------------------------- служебное -----------------------------------
static uint8_t ccCheck(uint8_t d0, uint8_t d1) {
  return (~d0) ^ CC_CHECK_LUT[d1 >> 4];
}

static bool isCruiseId(uint32_t id) {
  return id == ID_BTN || id == ID_STATUS || id == ID_ALIVE ||
         id == ID_SETPOINT || id == ID_SESSION ||
         id == ID_UDS_REQ || id == ID_UDS_RSP ||
         (id >= 0x4A4 && id <= 0x4AE);
}

// Вентиль: при GATES_ENABLE 1 слать только при живом 2DE и допуске 0xC0.
#if GATES_ENABLE
static bool gatesOpen() {
  return (millis() - last2DEat < 200) && ((statusD4 & ALLOW_C0) == ALLOW_C0);
}
#else
static bool gatesOpen() { return true; }
#endif

// ----------------------------- лента ---------------------------------------
static void tapePush(const char *line) {
  strncpy(tapeBuf[tapePos], line, LOG_LINE_MAX - 1);
  tapeBuf[tapePos][LOG_LINE_MAX - 1] = 0;
  tapePos = (tapePos + 1) % TAPE_N;
  if (tapePos == 0) tapeFull = true;
}

// ----------------------------- лог -----------------------------------------
// Атомарность: строка собирается целиком в локальном буфере и кладётся в
// кольцо одним куском. Пишет только главный поток (loop/handleClient),
// гонок с прерываниями нет.
static void logFrame(char dir, uint32_t id, uint8_t len, const uint8_t *d) {
  if (!recording) return;
  if (logFilter == 1 && !isCruiseId(id)) return;

  char line[LOG_LINE_MAX];
  int n = snprintf(line, sizeof(line), "%lu,%c,%lX,%u",
                   (unsigned long)millis(), dir,
                   (unsigned long)id, (unsigned)len);
  for (int i = 0; i < len && n > 0 && n < (int)sizeof(line) - 4; i++)
    n += snprintf(line + n, sizeof(line) - n, ",%02X", d[i]);
  if (n < 0) return;
  line[sizeof(line) - 1] = 0;

  uint16_t nh = (logHead + 1) % LOG_RING;
  if (nh == logTail) { logLost++; return; }      // кольцо полное — не блокируемся
  strncpy(logRing[logHead], line, LOG_LINE_MAX - 1);
  logRing[logHead][LOG_LINE_MAX - 1] = 0;
  logHead = nh;
  recCount++;

  tapePush(line);
}

// Слить до 64 строк одним вызовом write() — короткая блокировка вместо
// посекундных зависаний 2.3.
static void logFlush() {
  if (!recording || !logFile) return;
  if (logTail == logHead) return;
  static char chunk[LOG_LINE_MAX * 64];
  size_t off = 0; int cnt = 0;
  while (logTail != logHead && cnt < 64) {
    size_t L = strlen(logRing[logTail]);
    if (off + L + 1 > sizeof(chunk) - 1) break;
    memcpy(chunk + off, logRing[logTail], L); off += L;
    chunk[off++] = '\n';
    logTail = (logTail + 1) % LOG_RING;
    cnt++;
  }
  if (off) logFile.write((const uint8_t *)chunk, off);
}

static void logFlushAll() {
  while (logTail != logHead) logFlush();
}

static void recStart() {
  if (recording) return;
  if (logFile) logFile.close();
  SPIFFS.remove(LOG_FILE);
  logFile = SPIFFS.open(LOG_FILE, FILE_WRITE);
  logHead = logTail = 0;
  recCount = 0; logLost = 0;
  recording = logFile.operator bool();
}

static void recStop() {
  if (!recording) return;
  logFlushAll();
  recording = false;
  if (logFile) logFile.close();
}

// ----------------------------- слот 0x4A2 ----------------------------------
static bool sendCruiseSlot(uint8_t mask) {
  if (!gatesOpen()) return false;
  twai_message_t m;
  m.identifier = ID_BTN; m.extd = 0; m.rtr = 0;
  m.data_length_code = 3;
  m.data[0] = mask;
  m.data[1] = (uint8_t)(((txCounter & 0x0F) << 4) | (statusNibble & 0x0F));
  m.data[2] = ccCheck(m.data[0], m.data[1]);

  esp_err_t r = twai_transmit(&m, pdMS_TO_TICKS(10));
  txCounter = (txCounter + 1) & 0x0F;
  if (r == ESP_OK) {
    txCount++;
    lastTxAt = millis();
    snprintf(lastTxStr, sizeof(lastTxStr), "%02X %02X %02X",
             m.data[0], m.data[1], m.data[2]);
    logFrame('T', ID_BTN, 3, m.data);
    return true;
  }
  return false;
}

static void onButton(const char *b) {
  uint8_t mask = 0;
  if      (!strcmp(b, "cc_on")) mask = BIT_CC_ON;
  else if (!strcmp(b, "sl_on")) mask = BIT_SL;
  else if (!strcmp(b, "set"))   mask = BIT_SET;
  else if (!strcmp(b, "up"))    mask = BIT_UP;
  else if (!strcmp(b, "down"))  mask = BIT_DOWN;
  else if (!strcmp(b, "off"))   mask = BIT_OFF;
  if (!mask) return;

  if (slotMode == SLOT_CYCLE) {
    cycleMask = (mask == BIT_OFF) ? 0 : mask;   // OFF гасит цикл
  } else {
    pendingMask = mask;
    pendingLeft = (slotMode == SLOT_BURST) ? 3 : 1;
    nextSlotAt = millis();
  }
}

// ----------------------------- приём ---------------------------------------
static void handleRx() {
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {
    rxCount++;
    uint32_t id = m.identifier;
    const uint8_t *d = m.data;

    if (id == ID_ALIVE) {
      last2DEat = millis();
      uint8_t c = d[6] >> 4;
      if (last2DEcnt != 0xFF) {
        uint8_t dd = (c - last2DEcnt) & 0x0F;
        if (dd > 1) lost2DE += dd - 1;   // сколько кадров 2DE не поймали
      }
      last2DEcnt = c;
    } else if (id == ID_STATUS) {
      statusD4 = d[4];
      statusD5 = d[5];
      statusNibble = statusD5 & 0x0F;
    } else if (id == ID_SETPOINT) {
      setpointKmh = (int16_t)d[1] - 0x28;
    } else if (id == ID_BTN) {
      if (lastTxAt && (millis() - lastTxAt < 500)) respCount++;
    }

    logFrame('R', id, m.data_length_code, d);
  }
}

// ----------------------------- веб -----------------------------------------
static const char PAGE_HTML[] PROGMEM = R"rawlit(
<!DOCTYPE html><html><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Гранта CAN CC 2.5</title>
<style>
body{background:#0d1117;color:#c9d1d9;font-family:sans-serif;margin:12px}
.card{background:#161b22;border-radius:10px;padding:12px 14px;margin-bottom:12px}
.tt{color:#e3b341;font-weight:600;margin:6px 0 10px}
button{background:#21262d;color:#c9d1d9;border:1px solid #30363d;border-radius:8px;padding:10px 14px;font-size:15px;margin:3px}
a button{color:#c9d1d9}
.lamp{display:inline-block;padding:6px 12px;border:1px solid #30363d;border-radius:8px;margin:3px;color:#8b949e}
.lamp.on{background:#238636;color:#fff;border-color:#2ea043}
select{background:#21262d;color:#c9d1d9;border:1px solid #30363d;border-radius:8px;padding:9px;font-size:14px;margin:3px}
#tape{white-space:pre;font-family:monospace;font-size:12px;background:#010409;border:1px solid #30363d;border-radius:8px;padding:8px;overflow:auto;max-height:340px}
.badge{background:#e3b341;color:#0d1117;border-radius:8px;padding:2px 8px;font-size:12px;font-weight:700;margin-left:6px}
</style></head><body>
<div style="font-size:22px">Гранта CAN <span class="badge">CC 2.5</span></div>
<div class="card">
<div class="tt">Панель круиза (MMC)</div>
<div>
<button onclick="cmd('cc_on')">CC ON</button>
<button onclick="cmd('sl_on')">SL ON</button>
<button onclick="cmd('off')">OFF</button>
<button onclick="cmd('set')">SET</button>
<button onclick="cmd('up')">+5</button>
<button onclick="cmd('down')">-5</button>
</div>
<div style="margin:8px 0">
<span class="lamp" id="l1">&#9679; Cruise on</span>
<span class="lamp" id="l2">&#9679; SL</span>
<span class="lamp" id="l3">&#9679; STOP</span>
</div>
<div>Режим (d5): <b id="mode">0</b> &nbsp; Уставка: <b id="sp">—</b> &nbsp; Ответов ЭБУ: <b id="resp">0</b></div>
<div style="margin-top:4px">TX 0x4A2: <span id="lasttx">—</span> &middot; RX: <span id="rx">0</span></div>
<div style="margin-top:8px">Слот:
<select id="slot" onchange="setSlot(this.value)">
<option value="0">Одиночный</option>
<option value="1">Пакет 3x50 мс</option>
<option value="2">Цикл 100 мс</option>
</select>
</div>
</div>
<div class="card">
<div class="tt">Запись</div>
<button id="recBtn" onclick="recToggle()">Старт</button>
<select id="fmode" onchange="setMode(this.value)">
<option value="0">Полный стек</option>
<option value="1">Только круизные кадры</option>
</select>
<button onclick="fetch('/api/log?act=clear').then(refresh)">Очистить</button>
<a href="/log.csv"><button>Скачать CSV</button></a>
<div style="margin-top:6px">записей: <span id="recs">0</span> &middot; свободно: <span id="free">0</span> КБ</div>
<div class="tt" style="margin-top:10px">Лента:</div>
<div id="tape"></div>
<button onclick="fetch('/api/log?act=tape_clear').then(refresh)">Очистить ленту</button>
</div>
<script>
let rec=false,slot=-1,fmode=-1;
function lamp(id,on){document.getElementById(id).className='lamp'+(on?' on':'');}
function refresh(){fetch('/api/state').then(r=>r.json()).then(j=>{
 rec=j.rec;document.getElementById('recBtn').textContent=rec?'Стоп':'Старт';
 document.getElementById('recs').textContent=j.recs;
 document.getElementById('free').textContent=j.free;
 document.getElementById('rx').textContent=j.rx;
 document.getElementById('resp').textContent=j.resp;
 document.getElementById('mode').textContent=j.d5;
 document.getElementById('sp').textContent=(j.sp==null||j.sp<0)?'—':j.sp;
 document.getElementById('lasttx').textContent=j.lasttx;
 if(slot!==j.slot){slot=j.slot;document.getElementById('slot').value=j.slot;}
 if(fmode!==j.fmode){fmode=j.fmode;document.getElementById('fmode').value=j.fmode;}
 lamp('l1',j.l1);lamp('l2',j.l2);lamp('l3',j.l3);
});}
function cmd(b){fetch('/api/cmd?b='+b).then(refresh);}
function setSlot(v){fetch('/api/slot?m='+v).then(refresh);}
function setMode(v){fetch('/api/log?act=mode&v='+v).then(refresh);}
function recToggle(){fetch('/api/log?act='+(rec?'stop':'start')).then(refresh);}
function tape(){fetch('/api/tape').then(r=>r.text()).then(t=>{document.getElementById('tape').textContent=t;});}
refresh();setInterval(refresh,1000);setInterval(tape,1000);
</script></body></html>
)rawlit";

static uint32_t freeKB() {
  return (SPIFFS.totalBytes() - SPIFFS.usedBytes()) / 1024;
}

static void apiState() {
  char buf[360];
  snprintf(buf, sizeof(buf),
    "{\"rec\":%d,\"recs\":%lu,\"free\":%lu,\"rx\":%lu,\"tx\":%lu,"
    "\"resp\":%lu,\"lost\":%lu,"
    "\"l1\":%d,\"l2\":%d,\"l3\":%d,"
    "\"d5\":%u,\"sp\":%d,\"lasttx\":\"%s\",\"slot\":%u,\"fmode\":%u}",
    recording ? 1 : 0,
    (unsigned long)recCount, (unsigned long)freeKB(),
    (unsigned long)rxCount, (unsigned long)txCount,
    (unsigned long)respCount, (unsigned long)lost2DE,
    (statusD4 & LAMP_CRUISE) ? 1 : 0,
    (statusD4 & LAMP_SL) ? 1 : 0,
    (statusD4 & LAMP_STOP) ? 1 : 0,
    (unsigned)(statusD5 & 0x0F), setpointKmh, lastTxStr,
    (unsigned)slotMode, (unsigned)logFilter);
  server.send(200, "application/json", buf);
}

static void apiTape() {
  String out;
  out.reserve(TAPE_N * LOG_LINE_MAX);
  for (int i = 0; i < TAPE_N; i++) {
    uint8_t idx = tapeFull ? ((tapePos + i) % TAPE_N) : i;
    if (!tapeFull && idx >= tapePos) break;
    out += tapeBuf[idx];
    out += '\n';
  }
  server.send(200, "text/plain", out);
}

static void apiCmd() {
  onButton(server.arg("b").c_str());
  server.send(200, "application/json", "{\"ok\":1}");
}

static void apiSlot() {
  int m = server.arg("m").toInt();
  if (m >= 0 && m <= 2) {
    slotMode = (uint8_t)m;
    pendingMask = 0; pendingLeft = 0; cycleMask = 0;
  }
  server.send(200, "application/json", "{\"ok\":1}");
}

static void apiLog() {
  String act = server.arg("act");
  if (act == "start") recStart();
  else if (act == "stop") recStop();
  else if (act == "clear") {
    recStop();
    SPIFFS.remove(LOG_FILE);
    recCount = 0; logLost = 0; logHead = logTail = 0;
  } else if (act == "mode") logFilter = (uint8_t)server.arg("v").toInt();
  else if (act == "tape_clear") { tapePos = 0; tapeFull = false; }
  server.send(200, "application/json", "{\"ok\":1}");
}

static void apiCsv() {
  if (SPIFFS.exists(LOG_FILE)) {
    File f = SPIFFS.open(LOG_FILE, "r");
    server.streamFile(f, "text/csv");
    f.close();
  } else {
    server.send(200, "text/csv", "");
  }
}

// ----------------------------- setup / loop --------------------------------
void setup() {
  Serial.begin(115200);
  delay(300);

  SPIFFS.begin(true);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_AP_NAME, WIFI_AP_PASS);

  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)TWAI_TX_PIN, (gpio_num_t)TWAI_RX_PIN, TWAI_MODE_NORMAL);
  g.rx_queue_len = 128;     // приём переживает флаш без потерь
  g.tx_queue_len = 8;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = {
    .acceptance_code = 0,
    .acceptance_mask = 0xFFFFFFFF,   // все биты don't care — принимать все кадры
    .single_filter = true
};

  twai_driver_install(&g, &t, &f);
  twai_start();

  server.on("/", []() { server.send_P(200, "text/html", PAGE_HTML); });
  server.on("/api/state", apiState);
  server.on("/api/tape", apiTape);
  server.on("/api/cmd", apiCmd);
  server.on("/api/slot", apiSlot);
  server.on("/api/log", apiLog);
  server.on("/log.csv", apiCsv);
  server.begin();

  Serial.printf("Granta CAN CC %s started, AP %s\n", FW_VERSION, WIFI_AP_NAME);
}

static uint32_t lastFlush = 0;

void loop() {
  server.handleClient();
  handleRx();

  uint32_t now = millis();

  if (slotMode == SLOT_CYCLE) {
    if (cycleMask && now >= nextCycleAt) {
      sendCruiseSlot(cycleMask);
      nextCycleAt = now + 100;
    }
  } else if (pendingLeft > 0 && now >= nextSlotAt) {
    sendCruiseSlot(pendingMask);
    pendingLeft--;
    if (pendingLeft <= 0) pendingMask = 0;
    else nextSlotAt = now + 50;   // шаг пакета 50 мс
  }

  if (recording && now - lastFlush >= 400) {
    lastFlush = now;
    logFlush();
  }
}
