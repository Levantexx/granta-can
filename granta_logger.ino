// ============================================================
// Granta CAN Probe v2.4.4
// ESP32-S3 + SN65HVD230, TX=16, RX=17, 500 kbit
// Логика по референсу mmc_log 7/8/9:
//   б0 — команда (0x00 фон / 0x40 круиз / 0x80 ограничитель / 0xC0 оба)
//   б1 — счётчик: первый кадр 0x10, далее 0x21..0x2F, 0x20, 0x21..
//   б2 — чек-сумма T[б1&3], XOR 0x40 при б0!=0, первый кадр 0x45
//   б3..б7 — нули
// Обратная связь: 0x35D, байт 4 (флаги ламп по DBC)
// ============================================================

#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include "driver/twai.h"

#define FW_VERSION "v2.4.4"

static const int PIN_CAN_TX = 16;   // передача
static const int PIN_CAN_RX = 17;   // приём

static const uint32_t CAN_ID_CMD  = 0x4A2;  // команда подрулевого
static const uint32_t CAN_ID_STAT = 0x35D;  // статус ЭБУ

// ---------- журнал ----------
static const int JOURNAL_LINES = 200;
static char journalBuf[JOURNAL_LINES][128];
static int  journalHead  = 0;
static int  journalCount = 0;

void journalAdd(const char* line) {
  strncpy(journalBuf[journalHead], line, sizeof(journalBuf[0]) - 1);
  journalBuf[journalHead][sizeof(journalBuf[0]) - 1] = 0;
  journalHead = (journalHead + 1) % JOURNAL_LINES;
  if (journalCount < JOURNAL_LINES) journalCount++;
}

#include <stdarg.h>
void journalPrintf(const char* fmt, ...) {
  char buf[128];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  journalAdd(buf);
}

// ---------- счётчики шины ----------
static uint32_t rxCount     = 0;
static uint32_t uniqueCount = 0;
static bool seenIds[0x800];

// ---------- формирование кадра 4A2 ----------
static const uint8_t CHK_TABLE[4] = {0x84, 0xC8, 0x1C, 0x50};

static uint8_t cmdByte0      = 0x00;
static uint8_t seqCnt        = 1;     // младший полубайт счётчика
static bool    firstFrameSent = false;

static void buildCmdFrame(uint8_t b0, uint8_t out[8]) {
  out[0] = b0;
  if (!firstFrameSent) {
    out[1] = 0x10;
    out[2] = 0x45;
    firstFrameSent = true;
  } else {
    out[1] = 0x20 | (seqCnt & 0x0F);
    seqCnt = (seqCnt + 1) & 0x0F;
    uint8_t b2 = CHK_TABLE[out[1] & 0x03];
    if (b0 != 0x00) b2 ^= 0x40;
    out[2] = b2;
  }
  out[3] = 0x00;
  out[4] = 0x00;
  out[5] = 0x00;
  out[6] = 0x00;
  out[7] = 0x00;
}

// ---------- шаги прогона ----------
struct Step {
  const char* name;
  const char* expect;
  uint8_t     b0;
  uint32_t    holdMs;   // время с активным б0
  uint32_t    zeroMs;   // >0 — импульс: после holdMs вернуть 0x00 на zeroMs
};

static const Step STEPS[] = {
  {"T0 фон 10с",        "б4 остаётся базовым",  0x00, 10000, 0},
  {"T1 импульс 0x80",   "б4 -> 0x81",           0x80, 300,  2000},
  {"T2 пауза",          "возврат в базу",       0x00, 2000, 0},
  {"T3 импульс 0x40",   "б4 -> 0x42",           0x40, 300,  2000},
  {"T4 пауза",          "возврат в базу",       0x00, 2000, 0},
  {"T5 удержание 0x80", "б4 0x81 держится",     0x80, 5000, 0},
  {"T6 удержание 0x40", "б4 0x42 держится",     0x40, 5000, 0},
  {"T7 0x80",           "б4 -> 0x81",           0x80, 2000, 0},
  {"T8 0x40 сразу",     "б4 0x81 -> 0x42",      0x40, 2000, 0},
  {"T9 пауза",          "возврат в базу",       0x00, 2000, 0},
  {"T10 импульс 0xC0",  "оба бита сразу",       0xC0, 300,  2000},
  {"T11 финальный фон", "возврат в базу",       0x00, 5000, 0},
};
static const int N_STEPS = sizeof(STEPS) / sizeof(STEPS[0]);

static bool     runnerActive = false;
static int      stepIdx   = -1;
static uint32_t stepStart = 0;
static bool     stepZero  = false;

static void startStep(int i) {
  stepIdx   = i;
  stepStart = millis();
  stepZero  = false;
  const Step& s = STEPS[i];
  journalPrintf("--- %s: б0=0x%02X (%s) ---", s.name, s.b0, s.expect);
  cmdByte0 = s.b0;
}

static void startTests() {
  firstFrameSent = false;
  seqCnt = 1;
  runnerActive = true;
  stepIdx = -1;
  journalPrintf("--- Прогон: %d шагов ---", N_STEPS);
  startStep(0);
}

static void runnerTick() {
  if (!runnerActive || stepIdx < 0) return;
  uint32_t now = millis();
  const Step& s = STEPS[stepIdx];
  uint32_t phase = now - stepStart;
  if (!stepZero && s.zeroMs > 0 && phase >= s.holdMs) {
    cmdByte0 = 0x00;
    stepZero = true;
  }
  uint32_t total = stepZero ? (s.holdMs + s.zeroMs) : s.holdMs;
  if (phase >= total) {
    int next = stepIdx + 1;
    if (next >= N_STEPS) {
      runnerActive = false;
      cmdByte0 = 0x00;
      journalPrintf("--- Прогон завершён ---");
      return;
    }
    startStep(next);
  }
}

// ---------- CAN ----------
static bool sendFrame(uint32_t id, const uint8_t d[8]) {
  twai_message_t m;
  memset(&m, 0, sizeof(m));
  m.identifier = id;
  m.extd = 0;
  m.data_length_code = 8;
  memcpy(m.data, d, 8);
  return twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK;
}

static void txTick() {
  static uint32_t lastTx = 0;
  static uint8_t  lastLoggedB0 = 0xFF;
  uint32_t now = millis();
  if (now - lastTx < 100) return;
  lastTx = now;
  uint8_t f[8];
  buildCmdFrame(cmdByte0, f);
  sendFrame(CAN_ID_CMD, f);
  if (cmdByte0 != lastLoggedB0) {
    lastLoggedB0 = cmdByte0;
    journalPrintf("[TX] 4A2: %02X %02X %02X %02X %02X %02X %02X %02X",
                  f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7]);
  }
}

static void rxTick() {
  twai_message_t msg;
  while (twai_receive(&msg, 0) == ESP_OK) {
    rxCount++;
    if (!msg.extd && msg.identifier < 0x800 && !seenIds[msg.identifier]) {
      seenIds[msg.identifier] = true;
      uniqueCount++;
    }
    if (msg.identifier == CAN_ID_STAT && !msg.extd && msg.data_length_code >= 5) {
      uint8_t b4 = msg.data[4];
      static bool saw35D = false;
      static uint8_t last35Db4 = 0xFF;
      if (!saw35D) {
        saw35D = true;
        last35Db4 = b4;
        journalPrintf("[35D] первый приём, б4=0x%02X", b4);
      } else if (b4 != last35Db4) {
        journalPrintf("[35D] б4: 0x%02X -> 0x%02X зел=%d миг_ор=%d ор_КК=%d ор_ОС=%d",
                      last35Db4, b4,
                      (b4 & 0x80) ? 1 : 0,
                      (b4 & 0x40) ? 1 : 0,
                      (b4 & 0x02) ? 1 : 0,
                      (b4 & 0x01) ? 1 : 0);
        last35Db4 = b4;
      }
    }
  }
}

// ---------- веб ----------
WebServer server(80);

static void doClear() {
  journalHead  = 0;
  journalCount = 0;
  rxCount = 0;
  uniqueCount = 0;
  memset(seenIds, 0, sizeof(seenIds));
  journalPrintf("Журнал очищен, счётчики сброшены");
}

static String buildPage() {
  String html = "<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>";
  html += "<title>Granta CAN Probe " FW_VERSION "</title></head><body>";
  html += "<h2>Granta CAN Probe " FW_VERSION "</h2>";
  html += "<p>CAN TX=16 RX=17, 500 kbit. RX всего: " + String((unsigned long)rxCount) +
          ", уникальных ID: " + String((unsigned long)uniqueCount) +
          ", аптайм: " + String((unsigned long)(millis() / 1000)) + " с</p>";
  html += "<p><a href='/run'><button>Прогнать все тесты</button></a> ";
  html += "<a href='/clear'><button>Очистить</button></a> ";
  html += "<a href='/log'><button>Скачать журнал</button></a></p>";
  html += "<form method='POST' action='/ota' enctype='multipart/form-data'>";
  html += "<input type='file' name='fw' accept='.bin'> ";
  html += "<input type='submit' value='Прошить OTA'></form>";
  html += "</body></html>";
  return html;
}

static void handleLog() {
  String out = "Granta CAN Probe " FW_VERSION "\n";
  for (int i = 0; i < journalCount; i++) {
    int idx = (journalHead - journalCount + i + JOURNAL_LINES) % JOURNAL_LINES;
    out += journalBuf[idx];
    out += "\n";
  }
  server.send(200, "text/plain", out);
}

static void handleOtaPost() {
  if (Update.hasError()) {
    server.send(500, "text/plain", "OTA FAIL");
  } else {
    server.send(200, "text/plain", "OK, перезагрузка");
    delay(500);
    ESP.restart();
  }
}

static void handleOtaUpload() {
  HTTPUpload& up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    journalPrintf("[OTA] старт: %s", up.filename.c_str());
    if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) {
      journalPrintf("[OTA] begin failed");
      Update.printError(Serial);
    }
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (Update.write(up.buf, up.currentSize) != up.currentSize) {
      journalPrintf("[OTA] write failed");
      Update.printError(Serial);
    }
  } else if (up.status == UPLOAD_FILE_END) {
    bool ok = Update.end(true);
    journalPrintf("[OTA] конец: %u байт, %s",
                  (unsigned int)up.totalSize, ok ? "успех" : "ошибка");
    if (!ok) Update.printError(Serial);
  } else if (up.status == UPLOAD_FILE_ABORTED) {
    Update.abort();
    journalPrintf("[OTA] прервано");
  }
}

// ---------- setup / loop ----------
void setup() {
  Serial.begin(115200);
  delay(200);
  WiFi.softAP("CanGR", "granta1234");

  server.on("/", HTTP_GET, []() { server.send(200, "text/html", buildPage()); });
  server.on("/run", HTTP_GET, []() {
    startTests();
    server.sendHeader("Location", "/");
    server.send(303);
  });
  server.on("/clear", HTTP_GET, []() {
    doClear();
    server.sendHeader("Location", "/");
    server.send(303);
  });
  server.on("/log", HTTP_GET, handleLog);
  server.on("/ota", HTTP_POST, handleOtaPost, handleOtaUpload);
  server.begin();

  twai_general_config_t gcfg = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX, TWAI_MODE_NORMAL);
  twai_timing_config_t  tcfg = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t  fcfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&gcfg, &tcfg, &fcfg) == ESP_OK) {
    twai_start();
    journalPrintf("CAN готов: TX=%d RX=%d, 500 kbit", PIN_CAN_TX, PIN_CAN_RX);
  } else {
    journalPrintf("ОШИБКА установки драйвера CAN");
  }

  journalPrintf("Granta CAN Probe " FW_VERSION " стартовала");
}

void loop() {
  server.handleClient();
  runnerTick();
  txTick();
  rxTick();
  delay(1);
}
