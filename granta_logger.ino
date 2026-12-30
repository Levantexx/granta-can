
// ============================================================
// Granta CAN Probe v2.4.3
// Эмулятор подрулевого модуля (кадр 0x4A2) + приём 0x35D
//
// Формат 4A2 по референсу из mmc_log 7/8/9 (194/194 кадров):
//   b0 = команда: 0x00 фон, 0x40 круиз, 0x80 ограничитель
//   b1 = счётчик: первый кадр 0x10, далее 0x2N, N=1..F,0..F
//   b2 = чек-сумма: T[b1&3], при b0!=0 доп. XOR 0x40; первый кадр 0x45
//   b3..b7 = 0x00
//
// Журнал: заголовки шагов, [TX] при смене b0, [35D] при смене б4.
// Реакция ЭБУ смотрим по б4 кадра 35D (маски из DBC):
//   бит 32 (0x80) зел. лампа, бит 33 (0x40) миг. оранж,
//   бит 38 (0x02) оранж круиза, бит 39 (0x01) оранж ограничителя.
// ============================================================

#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <driver/twai.h>

// ===== Конфигурация =====
static const char* AP_SSID = "CanGR";
static const char* AP_PASS = "granta1234";
static const int PIN_CAN_TX = 16;   // пин CAN TX
static const int PIN_CAN_RX = 17;   // пин CAN RX
static const uint32_t ID_TX = 0x4A2;
static const uint32_t ID_RX = 0x35D;
static const uint32_t TX_PERIOD_MS = 100;  // период фоновых кадров 4A2
static const char* FW_VERSION = "v2.4.3";

// ===== Журнал =====
static const int JOURNAL_MAX = 150;
static String journalBuf[JOURNAL_MAX];
static int journalHead = 0;
static int journalUsed = 0;

static void journalAdd(const char* line) {
  journalBuf[journalHead] = String(millis()) + " " + line;
  Serial.println(journalBuf[journalHead]);
  journalHead = (journalHead + 1) % JOURNAL_MAX;
  if (journalUsed < JOURNAL_MAX) journalUsed++;
}

// ===== Счётчики RX =====
static uint32_t rxTotal = 0;
static uint16_t seenIds[64];
static int seenCount = 0;

static void markSeen(uint32_t id) {
  uint16_t shortId = (uint16_t)id;
  for (int i = 0; i < seenCount; i++) {
    if (seenIds[i] == shortId) return;
  }
  if (seenCount < 64) {
    seenIds[seenCount] = shortId;
    seenCount++;
  }
}

// ===== Передатчик 4A2 =====
static const uint8_t CHECK_TABLE[4] = {0x84, 0xC8, 0x1C, 0x50};
static uint8_t curB0 = 0x00;
static bool firstTx = true;
static uint8_t cntPos = 0;         // позиция младшего полубайта счётчика
static uint8_t lastLoggedB0 = 0xFF;
static uint32_t lastTxMs = 0;

static void send4A2() {
  twai_message_t tx = {};
  tx.identifier = ID_TX;
  tx.extd = 0;
  tx.data_length_code = 8;
  for (int i = 0; i < 8; i++) tx.data[i] = 0;
  tx.data[0] = curB0;
  if (firstTx) {
    tx.data[1] = 0x10;
    tx.data[2] = 0x45;
    firstTx = false;
    cntPos = 1;
  } else {
    tx.data[1] = 0x20 | cntPos;
    tx.data[2] = CHECK_TABLE[cntPos & 3] ^ (curB0 ? 0x40 : 0x00);
    cntPos = (cntPos + 1) & 0x0F;   // 1,2..F,0,1..F
  }
  if (twai_transmit(&tx, pdMS_TO_TICKS(10)) == ESP_OK) {
    if (curB0 != lastLoggedB0) {
      char buf[64];
      snprintf(buf, sizeof(buf), "[TX] b0=0x%02X b1=0x%02X b2=0x%02X",
               tx.data[0], tx.data[1], tx.data[2]);
      journalAdd(buf);
      lastLoggedB0 = curB0;
    }
  } else {
    journalAdd("[TX] очередь переполнена");
  }
}

// ===== Приёмник: реакции по б4 кадра 35D =====
static uint8_t last35Db4 = 0xFF;

static void log35D(uint8_t b4, bool first) {
  char buf[120];
  if (first) {
    snprintf(buf, sizeof(buf),
      "[35D] начальное б4=0x%02X зел=%d миг_ор=%d ор_КК=%d ор_ОС=%d",
      b4,
      (b4 & 0x80) ? 1 : 0, (b4 & 0x40) ? 1 : 0,
      (b4 & 0x02) ? 1 : 0, (b4 & 0x01) ? 1 : 0);
  } else {
    snprintf(buf, sizeof(buf),
      "[35D] б4: 0x%02X -> 0x%02X зел=%d миг_ор=%d ор_КК=%d ор_ОС=%d",
      last35Db4, b4,
      (b4 & 0x80) ? 1 : 0, (b4 & 0x40) ? 1 : 0,
      (b4 & 0x02) ? 1 : 0, (b4 & 0x01) ? 1 : 0);
  }
  journalAdd(buf);
}

static void rxTick() {
  twai_message_t msg;
  while (twai_receive(&msg, 0) == ESP_OK) {
    rxTotal++;
    markSeen(msg.identifier);
    if (msg.identifier == ID_RX && msg.data_length_code >= 5) {
      uint8_t b4 = msg.data[4];
      if (b4 != last35Db4) {
        log35D(b4, last35Db4 == 0xFF);
        last35Db4 = b4;
      }
    }
  }
}

// ===== Таблица тестов: заходим с б4 кадра 35D =====
// Каждый шаг меняет только b0; 4A2 идёт фоном с живым счётчиком
// и чек-суммой всё время прогона.
struct Step {
  const char* name;
  uint16_t durMs;
  uint8_t b0;
  const char* expect;
};

static const Step STEPS[] = {
  {"T0  фон 0x00",       10000, 0x00, "б4 остаётся базовым"},
  {"T1  импульс 0x80",     200, 0x80, "б4 -> 0x81"},
  {"T2  пауза 0x00",      2000, 0x00, "б4 возвращается"},
  {"T3  импульс 0x40",     200, 0x40, "б4 -> 0x42"},
  {"T4  пауза 0x00",      2000, 0x00, "б4 возвращается"},
  {"T5  удержание 0x80",  5000, 0x80, "0x81 держится"},
  {"T6  удержание 0x40",  5000, 0x40, "0x42 держится"},
  {"T7  удержание 0x80",  3000, 0x80, "0x81"},
  {"T8  без паузы 0x40",  3000, 0x40, "0x42 без сброса между"},
  {"T9  пауза 0x00",      3000, 0x00, "снятие состояния"},
  {"T10 импульс 0xC0",     200, 0xC0, "оба бита сразу"},
  {"T11 пауза 0x00",      3000, 0x00, "выход из всех режимов"},
};
static const int STEP_COUNT = sizeof(STEPS) / sizeof(STEPS[0]);

static bool runActive = false;
static int stepIdx = -1;
static uint32_t stepStart = 0;

static void stepBegin(int i) {
  curB0 = STEPS[i].b0;
  char buf[100];
  snprintf(buf, sizeof(buf), "--- %s (%u мс) ждём: %s ---",
           STEPS[i].name, (unsigned)STEPS[i].durMs, STEPS[i].expect);
  journalAdd(buf);
  send4A2();               // немедленный кадр с новым b0
  lastTxMs = millis();
  stepStart = millis();
}

static void runTick() {
  if (!runActive) return;
  uint32_t now = millis();
  if (stepIdx >= 0 && (now - stepStart) < STEPS[stepIdx].durMs) return;
  stepIdx++;
  if (stepIdx >= STEP_COUNT) {
    runActive = false;
    curB0 = 0x00;
    journalAdd("=== Прогон завершён ===");
    return;
  }
  stepBegin(stepIdx);
}

// ===== Веб-интерфейс =====
static WebServer server(80);

static String buildPage() {
  String html = "<!DOCTYPE html><html><head><meta charset='utf-8'>";
  html += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
  html += "<title>Granta CAN Probe " FW_VERSION "</title></head><body>";
  html += "<h2>Granta CAN Probe " FW_VERSION "</h2>";
  html += "<p>RX всего: " + String(rxTotal);
  html += " | ID уникальных: " + String(seenCount);
  html += " | текущий b0: 0x" + String(curB0, HEX) + "</p>";
  if (runActive) {
    html += "<p><b>Идёт прогон, шаг: " + String(STEPS[stepIdx].name) + "</b></p>";
  }
  html += "<p><a href='/run'><button>Прогнать все тесты</button></a> ";
  html += "<a href='/clear'><button>Очистить журнал</button></a> ";
  html += "<a href='/log'><button>Журнал</button></a></p>";
  html += "<form method='POST' action='/ota' enctype='multipart/form-data'>";
  html += "<input type='file' name='fw'>";
  html += "<input type='submit' value='Прошить по воздуху'></form>";
  html += "</body></html>";
  return html;
}

static void handleRoot() { server.send(200, "text/html", buildPage()); }

static void handleRun() {
  if (!runActive) {
    journalAdd("=== Прогон начат ===");
    stepIdx = 0;
    runActive = true;
    stepBegin(0);
  }
  handleRoot();
}

static void handleClear() {
  journalHead = 0;
  journalUsed = 0;
  journalAdd("журнал очищен");
  handleRoot();
}

static void handleLog() {
  String out = "Granta CAN Probe " FW_VERSION "\n";
  for (int i = 0; i < journalUsed; i++) {
    int idx = (journalHead - journalUsed + i + JOURNAL_MAX) % JOURNAL_MAX;
    out += journalBuf[idx] + "\n";
  }
  server.send(200, "text/plain", out);
}

static void handleOtaUpload() {
  HTTPUpload& up = server.upload();
  if (up.status == HTTPUpload::FILE_START) {
    Update.begin(UPDATE_SIZE_UNKNOWN);
  } else if (up.status == HTTPUpload::FILE_WRITE) {
    Update.write(up.buf, up.currentSize);
  } else if (up.status == HTTPUpload::FILE_END) {
    if (Update.end(true)) {
      journalAdd("OTA: прошивка записана, перезагрузка");
    } else {
      char buf[64];
      snprintf(buf, sizeof(buf), "OTA: ошибка %u", Update.getError());
      journalAdd(buf);
    }
    ESP.restart();
  }
}

static void handleOtaDone() {
  server.send(200, "text/plain", "OTA ok, перезагрузка");
}

// ===== Настройка =====
void setup() {
  Serial.begin(115200);

  WiFi.softAP(AP_SSID, AP_PASS);

  twai_general_config_t gCfg = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX, TWAI_MODE_NORMAL);
  gCfg.rx_queue_len = 32;
  twai_timing_config_t tCfg = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t fCfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&gCfg, &tCfg, &fCfg) == ESP_OK &&
      twai_start() == ESP_OK) {
    journalAdd("CAN запущен: TX=16 RX=17 500kbps");
  } else {
    journalAdd("ОШИБКА: CAN не запустился");
  }

  server.on("/", HTTP_GET, handleRoot);
  server.on("/run", HTTP_GET, handleRun);
  server.on("/clear", HTTP_GET, handleClear);
  server.on("/log", HTTP_GET, handleLog);
  server.on("/ota", HTTP_POST, handleOtaDone, handleOtaUpload);
  server.begin();

  journalAdd("Granta CAN Probe " FW_VERSION " стартовала");
}

void loop() {
  server.handleClient();
  rxTick();
  runTick();

  uint32_t now = millis();
  if (now - lastTxMs >= TX_PERIOD_MS) {
    send4A2();
    lastTxMs = now;
  }
}
