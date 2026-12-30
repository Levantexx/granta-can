// ============================================================
//  Гранта CAN-пробник v2.4.10
//  - Фон 4A2 каждые 100 мс: б0 = текущий режим, б1 = счётчик,
//    б7 = T[б1&3] (^0x40 при б0!=0), T = 84 C8 1C 50
//  - Ручной режим: 0x80 / 0x40 / 0x00 держится, пока не выключишь
//  - Кнопки круиза импульсом: 0x61 RES+, 0x62 CANCEL, 0x64 ?, 0x68 ?
//  - Автопрогон 12 шагов
//  - Журнал 450 строк, скачивание UTF-8 с BOM
//  - Снимок последних кадров 11 ID
//  - OTA (пароль как раньше)
// ============================================================
#include <WiFi.h>
#include <WebServer.h>
#include <WiFiClient.h>
#include <Update.h>
#include <driver/twai.h>

#define AP_SSID  "GrantaCAN"
#define AP_PASS  "granta1234"
#define OTA_PW   "granta1234"
#define PIN_TX   16     // при другой разводке платы поправить здесь
#define PIN_RX   17      // и здесь
#define LOG_MAX  550

static const uint8_t T[4] = {0x84, 0xC8, 0x1C, 0x50};
static const uint16_t RX_IDS[11] = {0x1F9,0x182,0x2DE,0x180,0x160,0x35D,0x551,0x6E2,0x280,0x292,0x498};

WebServer server(80);

String   g_log[LOG_MAX];
int      g_logHead = 0, g_logCnt = 0;
uint8_t  g_ctr = 0;
uint8_t  g_mode = 0x00;          // текущий б0 ручного режима
unsigned long g_lastTx = 0;
bool     g_test = false;
int      g_step = 0;
unsigned long g_stepStart = 0;
bool     g_otaReject = false;
String   g_status = "ОЖИДАНИЕ";

uint8_t  g_lastRx[11][8];
bool     g_haveRx[11];
uint32_t g_rxCount[11];
uint8_t  g_35dLast = 0xFF;
unsigned long g_35dMs = 0;

// ---------- журнал ----------
void logLine(const String& s) {
  g_log[g_logHead] = s;
  g_logHead = (g_logHead + 1) % LOG_MAX;
  if (g_logCnt < LOG_MAX) g_logCnt++;
  Serial.println(s);
}
void logf(const char* fmt, ...) {
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  logLine(String(buf));
}

// ---------- отправка 4A2 ----------
void send4A2(uint8_t b0) {
  uint8_t d[8] = {0,0,0,0,0,0,0,0};
  d[0] = b0;
  d[1] = g_ctr;
  uint8_t ck = T[g_ctr & 3];
  if (b0 != 0x00) ck ^= 0x40;
  d[7] = ck;
  twai_message_t m;
  memset(&m, 0, sizeof(m));
  m.identifier = 0x4A2;
  m.extd = 0;
  m.data_length_code = 8;
  for (int i = 0; i < 8; i++) m.data[i] = d[i];
  if (twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK) {
    logf("[TX] 4A2: %02X %02X 00 00 00 00 00 %02X", b0, g_ctr, ck);
  } else {
    logLine("[TX] ОШИБКА отправки 4A2");
  }
  g_ctr++;
}

// ---------- шаги автопрогона (ровно 12) ----------
struct Step { const char* name; uint8_t b0; uint32_t ms; bool single; };
const Step STEPS[12] = {
  {"T1 база 0x00",              0x00, 3000, false},
  {"T2 ограничитель 0x40",      0x40, 5000, false},
  {"T3 база 0x00",              0x00, 3000, false},
  {"T4 круиз 0x80 удержание",   0x80, 5000, false},
  {"T5 база 0x00",              0x00, 3000, false},
  {"T6 импульс 0x62 (CANCEL)",  0x62,  300, true },
  {"T7 пауза",                  0x00, 2000, false},
  {"T8 импульс 0x61 (RES+)",    0x61,  300, true },
  {"T9 пауза",                  0x00, 2000, false},
  {"T10 импульс 0x64",          0x64,  300, true },
  {"T11 пауза",                 0x00, 2000, false},
  {"T12 импульс 0x68",          0x68,  300, true },
};

void testStart() {
  if (g_test) return;
  g_test = true;
  g_step = 0;
  g_stepStart = millis();
  g_status = "ИДЁТ: " + String(STEPS[0].name);
  logLine("=== ПРОГОН НАЧАТ ===");
}

void testTick() {
  if (!g_test) return;
  unsigned long dt = millis() - g_stepStart;
  const Step& s = STEPS[g_step];
  if (dt >= s.ms) {
    g_step++;
    if (g_step >= 12) {
      g_test = false;
      g_status = "ПРОГОН ЗАВЕРШЁН";
      logLine("=== ПРОГОН ЗАВЕРШЁН ===");
      return;
    }
    g_stepStart = millis();
    logf(">> %s", STEPS[g_step].name);
    g_status = "ИДЁТ: " + String(STEPS[g_step].name);
  }
}

// ---------- приём ----------
void rxPoll() {
  twai_message_t r;
  while (twai_receive(&r, 0) == ESP_OK) {
    int idx = -1;
    for (int i = 0; i < 11; i++) if (RX_IDS[i] == r.identifier) { idx = i; break; }
    if (idx >= 0) {
      memcpy(g_lastRx[idx], r.data, 8);
      g_haveRx[idx] = true;
      g_rxCount[idx]++;
      if (r.identifier == 0x35D && r.data_length_code >= 5) {
        if (r.data[4] != g_35dLast) {
          g_35dLast = r.data[4];
          g_35dMs = millis();
          logf("[RX] 35D b4=%02X", r.data[4]);
        }
      }
    }
  }
}

// ---------- страница ----------
String dec2(uint32_t v) { String s(v); return s; }
String hex2(uint8_t v) { String s(v, HEX); if (s.length() < 2) s = "0" + s; s.toUpperCase(); return s; }

String renderLog(int tail) {
  int from = g_logCnt - tail; if (from < 0) from = 0;
  String out;
  for (int i = from; i < g_logCnt; i++) {
    int idx = (g_logHead - g_logCnt + i + LOG_MAX * 2) % LOG_MAX;
    out += g_log[idx] + "\n";
  }
  return out;
}

String lampText() {
  if (g_35dLast == 0xFF) return String("нет данных");
  return "b4=" + hex2(g_35dLast) + " (" + dec2((millis() - g_35dMs) / 1000) + " с назад)";
}

void handleRoot() {
  String p = "<!DOCTYPE html><html><head><meta charset='utf-8'>"
             "<meta name='viewport' content='width=device-width,initial-scale=1'>"
             "<title>Гранта CAN</title><style>"
             "body{font-family:sans-serif;background:#111;color:#eee;margin:16px}"
             "a.b{display:block;background:#2a6;margin:6px 0;padding:12px;color:#fff;"
             "text-decoration:none;border-radius:8px;text-align:center;font-size:18px}"
             "a.r{background:#a33} a.g{background:#666} a.y{background:#a83}"
             "h3{margin:14px 0 4px} pre{background:#000;padding:8px;overflow-x:auto;"
             "font-size:11px;max-height:220px}"
             ".pl{background:#222;border-radius:8px;padding:10px;margin:6px 0;font-size:14px}"
             "form{background:#222;border-radius:8px;padding:10px;margin:6px 0}"
             "input{margin:4px 0;padding:8px;width:100%%;box-sizing:border-box}"
             "</style></head><body>"
             "<h2>Гранта CAN v2.4.10</h2>"
             "<div class='pl'>СТАТУС: " + g_status + "</div>"
             "<div class='pl'>РЕЖИМ: 0x" + hex2(g_mode) + " | ЛАМПА 35D: " + lampText() + "</div>"
             "<h3>Ручной режим</h3>"
             "<a class='b' href='/cmd?m=80'>ВКЛ круиз 0x80</a>"
             "<a class='b y' href='/cmd?m=40'>Ограничитель 0x40</a>"
             "<a class='b r' href='/cmd?m=00'>ВЫКЛ</a>"
             "<h3>Кнопки круиза (импульс)</h3>"
             "<a class='b' href='/btn?b=61'>RES+ (0x61)</a>"
             "<a class='b r' href='/btn?b=62'>CANCEL (0x62)</a>"
             "<a class='b g' href='/btn?b=64'>?1 (0x64)</a>"
             "<a class='b g' href='/btn?b=68'>?2 (0x68)</a>"
             "<h3>Тесты и журнал</h3>"
             "<a class='b' href='/test'>Прогнать все тесты</a>"
             "<a class='b' href='/frames'>Кадры всех ID</a>"
             "<a class='b g' href='/clear'>Очистить</a>"
             "<a class='b g' href='/download'>Скачать журнал</a>"
             "<h3>Прошивка OTA</h3>"
             "<form method='POST' action='/update' enctype='multipart/form-data'>"
             "<input type='password' name='pw' placeholder='Пароль'>"
             "<input type='file' name='file' accept='.bin'>"
             "<input type='submit' value='Прошить OTA'></form>"
             "<h3>Журнал (последние строки)</h3><pre>" + renderLog(20) + "</pre>"
             "</body></html>";
  server.send(200, "text/html; charset=utf-8", p);
}

void handleCmd() {
  if (g_test) { server.send(200, "text/html; charset=utf-8", "Идёт прогон, подожди"); return; }
  String m = server.arg("m");
  uint8_t b0 = (uint8_t)strtol(m.c_str(), 0, 16);
  g_mode = b0;
  if (b0 == 0x80) logLine("[РЕЖИМ] круиз 0x80 включён");
  else if (b0 == 0x40) logLine("[РЕЖИМ] ограничитель 0x40 включён");
  else logLine("[РЕЖИМ] выключен, база 0x00");
  send4A2(b0);
  g_lastTx = millis();
  server.sendHeader("Location", "/");
  server.send(303, "text/plain", "");
}

void handleBtn() {
  if (g_test) { server.send(200, "text/html; charset=utf-8", "Идёт прогон, подожди"); return; }
  String b = server.arg("b");
  uint8_t b0 = (uint8_t)strtol(b.c_str(), 0, 16);
  logf("[КНОПКА] импульс 0x%s", b.c_str());
  send4A2(b0);
  g_lastTx = millis();
  server.sendHeader("Location", "/");
  server.send(303, "text/plain", "");
}

void handleFrames() {
  String p = "<!DOCTYPE html><html><head><meta charset='utf-8'>"
             "<title>Кадры всех ID</title><style>body{font-family:monospace;"
             "background:#111;color:#eee;padding:12px}a{color:#8cf}</style></head><body>"
             "<h3>Последние кадры (снимок)</h3><pre>";
  for (int i = 0; i < 11; i++) {
    p += hex2((uint8_t)(RX_IDS[i] >> 8)) + hex2((uint8_t)(RX_IDS[i] & 0xFF)) + ": ";
    if (g_haveRx[i]) {
      for (int j = 0; j < 8; j++) p += hex2(g_lastRx[i][j]) + " ";
      p += "| принято: " + dec2(g_rxCount[i]);
    } else {
      p += "не принято ни одного кадра";
    }
    p += "\n";
  }
  p += "</pre><a href='/'>Назад</a></body></html>";
  server.send(200, "text/html; charset=utf-8", p);
}

void handleClear() {
  g_logHead = 0; g_logCnt = 0;
  logLine("=== ЖУРНАЛ ОЧИЩЕН ===");
  server.sendHeader("Location", "/");
  server.send(303, "text/plain", "");
}

void handleDownload() {
  String out = "\xEF\xBB\xBF";
  for (int i = 0; i < g_logCnt; i++) {
    int idx = (g_logHead - g_logCnt + i + LOG_MAX * 2) % LOG_MAX;
    out += g_log[idx] + "\n";
  }
  server.sendHeader("Content-Disposition", "attachment; filename=granta_log.txt");
  server.send(200, "text/plain; charset=utf-8", out);
}

// ---------- OTA ----------
void handleUpload() {
  HTTPUpload& up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    if (!server.hasArg("pw") || server.arg("pw") != OTA_PW) {
      logLine("[OTA] ОТКАЗ: неверный пароль");
      g_otaReject = true;
      return;
    }
    logf("[OTA] Начало приёма: %s", up.filename.c_str());
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      logLine("[OTA] Не удалось начать прошивку");
      g_otaReject = true;
    }
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (g_otaReject) return;
    if (Update.write(up.buf, up.currentSize) != up.currentSize) {
      logLine("[OTA] Ошибка записи");
      g_otaReject = true;
    }
  } else if (up.status == UPLOAD_FILE_END) {
    if (g_otaReject) return;
    logf("[OTA] Принято %u байт", (unsigned)up.totalSize);
  } else if (up.status == UPLOAD_FILE_ABORTED) {
    Update.end();
    logLine("[OTA] Прервано");
  }
}

// ---------- setup / loop ----------
void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 11; i++) { g_haveRx[i] = false; g_rxCount[i] = 0; }

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  logLine("=== ГРАНТА CAN v2.4.10 ===");
  logf("Точка доступа %s, адрес 192.168.4.1", AP_SSID);

  twai_general_config_t gcfg = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)PIN_TX, (gpio_num_t)PIN_RX, TWAI_MODE_NORMAL);
  twai_timing_config_t tcfg = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t fcfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&gcfg, &tcfg, &fcfg) == ESP_OK && twai_start() == ESP_OK) {
    logLine("[CAN] Драйвер запущен, 500 кбит/с");
  } else {
    logLine("[CAN] ОШИБКА запуска драйвера");
  }

  server.on("/", handleRoot);
  server.on("/cmd", handleCmd);
  server.on("/btn", handleBtn);
  server.on("/test", []() {
    if (g_test) { server.sendHeader("Location", "/"); server.send(303, "text/plain", ""); return; }
    testStart();
    server.sendHeader("Location", "/");
    server.send(303, "text/plain", "");
  });
  server.on("/frames", handleFrames);
  server.on("/clear", handleClear);
  server.on("/download", handleDownload);
  server.on("/update", HTTP_POST, []() {
    if (g_otaReject) {
      g_otaReject = false;
      Update.end();
      server.send(403, "text/html; charset=utf-8", "Неверный пароль");
      return;
    }
    if (Update.end(true)) {
      logLine("[OTA] УСПЕХ, перезагрузка");
      server.send(200, "text/html; charset=utf-8", "Готово, перезагружаюсь");
      delay(500);
      ESP.restart();
    } else {
      logLine("[OTA] ОШИБКА прошивки");
      server.send(500, "text/html; charset=utf-8", "Ошибка прошивки");
    }
  }, handleUpload);
  server.begin();
}

void loop() {
  server.handleClient();
  rxPoll();
  testTick();

  // фон 4A2 каждые 100 мс: в прогоне — б0 текущего шага, вне — режим
  unsigned long now = millis();
  if (now - g_lastTx >= 100) {
    uint8_t b0 = g_test ? STEPS[g_step].b0 : g_mode;
    send4A2(b0);
    g_lastTx = now;
    if (g_test) {
      const Step& s = STEPS[g_step];
      uint32_t left = (s.ms > (now - g_stepStart)) ? (s.ms - (now - g_stepStart)) : 0;
      g_status = "ИДЁТ: " + String(s.name) + " | осталось " + String(left / 1000) + "," + String((left % 1000) / 100) + " с";
    }
  }
}
