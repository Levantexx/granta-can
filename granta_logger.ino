// ============================================================
//  Granta CAN Probe v2.4.15
//  ESP32-S3 + CAN-трансивер (TWAI), 500 kbit
//
//  Пины: PIN_TX 16, PIN_RX 17 — если разводка другая, поправь тут
//  OTA: без пароля (по воздуху заливается свободно)
//  Wi-Fi: открытая сеть GrantaCAN-Probe, адрес 192.168.4.1
//
//  Новое в 2.4.15 (индикация):
//   - onboard RGB LED (GPIO48): цвет = текущий режим,
//     быстрое мигание красным = идёт импульс кнопки
//   - на странице: панель "35D живьём" — 8 байтов, изменённые
//     с прошлого кадра подсвечены жёлтым
//   - в журнал пишутся строки [Δ]: что именно поменялось в 35D
//   - журнал: все 8 байтов 35D, импульсы 0x61/0x62/0x64/0x68
//   - шифр 4A2: b7 = T[b1&3] ^ (b0 != 0 ? 0x40 : 0), T = 84 C8 1C 50
// ============================================================

#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoOTA.h>
#include <driver/twai.h>

#define PIN_TX 16
#define PIN_RX 17

// ---------- индикация ----------
// На большинстве плат ESP32-S3 (DevKitC-1 и клоны) onboard RGB = GPIO48.
// Если у твоей платы светодиод на другом пине — поправь LED_PIN.
// Если светодиода нет вообще — поставь HAS_LED 0, всё остальное продолжит работать.
#define HAS_LED 1
#define LED_PIN 48

const char* AP_SSID = "CanGR";
const char* AP_PASS = "granta2026";

WebServer server(80);

// ---------- CAN ----------
const uint8_t TBL[4] = {0x84, 0xC8, 0x1C, 0x50};

uint8_t  modeB0       = 0x00;
uint8_t  ctr          = 0x00;
uint8_t  impulseB0    = 0x00;
bool     impulseOn    = false;
uint32_t impulseUntil = 0;

uint32_t rxCount  = 0;
uint32_t last35d  = 0;
bool     logAllIDs = false;

// ---------- журнал ----------
const int JMAX = 2500;
char journal[JMAX][56];
int  jHead = 0, jCount = 0;
uint32_t bootMs = 0;

void jlog(const char* fmt, ...) {
  char body[44];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(body, sizeof(body), fmt, ap);
  va_end(ap);
  uint32_t ms = millis() - bootMs;
  char line[56];
  snprintf(line, sizeof(line), "[%02u:%02u.%03u] %s",
           (unsigned)((ms / 60000) % 100),
           (unsigned)((ms / 1000) % 60),
           (unsigned)(ms % 1000), body);
  strncpy(journal[jHead], line, 55);
  journal[jHead][55] = 0;
  jHead = (jHead + 1) % JMAX;
  if (jCount < JMAX) jCount++;
}

// ---------- 35D: хранение и дифф ----------
uint8_t frame35d[8]     = {0, 0, 0, 0, 0, 0, 0, 0}; // предыдущий кадр
uint8_t frame35dPrev[8] = {0, 0, 0, 0, 0, 0, 0, 0}; // кадр до предыдущего
bool    have35d  = false;
bool    diff35d[8] = {false, false, false, false, false, false, false, false};
uint32_t lastDeltaLog = 0;

void log35dDelta(const uint8_t* cur) {
  // какие байты изменились относительно предыдущего кадра
  uint8_t nch = 0;
  for (int i = 0; i < 8; i++) {
    diff35d[i] = (cur[i] != frame35d[i]);
    if (diff35d[i]) nch++;
  }
  if (nch == 0) return;
  // не заливаем журнал: дифф не чаще раза в 300 мс
  if (millis() - lastDeltaLog < 300) return;
  lastDeltaLog = millis();
  char body[44] = "";
  for (int i = 0; i < 8; i++) {
    if (!diff35d[i]) continue;
    char part[16];
    snprintf(part, sizeof(part), "b%d %02X>%02X ", i, frame35d[i], cur[i]);
    if (strlen(body) + strlen(part) >= sizeof(body)) break;
    strcat(body, part);
  }
  jlog("[RX 35D d] %s", body);
}

// ---------- CAN: передача ----------
void send4A2(uint8_t b0) {
  twai_message_t m;
  m.identifier = 0x4A2;
  m.extd = 0;
  m.rtr  = 0;
  m.data_length_code = 8;
  m.data[0] = b0;
  m.data[1] = ctr;
  for (int i = 2; i < 7; i++) m.data[i] = 0x00;
  m.data[7] = TBL[ctr & 3] ^ (b0 ? 0x40 : 0x00);
  twai_transmit(&m, pdMS_TO_TICKS(0));
  ctr++;
}

void canInit() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)PIN_TX, (gpio_num_t)PIN_RX, TWAI_MODE_NORMAL);
  twai_timing_config_t  t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t  f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  twai_driver_install(&g, &t, &f);
  twai_start();
}

// ---------- автопрогон: 12 шагов ----------
struct Step { const char* label; uint8_t b0; bool hold; uint32_t ms; };
const Step STEPS[] = {
  {"T1 база 5 c",            0x00, false, 5000},
  {"T2 удержание 0x40 3 c",  0x40, true,  3000},
  {"T3 база 5 c",            0x00, false, 5000},
  {"T4 удержание 0x80 3 c",  0x80, false, 3000},
  {"T5 база 5 c",            0x00, false, 5000},
  {"T6 импульс RES+ 0x61",   0x61, true,   500},
  {"T7 пауза 2 c",           0x00, false, 2000},
  {"T8 импульс CANCEL 0x62", 0x62, true,   500},
  {"T9 пауза 2 c",           0x00, false, 2000},
  {"T10 импульс ?1 0x64",    0x64, true,   500},
  {"T11 пауза 2 c",           0x00, false, 2000},
  {"T12 импульс ?2 0x68",    0x68, true,   500},
};
const int NSTEPS = sizeof(STEPS) / sizeof(STEPS[0]);

int      stepIdx = -1;
uint32_t stepStart = 0;
uint8_t  modeBefore = 0x00;

void runnerStart() {
  if (stepIdx >= 0) return;
  modeBefore = modeB0;
  stepIdx = 0;
  stepStart = millis();
  jlog("=== ПРОГОН НАЧАТ ===");
  jlog("%s", STEPS[0].label);
  modeB0 = STEPS[0].b0;
}

void runnerTick() {
  if (stepIdx < 0) return;
  if (millis() - stepStart < STEPS[stepIdx].ms) return;
  stepIdx++;
  if (stepIdx >= NSTEPS) {
    stepIdx = -1;
    modeB0 = modeBefore;
    impulseOn = false;
    jlog("=== ПРОГОН ЗАВЕРШЁН ===");
    return;
  }
  jlog("%s", STEPS[stepIdx].label);
  if (STEPS[stepIdx].hold) {
    if (STEPS[stepIdx].ms <= 800) {
      impulseB0 = STEPS[stepIdx].b0;
      impulseOn = true;
      impulseUntil = millis() + STEPS[stepIdx].ms;
    } else {
      modeB0 = STEPS[stepIdx].b0;
    }
  } else {
    impulseOn = false;
    modeB0 = 0x00;
  }
  stepStart = millis();
}

// ---------- LED ----------
void ledTick() {
#if HAS_LED
  static uint32_t last = 0;
  if (millis() - last < 50) return;
  last = millis();
  if (impulseOn) {
    // быстрое мигание красным: импульс летит в шину
    bool on = (millis() / 100) % 2;
    neopixelWrite((gpio_num_t)LED_PIN, on ? 60 : 0, 0, 0);
  } else if (modeB0 == 0x40) {
    neopixelWrite((gpio_num_t)LED_PIN, 40, 18, 0);   // оранжевый: ограничитель
  } else if (modeB0 == 0x80) {
    neopixelWrite((gpio_num_t)LED_PIN, 0, 0, 40);    // синий: круиз
  } else {
    neopixelWrite((gpio_num_t)LED_PIN, 0, 25, 0);    // тускло-зелёный: база
  }
#endif
}

// ---------- веб-страница ----------
String page() {
  String modeName;
  if (impulseOn) modeName = String("импульс 0x") + String(impulseB0, HEX);
  else if (modeB0 == 0x80) modeName = "круиз (0x80)";
  else if (modeB0 == 0x40) modeName = "ограничитель (0x40)";
  else modeName = "база (0x00)";

  String s = "<!DOCTYPE html><html><head><meta charset='utf-8'>";
  s += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
  s += "<title>Granta CAN Probe v2.4.15</title><style>";
  s += "body{font-family:sans-serif;margin:10px}";
  s += ".st{background:#eee;padding:10px;border-radius:6px;font-size:1.1em}";
  s += ".b{display:inline-block;padding:10px 12px;margin:3px;border:1px solid #999;border-radius:6px;background:#f7f7f7;color:#000;text-decoration:none}";
  s += ".hl{background:#ff0;color:#000;font-weight:bold}";
  s += ".live{background:#111;color:#fff;padding:10px;border-radius:6px;font-family:monospace;font-size:1.3em;letter-spacing:2px;margin:8px 0}";
  s += ".lg{font-size:0.85em;color:#444}";
  s += "pre{background:#000;color:#0f0;padding:8px;overflow:auto;max-height:45vh;font-size:0.85em}";
  s += "</style></head><body>";
  s += "<h2>Granta CAN Probe v2.4.15</h2>";
  s += "<div class='st'>TX=" + String(PIN_TX) + " RX=" + String(PIN_RX) + ", 500 kbit | Режим: " + modeName;
  s += " | RX: " + String(rxCount);
  if (rxCount > 0) {
    s += " | 35D: " + String((millis() - last35d) / 1000) + " c назад";
  }
  if (stepIdx >= 0) s += " | ТЕСТ ИДЁТ";
  s += "</div>";

  // панель 35D живьём: изменённые байты подсвечены
  s += "<div class='live'>35D:";
  if (have35d) {
    for (int i = 0; i < 8; i++) {
      char hx[4];
      snprintf(hx, sizeof(hx), "%02X", frame35d[i]);
      if (diff35d[i]) s += String(" <span class='hl'>") + hx + "</span>";
      else            s += String(" ") + hx;
    }
  } else {
    s += " жду первый кадр";
  }
  s += "</div>";
  s += "<div class='lg'>Жёлтым = байт изменился с прошлого кадра. Светодиод на плате: зелёный=база, оранжевый=ограничитель, синий=круиз, красный мигает=идёт импульс.</div>";

  s += "<p><b>Ручной режим (фон 100 мс):</b><br>";
  s += "<a class='b' href='/cmd?m=80'>ВКЛ круиз (0x80)</a>";
  s += "<a class='b' href='/cmd?m=40'>Ограничитель (0x40)</a>";
  s += "<a class='b' href='/cmd?m=00'>ВЫКЛ</a></p>";

  s += "<p><b>Кнопки-импульсы (0.5 c):</b><br>";
  s += "<a class='b' href='/cmd?b=61'>RES+ (0x61)</a>";
  s += "<a class='b' href='/cmd?b=62'>CANCEL (0x62)</a>";
  s += "<a class='b' href='/cmd?b=64'>?1 (0x64)</a>";
  s += "<a class='b' href='/cmd?b=68'>?2 (0x68)</a></p>";

  s += "<p><a class='b' href='/cmd?test=1'>Прогнать все тесты</a>";
  s += "<a class='b' href='/cmd?clear=1'>Очистить</a>";
  s += "<a class='b' href='/dl'>Скачать журнал</a><br>";
  if (logAllIDs) s += "<a class='b' href='/cmd?all=0'>Кадры всех ID: выкл</a>";
  else s += "<a class='b' href='/cmd?all=1'>Кадры всех ID: вкл</a>";
  s += "</p><pre>";

  int start = (jHead - jCount + JMAX) % JMAX;
  for (int i = 0; i < jCount; i++) {
    s += journal[(start + i) % JMAX];
    s += "\n";
  }
  s += "</pre></body></html>";
  return s;
}

void setupRoutes() {
  server.on("/", []() { server.send(200, "text/html; charset=utf-8", page()); });

  server.on("/cmd", []() {
    if (server.hasArg("m")) {
      String m = server.arg("m");
      uint8_t v = (uint8_t)strtol(m.c_str(), 0, 16);
      modeB0 = v;
      impulseOn = false;
      jlog("[РУЧ] режим b0=0x%02X", v);
    }
    if (server.hasArg("b")) {
      String b = server.arg("b");
      impulseB0 = (uint8_t)strtol(b.c_str(), 0, 16);
      impulseOn = true;
      impulseUntil = millis() + 500;
      jlog("[ИМП] 4A2 b0=0x%02X", impulseB0);
    }
    if (server.hasArg("test")) runnerStart();
    if (server.hasArg("clear")) {
      jHead = 0; jCount = 0;
      jlog("=== ЖУРНАЛ ОЧИЩЕН ===");
    }
    if (server.hasArg("all")) logAllIDs = (server.arg("all") == "1");
    server.sendHeader("Location", "/");
    server.send(303);
  });

  server.on("/dl", []() {
    String out = "\xEF\xBB\xBF";
    int start = (jHead - jCount + JMAX) % JMAX;
    for (int i = 0; i < jCount; i++) {
      out += journal[(start + i) % JMAX];
      out += "\n";
    }
    server.sendHeader("Content-Disposition", "attachment; filename=granta_log.txt");
    server.send(200, "text/plain; charset=utf-8", out);
  });
}

// ---------- приём ----------
void canRx() {
  twai_message_t rx;
  while (twai_receive(&rx, 0) == ESP_OK) {
    rxCount++;
    if (rx.identifier == 0x35D && !rx.extd) {
      last35d = millis();
      uint8_t n = rx.data_length_code;
      if (n < 8) n = 8;
      memcpy(frame35dPrev, frame35d, 8);
      log35dDelta(rx.data);
      memcpy(frame35d, rx.data, 8);
      if (!have35d) {
        have35d = true;
        jlog("[RX] 35D первый кадр: %02X %02X %02X %02X %02X %02X %02X %02X",
             rx.data[0], rx.data[1], rx.data[2], rx.data[3],
             rx.data[4], rx.data[5], rx.data[6], rx.data[7]);
      }
    } else if (logAllIDs) {
      static uint32_t lastOther = 0;
      if (millis() - lastOther > 100) {
        lastOther = millis();
        char hx[28] = "";
        int n = rx.data_length_code;
        if (n > 4) n = 4;
        for (int i = 0; i < n; i++) {
          char part[8];
          snprintf(part, sizeof(part), "%s%02X", i ? " " : "", rx.data[i]);
          strcat(hx, part);
        }
        jlog("[RX] %03X: %s", (unsigned)rx.identifier, hx);
      }
    }
  }
}

void canWatchdog() {
  static uint32_t lastCheck = 0;
  if (millis() - lastCheck < 5000) return;
  lastCheck = millis();
  twai_status_info_t st;
  if (twai_get_status_info(&st) == ESP_OK && st.state == TWAI_STATE_BUS_OFF) {
    twai_stop();
    canInit();
    jlog("CAN: шина поднята заново");
  }
}

void setup() {
  bootMs = millis();
  Serial.begin(115200);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID);
  canInit();
  setupRoutes();
  server.begin();
  ArduinoOTA.setHostname("granta-probe");
  ArduinoOTA.begin();
  jlog("Granta CAN Probe v2.4.15 старт");
  jlog("TWAI ok: TX=%d RX=%d, 500 kbit", PIN_TX, PIN_RX);
  jlog("Wi-Fi: %s, http://192.168.4.1", AP_SSID);
}

void loop() {
  ArduinoOTA.handle();
  server.handleClient();
  runnerTick();
  ledTick();

  static uint32_t lastTx = 0;
  if (millis() - lastTx >= 100) {
    lastTx = millis();
    if (impulseOn) {
      send4A2(impulseB0);
      if (millis() > impulseUntil) impulseOn = false;
    } else {
      send4A2(modeB0);
    }
  }

  canRx();
  canWatchdog();
}
