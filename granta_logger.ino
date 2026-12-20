
// ============================================================
//  Granta CC 2.10 — cruise emulator / logger on ESP32-S3
//  WiFi: AP "cangr" / "granta2026", panel: http://192.168.4.1
//  CAN: TWAI (IDF5), CRUISE_ID 0x4A2, ECU status 0x35D
// ============================================================
#include <WiFi.h>
#include <WebServer.h>
#include <FS.h>
#include <SPIFFS.h>
#include "driver/twai.h"

// ---------- user pins: EDIT THESE ----------
#define CAN_TX_PIN 4
#define CAN_RX_PIN 5

// ---------- constants ----------
#define CRUISE_ID       0x4A2
#define ECU_STATUS_ID   0x35D
#define SLOT_PERIOD_MS  100
#define LOG_MAX         (400UL*1024UL)
#define AP_SSID         "cangr"
#define AP_PASS         "granta2026"
#define MASK_A          0x01
#define MASK_B          0x04

// ---------- config ----------
bool   cfgSlotOn   = true;
bool   cfgPktOn    = true;
uint32_t cfgPeriod = SLOT_PERIOD_MS;

// ---------- state ----------
uint8_t  g_lastD4 = 0, g_lastD5 = 0;
bool     g_d4Valid = false;
uint32_t g_cntPkt = 0, g_cntEcho = 0, g_cntRx = 0, g_cntSlot = 0;
uint32_t g_slotLastMs = 0;
String   g_logBuf;
bool     g_wifiUp = false;

// ---------- packets: 16 bytes = two DLC8 frames, CRC from DLL dump ----------
// A down : 0A 06 FF ... FC 82
// A up   : 0A 00 00 ... FD 87
// B down : 0D 06 FF ... FC 7F
// B up   : 0D 00 00 ... FD 84
const uint8_t PKT_A_DOWN[16] = {0x0A,0x06,0xFF,0,0,0,0,0, 0,0,0,0,0,0,0xFC,0x82};
const uint8_t PKT_A_UP[16]   = {0x0A,0x00,0x00,0,0,0,0,0, 0,0,0,0,0,0,0xFD,0x87};
const uint8_t PKT_B_DOWN[16] = {0x0D,0x06,0xFF,0,0,0,0,0, 0,0,0,0,0,0,0xFC,0x7F};
const uint8_t PKT_B_UP[16]   = {0x0D,0x00,0x00,0,0,0,0,0, 0,0,0,0,0,0,0xFD,0x84};

// ---------- prototypes ----------
void logLine(const String& s);
bool canSend(uint32_t id, const uint8_t* d, uint8_t len);
void pktSendEvent(uint8_t key, uint8_t state);
void cruiseSendNow(void);
void pumpCan(void);
void slotTask(void);
void cfgLoad(void);
void cfgSave(void);
void handleRoot(void);
void handleAct(void);
void handleCfg(void);
void handleDump(void);
void handleClear(void);

WebServer server(80);

// ---------- log ----------
void logLine(const String& s) {
  if (SPIFFS.totalBytes() > LOG_MAX) SPIFFS.remove("/log.txt");
  File f = SPIFFS.open("/log.txt", FILE_APPEND);
  if (!f) return;
  f.println(s);
  f.close();
}

// ---------- CAN ----------
bool canSend(uint32_t id, const uint8_t* d, uint8_t len) {
  twai_message_t m;
  m.identifier = id;
  m.extd = 0;
  m.rtr = 0;
  m.data_length_code = len;
  for (uint8_t i = 0; i < len; i++) m.data[i] = d[i];
  esp_err_t r = twai_transmit(&m, pdMS_TO_TICKS(20));
  if (r == ESP_OK) {
    g_cntEcho++;          // frame accepted by controller — echo counter
    return true;
  }
  return false;
}

void pktSendEvent(uint8_t key, uint8_t state) {
  if (!cfgPktOn) return;
  const uint8_t* p = NULL;
  if (key == 0x0A) p = state ? PKT_A_DOWN : PKT_A_UP;
  else             p = state ? PKT_B_DOWN : PKT_B_UP;
  // two frames with 500 us pause, exactly as DLL does
  canSend(CRUISE_ID, p, 8);
  delayMicroseconds(500);
  canSend(CRUISE_ID, p + 8, 8);
  g_cntPkt++;
  String s = String("PKT ") + (char)(key == 0x0A ? 'A' : 'B') +
             (state ? " DOWN " : " UP   ") +
             String(p[0], HEX) + " " + String(p[1], HEX) + " " + String(p[2], HEX);
  logLine(s);
}

void cruiseSendNow(void) {
  uint8_t mask = 0x00;
  if (cfgSlotOn) {
    mask = MASK_A | MASK_B;  // level semantics: bits reflect actual key states
  }
  uint8_t d[8] = {0x00, mask, 0, 0, 0, 0, 0, 0};
  canSend(CRUISE_ID, d, 8);
  g_cntSlot++;
}

void pumpCan(void) {
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {
    g_cntRx++;
    if (m.identifier == ECU_STATUS_ID && m.data_length_code >= 5) {
      g_lastD4 = m.data[4];
      g_lastD5 = m.data[5];
      g_d4Valid = true;
    }
    // log: throttle — only 35D and 4A2
    if (m.identifier == ECU_STATUS_ID || m.identifier == CRUISE_ID) {
      String s = String("RX ") + String(m.identifier, HEX) + " d4=" +
                 String(g_lastD4, HEX) + " d5=" + String(g_lastD5, HEX);
      logLine(s);
    }
  }
}

void slotTask(void) {
  if (!cfgSlotOn) return;
  uint32_t now = millis();
  if (now - g_slotLastMs >= cfgPeriod) {
    g_slotLastMs = now;
    cruiseSendNow();
  }
}

// ---------- config ----------
void cfgLoad(void) {
  File f = SPIFFS.open("/cfg.txt", FILE_READ);
  if (!f) return;
  String s = f.readString();
  f.close();
  unsigned a, b, c;
  if (sscanf(s.c_str(), "%u %u %u", &a, &b, &c) == 3) {
    cfgSlotOn = a != 0;
    cfgPktOn  = b != 0;
    cfgPeriod = c;
    if (cfgPeriod < 20) cfgPeriod = SLOT_PERIOD_MS;
  }
}

void cfgSave(void) {
  File f = SPIFFS.open("/cfg.txt", FILE_WRITE);
  if (!f) return;
  String s = String(cfgSlotOn ? 1 : 0) + " " + String(cfgPktOn ? 1 : 0) + " " + String(cfgPeriod);
  f.print(s);
  f.close();
}

// ---------- web ----------
const char PAGE_HTML[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Granta CC 2.10</title>
<style>body{font-family:sans-serif;background:#111;color:#eee;margin:12px}
button{width:44%%;padding:16px;margin:4px;font-size:18px;border:0;border-radius:8px}
.pa{background:#b00}.ra{background:#333}.pb{background:#080}.rb{background:#333}
.bx{background:#222;border-radius:8px;padding:8px;margin:8px 0}
b{color:#ff0}</style></head><body>
<h3>Granta CC 2.10</h3>
<div class="bx">ECU 0x35D: d4=<b>__D4__</b> d5=<b>__D5__</b> (0x80 CC / 0x40 SL)</div>
<button class="pa" onclick="location='/act?k=A&s=1'">A нажать</button>
<button class="ra" onclick="location='/act?k=A&s=0'">A отпустить</button>
<button class="pb" onclick="location='/act?k=B&s=1'">B нажать</button>
<button class="rb" onclick="location='/act?k=B&s=0'">B отпустить</button>
<div class="bx">Пакеты: <b>__PKT__</b> Эхо: <b>__ECH__</b> RX: <b>__RX__</b> Слоты: <b>__SLT__</b></div>
<div class="bx">Слот: __SLOT__ Пакет: __PKTO__ Период: __PER__ мс</div>
<a href="/cfg?slot=__SLOTB__&pkt=__PKTB__">Переключить слот/пакет</a> |
<a href="/dump">Дамп лога</a> | <a href="/clear">Очистить лог</a>
<script>setTimeout(function(){location.reload()},1000);</script>
</body></html>)HTML";

void handleRoot(void) {
  String p = PAGE_HTML;
  char h[4];
  sprintf(h, "%02X", g_lastD4); p.replace("__D4__", String(h));
  sprintf(h, "%02X", g_lastD5); p.replace("__D5__", String(h));
  p.replace("__PKT__", String(g_cntPkt));
  p.replace("__ECH__", String(g_cntEcho));
  p.replace("__RX__",  String(g_cntRx));
  p.replace("__SLT__", String(g_cntSlot));
  p.replace("__SLOT__", cfgSlotOn ? "вкл" : "выкл");
  p.replace("__PKTO__", cfgPktOn ? "вкл" : "выкл");
  p.replace("__PER__",  String(cfgPeriod));
  p.replace("__SLOTB__", cfgSlotOn ? "0" : "1");
  p.replace("__PKTB__",  cfgPktOn ? "0" : "1");
  server.send(200, "text/html", p);
}

void handleAct(void) {
  String k = server.arg("k");
  String s = server.arg("s");
  if (k == "A")      pktSendEvent(0x0A, s == "1");
  else if (k == "B") pktSendEvent(0x0D, s == "1");
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleCfg(void) {
  if (server.hasArg("slot")) cfgSlotOn = server.arg("slot") == "1";
  if (server.hasArg("pkt"))  cfgPktOn  = server.arg("pkt") == "1";
  if (server.hasArg("period")) {
    int v = server.arg("period").toInt();
    if (v >= 20) cfgPeriod = v;
  }
  cfgSave();
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleDump(void) {
  File f = SPIFFS.open("/log.txt", FILE_READ);
  server.sendHeader("Content-Disposition", "attachment; filename=granta_log.txt");
  server.streamFile(f, "text/plain");
  f.close();
}

void handleClear(void) {
  SPIFFS.remove("/log.txt");
  server.sendHeader("Location", "/");
  server.send(303);
}

// ---------- setup / loop ----------
void setup() {
  Serial.begin(115200);
  delay(200);
  if (!SPIFFS.begin(true)) Serial.println("SPIFFS fail");
  cfgLoad();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  g_wifiUp = true;
  Serial.print("AP up, IP: ");
  Serial.println(WiFi.softAPIP());
  logLine("BOOT AP cangr");

  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
    (gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NO_ACK);
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t fl = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &fl) == ESP_OK) {
    twai_start();
    Serial.println("TWAI started");
    logLine("TWAI OK");
  } else {
    Serial.println("TWAI install fail");
    logLine("TWAI FAIL");
  }

  server.on("/", handleRoot);
  server.on("/act", handleAct);
  server.on("/cfg", handleCfg);
  server.on("/dump", handleDump);
  server.on("/clear", handleClear);
  server.begin();
}

void loop() {
  pumpCan();
  slotTask();
  server.handleClient();
}
