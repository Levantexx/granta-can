// ============================================================
// Granta CAN Probe v2.4.6
// - 4A2 fon 100 ms: b0 = komanda, b1 = zhivoy schetchik,
//   b2 = chek-summa T[b1&3] (^0x40 pri b0!=0), b3..b7 = 0
// - 12 shagov progona, menyaetsya tolko b0
// - Zhurnal: tolko ASCII (translit), timestamp v kazhdoy stroke
// - Na stranitse zhivoy status: tekushchiy shag, ostatok vremeni,
//   RX, poslednie stroki zhurnala (obnovlenie 0.5 s)
// - OTA s parolem
// ============================================================

#include <WiFi.h>
#include <WebServer.h>
#include <driver/twai.h>
#include <Update.h>

#define FW_VERSION "v2.4.6"
#define TX_PIN 16
#define RX_PIN 17

const char* AP_SSID = "GrantaCAN";
const char* AP_PASS = "granta1234";

WebServer server(80);

// ---------- zhurnal (ring buffer, ASCII) ----------
#define JOURNAL_MAX 120
String journal[JOURNAL_MAX];
int journalHead = 0;
int journalCount = 0;
unsigned long startMs = 0;

void journalAdd(const String& s) {
  unsigned long ms = millis() - startMs;
  char ts[16];
  snprintf(ts, sizeof(ts), "[%02u:%02u.%03u] ", (unsigned)((ms / 60000UL) % 100), (unsigned)((ms / 1000UL) % 60), (unsigned)(ms % 1000));
  journal[journalHead] = String(ts) + s;
  journalHead = (journalHead + 1) % JOURNAL_MAX;
  if (journalCount < JOURNAL_MAX) journalCount++;
}

void journalClear() {
  journalHead = 0;
  journalCount = 0;
}

// ---------- CAN ----------
unsigned long rxTotal = 0;
unsigned long lastTxMs = 0;
unsigned long last35dMs = 0;
uint8_t lastB0 = 0xFF;
uint8_t lastB4_35D = 0xFF;
bool frameLogged = false;   // nuzhno li pechatat sleduyushchiy TX
bool canOk = false;

const uint8_t TCK[4] = {0x84, 0xC8, 0x1C, 0x50};

bool canInit() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)TX_PIN, (gpio_num_t)RX_PIN, TWAI_MODE_NORMAL);
  g.rx_queue_len = 64;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) != ESP_OK) return false;
  if (twai_start() != ESP_OK) return false;
  return true;
}

// formiruem kadry 4A2 po referensu iz logov
void buildFrame(uint8_t b0, uint8_t* d) {
  static bool first = true;
  static uint8_t phase = 0;
  for (int i = 0; i < 8; i++) d[i] = 0;
  d[0] = b0;
  if (first) {
    d[1] = 0x10;
    d[2] = 0x45;
    first = false;
  } else {
    d[1] = 0x20 | (phase++ & 0x0F);
    d[2] = TCK[d[1] & 3];
    if (b0 != 0x00) d[2] ^= 0x40;
  }
}

void send4A2(uint8_t b0) {
  uint8_t d[8];
  buildFrame(b0, d);
  twai_message_t msg;
  msg.identifier = 0x4A2;
  msg.extd = 0;
  msg.rtr = 0;
  msg.data_length_code = 8;
  for (int i = 0; i < 8; i++) msg.data[i] = d[i];
  twai_transmit(&msg, pdMS_TO_TICKS(10));
  if (frameLogged) {
    char buf[64];
    snprintf(buf, sizeof(buf), "[TX] 4A2: %02X %02X %02X %02X %02X %02X %02X %02X",
             d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
    journalAdd(buf);
    frameLogged = false;
  }
}

// obrabotka 35D: izmenenie b4 -> stroka zhurnala (rate limit 100 ms)
void on35D(uint8_t b4) {
  if (b4 == lastB4_35D) return;
  unsigned long now = millis();
  uint8_t prev = lastB4_35D;
  lastB4_35D = b4;
  if (prev != 0xFF && now - last35dMs < 100) return;  // rate limit
  last35dMs = now;
  char buf[80];
  snprintf(buf, sizeof(buf), "35D b4: %s0x%02X -> 0x%02X  zel=%d mig_or=%d or_KK=%d or_OS=%d",
           (prev == 0xFF) ? "(start) " : "",
           prev, b4,
           (b4 & 0x80) ? 1 : 0, (b4 & 0x40) ? 1 : 0,
           (b4 & 0x02) ? 1 : 0, (b4 & 0x01) ? 1 : 0);
  journalAdd(buf);
}

// ---------- testy ----------
struct Step {
  const char* name;
  uint8_t b0;
  uint16_t durMs;
  const char* expect;
};

const Step steps[] = {
  {"T0 fon 10s",         0x00, 10000, "b4 ostayotsya na fone"},
  {"T1 impuls 0x80",     0x80,  1500, "b4 -> 0x81"},
  {"T2 pauza",           0x00,  2000, "vozvrat v bazu"},
  {"T3 impuls 0x40",     0x40,  1500, "b4 -> 0x42"},
  {"T4 pauza",           0x00,  2000, "vozvrat v bazu"},
  {"T5 uderzhanie 0x80", 0x80,  5000, "0x81 derzhitsya bez sbrosa"},
  {"T6 uderzhanie 0x40", 0x40,  5000, "0x42 derzhitsya bez sbrosa"},
  {"T7 impuls 0x80",     0x80,  1500, "b4 -> 0x81"},
  {"T8 0x40 srazu",      0x40,  1500, "0x81 -> 0x42 bez pauzy"},
  {"T9 pauza",           0x00,  2000, "vozvrat v bazu"},
  {"T10 impuls 0xC0",    0xC0,  1500, "oba bita srazu"},
  {"T11 pauza fin",      0x00,  2000, "vozvrat v bazu"}
};
const int STEP_COUNT = sizeof(steps) / sizeof(steps[0]);

bool testRunning = false;
int curStep = -1;
unsigned long stepStart = 0;

void nextStep() {
  curStep++;
  if (curStep >= STEP_COUNT) {
    testRunning = false;
    curStep = -1;
    lastB0 = 0xFF;  // chtoby fon posle progona tozhe otpechatalsya
    journalAdd("=== PROGON ZAVERSHEN ===");
    return;
  }
  stepStart = millis();
  char buf[96];
  snprintf(buf, sizeof(buf), "--- %s: b0=0x%02X (%s) ---", steps[curStep].name, steps[curStep].b0, steps[curStep].expect);
  journalAdd(buf);
}

void startTests() {
  if (testRunning) return;
  testRunning = true;
  curStep = -1;
  frameLogged = false;
  journalAdd("=== START PROGONA: 12 shagov, okolo 40 s ===");
  nextStep();
}

// ---------- OTA ----------
bool otaDenied = false;

void handleOtaUpload() {
  HTTPUpload& up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    if (server.arg("pw") != AP_PASS) {
      otaDenied = true;
      return;
    }
    otaDenied = false;
    Update.begin(UPDATE_SIZE_UNKNOWN);
    journalAdd("OTA: nachalo zahruzki");
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (!otaDenied) Update.write(up.buf, up.currentSize);
  } else if (up.status == UPLOAD_FILE_END) {
    if (!otaDenied && Update.end(true)) {
      journalAdd("OTA: uspeshno, perezagruzka");
      delay(300);
      ESP.restart();
    } else {
      journalAdd("OTA: osibka zapisy ili parol");
    }
  } else if (up.status == UPLOAD_FILE_ABORTED) {
    journalAdd("OTA: prervano");
  }
}

// ---------- web ----------
String buildPage() {
  String html = "<!DOCTYPE html><html><head><meta charset='utf-8'>";
  html += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
  html += "<title>Granta CAN Probe " FW_VERSION "</title></head><body>";
  html += "<h2>Granta CAN Probe " FW_VERSION "</h2>";
  html += "CAN TX=16 RX=17, 500 kbit<p>";
  html += "<div id='st' style='font-size:1.3em;background:#eee;padding:8px;border-radius:6px;'>zapusk...</div>";
  html += "<p>";
  html += "<button onclick=\"fetch('/run').then(()=>poll())\" style='padding:12px 18px'>Prognat vse testy</button> ";
  html += "<button onclick=\"fetch('/clear').then(()=>poll())\" style='padding:12px 18px'>Ochistit</button> ";
  html += "<a href='/log'><button style='padding:12px 18px'>Skachat zhurnal</button></a>";
  html += "<p><form method='POST' action='/ota' enctype='multipart/form-data'>";
  html += "<input type='password' name='pw' placeholder='parol' size='10'> ";
  html += "<input type='file' name='bin' accept='.bin'> ";
  html += "<input type='submit' value='Proshit OTA'>";
  html += "</form>";
  html += "<pre id='lg' style='background:#111;color:#0f0;padding:8px;min-height:200px;max-height:400px;overflow:auto;font-size:0.85em'></pre>";
  html += "<script>";
  html += "function poll(){fetch('/status').then(r=>r.json()).then(j=>{";
  html += "var st=document.getElementById('st');";
  html += "st.textContent=j.run?('IDET: '+j.step+'  |  ostalos '+j.left+' s  |  RX: '+j.rx):('Testy stoit, fon 4A2 idet (b0=0x00)  |  RX: '+j.rx);";
  html += "st.style.background=j.run?'#ffe680':'#eee';";
  html += "document.getElementById('lg').textContent=j.lines.join('\\n');";
  html += "var p=document.getElementById('lg');p.scrollTop=p.scrollHeight;});}";
  html += "setInterval(poll,500);poll();";
  html += "</script></body></html>";
  return html;
}

void handleStatus() {
  String s = "{\"run\":";
  s += testRunning ? "true" : "false";
  s += ",\"step\":\"";
  s += testRunning ? steps[curStep].name : "ozhidanie";
  s += "\"";
  if (testRunning) {
    unsigned long el = millis() - stepStart;
    unsigned long left = (steps[curStep].durMs > el) ? (steps[curStep].durMs - el) : 0;
    s += ",\"left\":";
    s += String(left / 1000.0, 1);
  }
  s += ",\"rx\":";
  s += String(rxTotal);
  s += ",\"lines\":[";
  int n = journalCount;
  if (n > 10) n = 10;
  int start = (journalHead - n + JOURNAL_MAX) % JOURNAL_MAX;
  for (int i = 0; i < n; i++) {
    int idx = (start + i) % JOURNAL_MAX;
    if (i > 0) s += ",";
    s += "\"" + journal[idx] + "\"";
  }
  s += "]}";
  server.send(200, "application/json", s);
}

void handleLog() {
  String out = "Granta CAN Probe " FW_VERSION "\n";
  int start = (journalHead - journalCount + JOURNAL_MAX) % JOURNAL_MAX;
  for (int i = 0; i < journalCount; i++) {
    out += journal[(start + i) % JOURNAL_MAX] + "\n";
  }
  server.sendHeader("Content-Disposition", "attachment; filename=granta_log.txt");
  server.send(200, "text/plain", out);
}

void setup() {
  startMs = millis();
  Serial.begin(115200);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);

  canOk = canInit();
  journalAdd("Granta CAN Probe " FW_VERSION " start");
  if (canOk) {
    journalAdd("TWAI ok: TX=16 RX=17, 500 kbit");
  } else {
    journalAdd("TWAI: osibka inicializacii!");
  }

  server.on("/", []() { server.send(200, "text/html", buildPage()); });
  server.on("/status", handleStatus);
  server.on("/log", HTTP_GET, handleLog);
  server.on("/clear", []() { journalClear(); server.send(200, "text/plain", "ok"); });
  server.on("/run", []() { startTests(); server.send(200, "text/plain", "ok"); });
  server.on("/ota", HTTP_POST, []() {
    server.sendHeader("Connection", "close");
    server.send(200, "text/plain", "ok");
  }, handleOtaUpload);
  server.onNotFound([]() { server.send(404, "text/plain", "net"); });
  server.begin();
}

void loop() {
  server.handleClient();

  // priyom
  twai_message_t r;
  while (twai_receive(&r, 0) == ESP_OK) {
    rxTotal++;
    if (!r.extd && r.identifier == 0x35D && r.data_length_code >= 5) {
      on35D(r.data[4]);
    }
  }

  // shagi
  if (testRunning && millis() - stepStart >= steps[curStep].durMs) {
    nextStep();
  }

  // peredacha 4A2 kazhdye 100 ms
  if (millis() - lastTxMs >= 100) {
    lastTxMs = millis();
    uint8_t b0 = testRunning ? steps[curStep].b0 : 0x00;
    if (b0 != lastB0) {
      lastB0 = b0;
      frameLogged = true;  // sleduyushchiy kadry otpechataetsya v zhurnale
    }
    send4A2(b0);
  }
}
