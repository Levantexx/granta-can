// granta_cc_2_10.ino — версия 2.10, пересборка от 2026-12-20
// Lada Granta FL / ЭБУ M74CAN: эмуляция клавиш круиза через ESP32-S3
// WiFi: собственная точка доступа "cangr" / "granta2026", панель: http://192.168.4.1
// Пакеты: два кадра 0x4A2 с паузой 500 мкс, тела и CRC из дампа DLL
// Слот 0x4A2: периодический, маска кнопок как УРОВЕНЬ (A=0x01, B=0x04)

#include <WiFi.h>
#include <WebServer.h>
#include <SPIFFS.h>
#include "driver/twai.h"

// ===== Веб-страница (объявлена до использования — урок CI) =====
static const char PAGE_HTML[] PROGMEM = R"HTMLBLOCK(<!DOCTYPE html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Granta CC 2.10</title><style>
body{background:#111;color:#ddd;font-family:monospace;margin:0;padding:12px}
h1{font-size:18px;color:#7cf;margin:4px 0}
.row{display:flex;gap:8px;margin:8px 0;flex-wrap:wrap}
button{background:#333;color:#eee;border:1px solid #555;border-radius:6px;padding:10px 14px;font-size:15px}
button:active{background:#5a5}
.state{display:inline-block;padding:4px 10px;border:1px solid #555;border-radius:6px;margin-right:10px}
.on{background:#273;color:#8f8}
input{background:#222;color:#eee;border:1px solid #555;border-radius:4px;padding:6px;width:70px}
#log{height:150px;overflow-y:scroll;background:#000;border:1px solid #333;padding:6px;font-size:11px;white-space:pre-wrap;margin-top:10px}
.lbl{color:#8ab;font-size:13px}
</style></head><body>
<h1>Granta CC 2.10 &mdash; панели cruize/SL</h1>
<div class="row">
 <span class="lbl">d4 (hex):</span><span class="state" id="d4">--</span>
 <span class="lbl">d5 (hex):</span><span class="state" id="d5">--</span>
</div>
<div class="row">
 <span class="lbl">0x80 круиз:</span><span class="state" id="l80">OFF</span>
 <span class="lbl">0x40 SL:</span><span class="state" id="l40">OFF</span>
</div>
<div class="row">
 <span class="lbl">Пакеты:</span><span class="state" id="pk">0</span>
 <span class="lbl">Эхо:</span><span class="state" id="ec">0</span>
</div>
<h3>Клавиши (пакеты-события)</h3>
<div class="row">
 <button onclick="g('/ap')">A нажать</button><button onclick="g('/ar')">A отпустить</button>
 <button onclick="g('/bp')">B нажать</button><button onclick="g('/br')">B отпустить</button>
</div>
<div class="row">
 <input id="t42" value="01"><button onclick="g('/t42?v='+document.getElementById('t42').value)">Отправить 42 07</button>
 <button onclick="g('/e3')">E3</button>
</div>
<h3>Слот 4A2 (маска-уровень)</h3>
<div class="row">
 <button onclick="g('/cfg?slot='+(cfgSlot?0:1))">Слот: <span id="sl">вкл</span></button>
 <button onclick="g('/cfg?pkt='+(cfgPkt?0:1))">Пакеты: <span id="pkb">вкл</span></button>
 <input id="ms" value="100"><button onclick="g('/cfg?ms='+document.getElementById('ms').value)">Период мс</button>
</div>
<div class="row"><a href="/dump" style="color:#7cf">Выгрузить лог</a> &nbsp; <a href="/clear" style="color:#f87">Очистить лог</a></div>
<div id="log"></div>
<script>
let cfgSlot=true,cfgPkt=true;
function g(u){fetch(u).then(r=>r.text()).then(t=>log(t));}
function log(s){const d=document.getElementById('log');d.textContent=s+"\n"+d.textContent;d.scrollTop=0;}
function poll(){fetch('/api').then(r=>r.json()).then(j=>{
 document.getElementById('d4').textContent=j.d4;
 document.getElementById('d5').textContent=j.d5;
 document.getElementById('l80').className=(parseInt(j.d4,16)&0x80)?'state on':'state';
 document.getElementById('l40').className=(parseInt(j.d4,16)&0x40)?'state on':'state';
 document.getElementById('l80').textContent=(parseInt(j.d4,16)&0x80)?'ON':'OFF';
 document.getElementById('l40').textContent=(parseInt(j.d4,16)&0x40)?'ON':'OFF';
 document.getElementById('pk').textContent=j.pk;
 document.getElementById('ec').textContent=j.ec;
 document.getElementById('sl').textContent=j.slot?'вкл':'выкл';
 document.getElementById('pkb').textContent=j.pkt?'вкл':'выкл';
 cfgSlot=j.slot;cfgPkt=j.pkt;});}
setInterval(poll,500);poll();
</script></body></html>)HTMLBLOCK";

// ===== НАСТРОЙКИ ЖЕЛЕЗА (впиши свои пины!) =====
#define CAN_TX_PIN 4
#define CAN_RX_PIN 5

// ===== WiFi (точка доступа) =====
#define WIFI_SSID "cangr"
#define WIFI_PASS "granta2026"

// ===== Шина =====
#define CRUISE_ID 0x4A2
#define ECU_ID    0x35D

WebServer server(80);

// ---- Тела пакетов из дампа DLL: 16 байтов = два кадра 4A2 ----
// CRC захардкожены из дампа (проверены 4 раза): press FC 82 / FD 87, release FC 7F / FD 84
static const uint8_t PKT_A_PRESS[16]   = {0x0A,0x06,0xFF,0,0,0,0,0, 0,0,0,0,0,0,0xFC,0x82};
static const uint8_t PKT_A_RELEASE[16] = {0x0A,0x00,0x00,0,0,0,0,0, 0,0,0,0,0,0,0xFD,0x87};
static const uint8_t PKT_B_PRESS[16]   = {0x0D,0x06,0xFF,0,0,0,0,0, 0,0,0,0,0,0,0xFC,0x7F};
static const uint8_t PKT_B_RELEASE[16] = {0x0D,0x00,0x00,0,0,0,0,0, 0,0,0,0,0,0,0xFD,0x84};

// ---- Состояние ----
bool keyA_down = false, keyB_down = false;
bool slotEnabled = true, pktEnabled = true;
uint32_t periodMs = 100;
uint32_t pkCount = 0, echoCount = 0;
uint8_t  g_lastD4 = 0, g_lastD5 = 0;
uint8_t  g_prevD4 = 0;
uint32_t lastSlot = 0;

// ---- Прототипы (важно для CI) ----
bool canSend(uint32_t id, const uint8_t* d, uint8_t len);
void pktSend(const uint8_t* body, const char* tag);
void slotTick();
void pumpCan();
void cfgLoad();
void cfgSave();
void logLine(const String& s);
void handleRoot();
void handleApi();
void handleBtn();
void handleCfg();
void handleDump();
void handleClear();

// ===== ЛОГ =====
#define LOG_MAX 400000

void logLine(const String& s) {
  if (SPIFFS.exists("/log.txt")) {
    if (SPIFFS.size() > LOG_MAX) SPIFFS.remove("/log.txt");
  }
  File f = SPIFFS.open("/log.txt", FILE_APPEND);
  if (!f) return;
  f.println(String(millis()) + " " + s);
  f.close();
}

void logD4(uint8_t d4) {
  char buf[32];
  snprintf(buf, sizeof(buf), "D4 %02X -> %02X", g_prevD4, d4);
  logLine(String(buf));
}

// ===== CAN =====
bool canSend(uint32_t id, const uint8_t* d, uint8_t len) {
  twai_message_t m;
  m.identifier = id;
  m.extd = 0; m.rtr = 0;
  m.flags = TWAI_MSG_FLAG_SELF; // self-reception: эхо своих кадров в очередь RX
  m.data_length_code = len;
  for (uint8_t i = 0; i < 8; i++) m.data[i] = (i < len) ? d[i] : 0;
  return twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK;
}

// Один пакет на действие: два кадра 4A2, пауза 500 мкс — как в DLL
void pktSend(const uint8_t* body, const char* tag) {
  if (!pktEnabled) return;
  canSend(CRUISE_ID, body, 8);
  delayMicroseconds(500);
  canSend(CRUISE_ID, body + 8, 8);
  pkCount++;
  logLine(String("PKT ") + tag);
}

// Слот: периодический кадр, маска кнопок как уровень
void slotTick() {
  if (!slotEnabled) return;
  uint32_t now = millis();
  if (now - lastSlot < periodMs) return;
  lastSlot = now;
  uint8_t d[8];
  d[0] = 0x0A;
  d[1] = (uint8_t)((keyA_down ? 0x01 : 0) | (keyB_down ? 0x04 : 0));
  for (uint8_t i = 2; i < 8; i++) d[i] = 0;
  canSend(CRUISE_ID, d, 8);
}

void pumpCan() {
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {
    if (m.identifier == ECU_ID) {
      uint8_t d4 = (m.data_length_code > 4) ? m.data[4] : 0;
      uint8_t d5 = (m.data_length_code > 5) ? m.data[5] : 0;
      if (d4 != g_prevD4) { logD4(d4); g_prevD4 = d4; }
      g_lastD4 = d4; g_lastD5 = d5;
    } else if (m.identifier == CRUISE_ID) {
      echoCount++;
    }
  }
}

// ===== КОНФИГ =====
void cfgLoad() {
  if (!SPIFFS.exists("/config.txt")) return;
  File f = SPIFFS.open("/config.txt", FILE_READ);
  if (!f) return;
  String s = f.readString();
  f.close();
  unsigned a = 1, b = 1, c = 100;
  if (sscanf(s.c_str(), "%u %u %u", &a, &b, &c) == 3) {
    slotEnabled = (a != 0);
    pktEnabled  = (b != 0);
    periodMs    = (c >= 10 && c <= 1000) ? c : 100;
  }
}

void cfgSave() {
  String s = String(slotEnabled ? 1 : 0) + " " + String(pktEnabled ? 1 : 0) + " " + String(periodMs);
  File f = SPIFFS.open("/config.txt", FILE_WRITE);
  if (!f) return;
  f.print(s);
  f.close();
}

// ===== HTTP =====
void handleRoot() {
  server.send(200, "text/html", PAGE_HTML);
}

void handleApi() {
  char buf[160];
  snprintf(buf, sizeof(buf),
    "{\"d4\":\"%02X\",\"d5\":\"%02X\",\"pk\":%u,\"ec\":%u,\"slot\":%d,\"pkt\":%d}",
    g_lastD4, g_lastD5, (unsigned)pkCount, (unsigned)echoCount,
    slotEnabled ? 1 : 0, pktEnabled ? 1 : 0);
  server.send(200, "application/json", String(buf));
}

void handleBtn() {
  String p = server.pathArg(0); // не используется, маршруты отдельные
  server.send(200, "text/plain", "ok");
}

void handleCfg() {
  if (server.hasArg("slot")) slotEnabled = (server.arg("slot") == "1");
  if (server.hasArg("pkt"))  pktEnabled  = (server.arg("pkt") == "1");
  if (server.hasArg("ms")) {
    uint32_t v = server.arg("ms").toInt();
    if (v >= 10 && v <= 1000) periodMs = v;
  }
  cfgSave();
  server.send(200, "text/plain", "cfg ok");
}

void handleDump() {
  if (!SPIFFS.exists("/log.txt")) {
    server.send(200, "text/plain", "(log empty)");
    return;
  }
  File f = SPIFFS.open("/log.txt", FILE_READ);
  server.streamFile(f, "text/plain");
  f.close();
}

void handleClear() {
  SPIFFS.remove("/log.txt");
  logLine("log cleared");
  server.send(200, "text/plain", "cleared");
}

// ===== SETUP / LOOP =====
void setup() {
  Serial.begin(115200);
  delay(300);

  if (!SPIFFS.begin(true)) Serial.println("SPIFFS fail");
  cfgLoad();

  // Точка доступа — единственный режим, без попыток подключения
  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_SSID, WIFI_PASS);
  Serial.print("AP '"); Serial.print(WIFI_SSID);
  Serial.print("' up, IP: "); Serial.println(WiFi.softAPIP());

  // TWAI (новый API esp32 4.0.0)
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
    (gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_SELF_TEST);
  g.rx_queue_len = 32;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t flt = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &flt) != ESP_OK) {
    Serial.println("TWAI install fail");
  } else if (twai_start() != ESP_OK) {
    Serial.println("TWAI start fail");
  } else {
    Serial.println("TWAI started 500kbit");
  }

  server.on("/", handleRoot);
  server.on("/api", handleApi);
  server.on("/ap", []() { keyA_down = true;  pktSend(PKT_A_PRESS,   "A press");   handleApi(); });
  server.on("/ar", []() { keyA_down = false; pktSend(PKT_A_RELEASE, "A release"); handleApi(); });
  server.on("/bp", []() { keyB_down = true;  pktSend(PKT_B_PRESS,   "B press");   handleApi(); });
  server.on("/br", []() { keyB_down = false; pktSend(PKT_B_RELEASE, "B release"); handleApi(); });
  server.on("/t42", []() {
    uint8_t v = (uint8_t)server.arg("v").toInt();
    uint8_t body[16];
    for (uint8_t i = 0; i < 16; i++) body[i] = 0;
    body[0] = 0x42; body[1] = 0x07; body[2] = v; // CRC не подтверждён — тестовая посылка
    pktSend(body, "42 07 test");
    handleApi();
  });
  server.on("/e3", []() {
    uint8_t body[16];
    for (uint8_t i = 0; i < 16; i++) body[i] = 0;
    body[0] = 0xE3; // гипотеза: Menu, CRC не подтверждён
    pktSend(body, "E3 test");
    handleApi();
  });
  server.on("/cfg", handleCfg);
  server.on("/dump", handleDump);
  server.on("/clear", handleClear);
  server.onNotFound(handleRoot);
  server.begin();

  logLine("=== boot 2.10 ===");
}

void loop() {
  pumpCan();
  slotTick();
  server.handleClient();
  delay(1);
}
