// ============================================================
//  Granta CC 2.10 — полный UI, AJAX вместо перезагрузки
//  ESP32-S3, TWAI (CAN 2.0), точка доступа cangr / granta2026
// ============================================================
#include <WiFi.h>
#include <WebServer.h>
#include <FS.h>
#include <SPIFFS.h>
#include "driver/twai.h"

// ---- Пины CAN: ВПИШИ СВОИ ЗНАЧЕНИЯ ----
#define CAN_TX_PIN 4
#define CAN_RX_PIN 5

// ---- Точка доступа ----
const char* WIFI_SSID = "cangr";
const char* WIFI_PASS = "granta2026";

// ---- ID кадров ----
const uint32_t CRUISE_ID = 0x4A2;
const uint32_t ECU_ID    = 0x35D;

// ---- Конфиг ----
bool     cfgSlotOn = true;      // слот 4A2 с маской-уровнем
bool     cfgPktOn  = true;      // пакеты кнопок (события)
uint32_t cfgSlotPeriodMs = 100;

// ---- Счётчики ----
uint32_t g_pkts = 0, g_echo = 0, g_rx = 0, g_slots = 0;
uint8_t  g_d4 = 0, g_d5 = 0;
uint32_t g_bootMs = 0;

// ---- Состояние ----
uint8_t  g_mask = 0;            // bit0=A(0x01), bit2=B(0x04)
uint32_t g_lastSlotMs = 0;

// ---- Пакеты: 16 байт = 2 кадра DLC=8, CRC — последние 2 байта ----
const uint8_t PKT_A_PRESS[16]   = {0x0A,0x06,0xFF,0x00,0x00,0x00,0x00,0x00,
                                   0x0A,0x06,0xFF,0x00,0x00,0x00,0xFC,0x82};
const uint8_t PKT_A_RELEASE[16] = {0x0A,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
                                   0x0A,0x00,0x00,0x00,0x00,0x00,0xFD,0x87};
const uint8_t PKT_B_PRESS[16]   = {0x0D,0x06,0xFF,0x00,0x00,0x00,0x00,0x00,
                                   0x0D,0x06,0xFF,0x00,0x00,0x00,0xFC,0x7F};
const uint8_t PKT_B_RELEASE[16] = {0x0D,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
                                   0x0D,0x00,0x00,0x00,0x00,0x00,0xFD,0x84};

WebServer server(80);

// ---- Прототипы ----
void  canInit();
bool  canSend(uint32_t id, const uint8_t* data, uint8_t len);
void  sendPacket(const uint8_t* pkt);
void  pktSendEvent(char key, const char* op);
void  slotTick();
void  pumpCan();
String hex2(uint8_t v);
void  logLine(const String& s);
void  cfgSave();
void  cfgLoad();
void  handleRoot();
void  handleStat();
void  handleAct();
void  handleSwitch();
void  handleSet();
void  handleDump();
void  handleClear();
void  handleLogtail();

// ============================================================
//  Страница: обновление через fetch/AJAX — БЕЗ перезагрузки
// ============================================================
const char* PAGE_HTML = R"rawliteral(<!DOCTYPE html><html><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Granta CC 2.10</title>
<style>
body{background:#111;color:#eee;font-family:sans-serif;margin:12px;max-width:520px}
.box{background:#222;border-radius:8px;padding:10px;margin:8px 0}
.btn{border:none;border-radius:8px;padding:16px 14px;margin:4px 0;font-size:16px;color:#fff;width:46%}
.red{background:#a00}.gray{background:#333}.green{background:#080}
.lamp{display:inline-block;width:14px;height:14px;border-radius:50%;background:#333;margin-right:6px;vertical-align:middle}
.on{background:#ffcc00}
.tgl{cursor:pointer;color:#ffd24d}
a{color:#7ab7ff}
#log{font-family:monospace;font-size:11px;white-space:pre-wrap;background:#000;
padding:8px;border-radius:6px;max-height:240px;overflow-y:auto}
input{width:70px;background:#222;color:#eee;border:1px solid #555;border-radius:4px;padding:4px}
h2{margin:6px 0}
</style></head><body>
<h2>Granta CC 2.10</h2>
<div class="box" id="ecu">ECU 0x35D: d4=-- d5=--</div>
<div class="box"><span class="lamp" id="lamp80"></span>CC (0x80) &nbsp;
<span class="lamp" id="lamp40"></span>SL (0x40)</div>
<div class="box">
<button class="btn red" onclick="act('A','press')">A нажать</button>
<button class="btn gray" onclick="act('A','rel')">A отпустить</button>
<button class="btn green" onclick="act('B','press')">B нажать</button>
<button class="btn gray" onclick="act('B','rel')">B отпустить</button>
</div>
<div class="box">Пакеты: <b id="pkts">0</b> Эхо: <b id="echo">0</b>
RX: <b id="rx">0</b> Слоты: <b id="slots">0</b> Аптайм: <b id="up">0</b>с</div>
<div class="box">Слот: <span class="tgl" id="slotT" onclick="sw('slot')">?</span> |
Пакет: <span class="tgl" id="pktT" onclick="sw('pkt')">?</span> |
Период: <input id="per" onchange="setPer(this.value)"> мс</div>
<div class="box" id="log">загрузка лога...</div>
<div><a href="/dump">Дамп лога</a> | <a href="/clear">Очистить лог</a></div>
<script>
function upd(){
fetch('/stat').then(function(r){return r.json()}).then(function(j){
document.getElementById('ecu').textContent='ECU 0x35D: d4='+j.d4+' d5='+j.d5+' (0x80 CC / 0x40 SL)';
var d4=parseInt(j.d4,16);
document.getElementById('lamp80').className='lamp'+((d4&0x80)?' on':'');
document.getElementById('lamp40').className='lamp'+((d4&0x40)?' on':'');
document.getElementById('pkts').textContent=j.pkts;
document.getElementById('echo').textContent=j.echo;
document.getElementById('rx').textContent=j.rx;
document.getElementById('slots').textContent=j.slots;
document.getElementById('up').textContent=j.up;
document.getElementById('slotT').textContent=j.slot?'вкл':'выкл';
document.getElementById('pktT').textContent=j.pkt?'вкл':'выкл';
if(document.activeElement!==document.getElementById('per'))document.getElementById('per').value=j.per;
});
}
function act(k,o){fetch('/act?key='+k+'&op='+o).then(upd)}
function sw(m){fetch('/sw?mode='+m).then(upd)}
function setPer(v){fetch('/set?per='+v)}
setInterval(upd,1000);
setInterval(function(){fetch('/logtail').then(function(r){return r.text()})
.then(function(t){document.getElementById('log').textContent=t})},2000);
fetch('/logtail').then(function(r){return r.text()})
.then(function(t){document.getElementById('log').textContent=t});
upd();
</script></body></html>)rawliteral";

// ============================================================
//  CAN / TWAI
// ============================================================
void canInit() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  g.rx_queue_len = 64;
  twai_timing_config_t  t  = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t  fl = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &fl) == ESP_OK) {
    twai_start();
    Serial.println("CAN: TWAI started (TX=" + String(CAN_TX_PIN) + " RX=" + String(CAN_RX_PIN) + ")");
    logLine("CAN started");
  } else {
    Serial.println("CAN: install FAILED");
    logLine("CAN install FAILED");
  }
}

bool canSend(uint32_t id, const uint8_t* data, uint8_t len) {
  twai_message_t m;
  memset(&m, 0, sizeof(m));
  m.identifier = id;
  m.extd = 0;
  m.data_length_code = len;
  memcpy(m.data, data, len);
  if (twai_transmit(&m, 0) == ESP_OK) { g_echo++; return true; }
  return false;
}

// пакет = 2 кадра 4A2 с паузой 500 мкс (как в DLL)
void sendPacket(const uint8_t* pkt) {
  if (!cfgPktOn) return;
  canSend(CRUISE_ID, pkt, 8);
  delayMicroseconds(500);
  canSend(CRUISE_ID, pkt + 8, 8);
  g_pkts++;
}

// событие кнопки: один пакет на действие, ретрая нет
void pktSendEvent(char key, const char* op) {
  const uint8_t* p = nullptr;
  if (key == 'A' && !strcmp(op, "press")) p = PKT_A_PRESS;
  else if (key == 'A' && !strcmp(op, "rel")) p = PKT_A_RELEASE;
  else if (key == 'B' && !strcmp(op, "press")) p = PKT_B_PRESS;
  else if (key == 'B' && !strcmp(op, "rel")) p = PKT_B_RELEASE;
  if (!p) return;
  sendPacket(p);
  logLine(String("ACT ") + key + " " + op + " -> pkt sent");
  // уровень в слоте: A=0x01, B=0x04
  uint8_t bit = (key == 'A') ? 0x01 : 0x04;
  if (!strcmp(op, "press")) g_mask |= bit; else g_mask &= ~bit;
}

// слот 4A2 с маской d1 как уровнем
void slotTick() {
  if (!cfgSlotOn) return;
  uint32_t now = millis();
  if (now - g_lastSlotMs < cfgSlotPeriodMs) return;
  g_lastSlotMs = now;
  uint8_t f[8] = {0x00, g_mask, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  canSend(CRUISE_ID, f, 8);
  g_slots++;
}

void pumpCan() {
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {
    g_rx++;
    if (m.identifier == ECU_ID && m.data_length_code >= 6) {
      uint8_t nd4 = m.data[4], nd5 = m.data[5];
      if (nd4 != g_d4 || nd5 != g_d5) {
        g_d4 = nd4; g_d5 = nd5;
        logLine("RX 35D d4=" + hex2(g_d4) + " d5=" + hex2(g_d5));
      }
    }
  }
}

// ============================================================
//  Лог и конфиг
// ============================================================
String hex2(uint8_t v) {
  char b[3];
  sprintf(b, "%02X", v);
  return String(b);
}

void logLine(const String& s) {
  if (SPIFFS.totalBytes() - SPIFFS.usedBytes() < 6144) SPIFFS.remove("/log.txt");
  File f = SPIFFS.open("/log.txt", "a");
  if (f) { f.println("[" + String((millis() - g_bootMs) / 1000) + "s] " + s); f.close(); }
  Serial.println(s);
}

void cfgSave() {
  File f = SPIFFS.open("/cfg.txt", "w");
  if (f) { f.printf("%u %u %u\n", (unsigned)cfgSlotOn, (unsigned)cfgPktOn, (unsigned)cfgSlotPeriodMs); f.close(); }
}

void cfgLoad() {
  if (!SPIFFS.exists("/cfg.txt")) return;
  File f = SPIFFS.open("/cfg.txt", "r");
  if (!f) return;
  String s = f.readString();
  f.close();
  unsigned a = 0, b = 0, c = 0;
  if (sscanf(s.c_str(), "%u %u %u", &a, &b, &c) == 3) {
    cfgSlotOn = a != 0; cfgPktOn = b != 0; cfgSlotPeriodMs = c;
    if (cfgSlotPeriodMs < 20) cfgSlotPeriodMs = 20;
    if (cfgSlotPeriodMs > 5000) cfgSlotPeriodMs = 5000;
  }
}

// ============================================================
//  HTTP
// ============================================================
void handleRoot() { server.send(200, "text/html", PAGE_HTML); }

void handleStat() {
  String j = "{\"d4\":\"" + hex2(g_d4) + "\",\"d5\":\"" + hex2(g_d5) + "\"," +
             "\"pkts\":" + String(g_pkts) + ",\"echo\":" + String(g_echo) + "," +
             "\"rx\":" + String(g_rx) + ",\"slots\":" + String(g_slots) + "," +
             "\"up\":" + String((millis() - g_bootMs) / 1000) + "," +
             "\"slot\":" + String(cfgSlotOn ? 1 : 0) + "," +
             "\"pkt\":" + String(cfgPktOn ? 1 : 0) + "," +
             "\"per\":" + String(cfgSlotPeriodMs) + "}";
  server.send(200, "application/json", j);
}

void handleAct() {
  if (server.hasArg("key") && server.hasArg("op")) {
    pktSendEvent(server.arg("key")[0], server.arg("op").c_str());
    server.send(200, "text/plain", "ok");
  } else server.send(400, "text/plain", "bad args");
}

void handleSwitch() {
  if (!server.hasArg("mode")) { server.send(400, "text/plain", "bad args"); return; }
  String m = server.arg("mode");
  if (m == "slot") cfgSlotOn = !cfgSlotOn;
  else if (m == "pkt") cfgPktOn = !cfgPktOn;
  cfgSave();
  logLine("CFG slot=" + String(cfgSlotOn) + " pkt=" + String(cfgPktOn));
  server.send(200, "text/plain", "ok");
}

void handleSet() {
  if (server.hasArg("per")) {
    long p = server.arg("per").toInt();
    if (p >= 20 && p <= 5000) { cfgSlotPeriodMs = p; cfgSave(); logLine("CFG period=" + String(p) + "ms"); }
  }
  server.send(200, "text/plain", "ok");
}

void handleDump() {
  if (!SPIFFS.exists("/log.txt")) { server.send(200, "text/plain", "log empty"); return; }
  File f = SPIFFS.open("/log.txt", "r");
  server.sendHeader("Content-Disposition", "attachment; filename=granta_log.txt");
  server.streamFile(f, "text/plain");
  f.close();
}

void handleClear() {
  SPIFFS.remove("/log.txt");
  logLine("log cleared");
  server.send(200, "text/plain", "cleared");
}

void handleLogtail() {
  if (!SPIFFS.exists("/log.txt")) { server.send(200, "text/plain", ""); return; }
  File f = SPIFFS.open("/log.txt", "r");
  size_t sz = f.size();
  size_t start = (sz > 3000) ? (sz - 3000) : 0;
  f.seek(start);
  String out = f.readString();
  f.close();
  server.send(200, "text/plain", out);
}

// ============================================================
//  setup / loop
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(200);
  g_bootMs = millis();
  SPIFFS.begin(true);
  cfgLoad();
  canInit();
  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_SSID, WIFI_PASS);
  Serial.println("AP: " + String(WIFI_SSID) + " IP: " + WiFi.softAPIP().toString());
  logLine("boot 2.10, AP " + String(WIFI_SSID) + " " + WiFi.softAPIP().toString());

  server.on("/", handleRoot);
  server.on("/stat", handleStat);
  server.on("/act", handleAct);
  server.on("/sw", handleSwitch);
  server.on("/set", handleSet);
  server.on("/dump", handleDump);
  server.on("/clear", handleClear);
  server.on("/logtail", handleLogtail);
  server.begin();
  logLine("HTTP ready on 192.168.4.1");
}

void loop() {
  server.handleClient();
  pumpCan();
  slotTick();
  yield();
}
