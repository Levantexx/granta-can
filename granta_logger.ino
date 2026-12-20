/*
  Granta CC 2.10 (fix 3)
  - исправлено: PAGE_HTML объявлена до первого использования (handleRoot)
  - исправлено: cfgLoad без fscanf/FILE* — чтение через readStringUntil
  - canSend возвращает bool; все прототипы наверху
  - пакеты DLL: 16 байтов -> два кадра 0x4A2 с паузой 500 мкс, CRC = 0x10000 - сумма14
  - клавиша A (0A): 06 FF = нажать, 00 00 = отпустить; клавиша B (0D) — то же
  - слот держит маску в d1 как уровень (A=0x01, B=0x04), период настраивается
  - панель показывает весь d4/d5 в hex
*/
#include <WiFi.h>
#include <WebServer.h>
#include <SPIFFS.h>
#include "driver/can.h"

// ---------- прототипы (наверху, порядок функций больше не важен) ----------
bool  canSend(uint32_t id, const uint8_t *data, uint8_t len);
void  pktSendEvent(uint8_t type, const uint8_t *body);
void  cruiseSendNow();
void  cfgLoad();
void  cfgSave();
void  handleRoot();
void  handleCmd();
void  handleDump();
void  parse35D(const uint8_t *d);
String pageHtml();

// ---------- состояние 35D для панели ----------
volatile uint8_t g_lastD4 = 0, g_lastD5 = 0;
void parse35D(const uint8_t *d) { g_lastD4 = d[4]; g_lastD5 = d[5]; }

// ---------- конфиг ----------
struct Cfg {
  bool slotOn;
  bool pktOn;
  uint32_t slotPeriod;   // мс
};
Cfg cfg = { true, true, 100 };

const char *CFG_PATH = "/cc_cfg.txt";

// ---------- CAN ----------
#define CRUISE_ID 0x4A2
const uint32_t STAT_ID = 0x35D;

// маски клавиш в слоте (d1)
const uint8_t MASK_A = 0x01;
const uint8_t MASK_B = 0x04;

uint8_t slotMask = 0;          // текущий уровень в потоке
uint32_t lastSlotMs = 0;
uint32_t pktCount = 0;
uint32_t echoCount = 0;
uint32_t txCount = 0;
bool lastKeyA = false, lastKeyB = false;

// ---------- ОЗУ-лог ----------
const size_t LOG_MAX = 16000;
char    *g_logbuf = nullptr;
size_t   g_loglen = 0;
const char *DUMP_PATH = "/logdump.txt";

void logFrame(const char *dir, uint32_t id, const uint8_t *d, uint8_t len) {
  if (!g_logbuf) return;
  char line[96];
  int n = snprintf(line, sizeof(line), "%lu,%s,%lX,", (unsigned long)millis(), dir, (unsigned long)id);
  for (uint8_t i = 0; i < len && n < (int)sizeof(line) - 4; i++) n += snprintf(line + n, sizeof(line) - n, "%02X,", d[i]);
  if (n > 0 && line[n - 1] == ',') n--;
  n += snprintf(line + n, sizeof(line) - n, "\n");
  if (g_loglen + n > LOG_MAX) {
    // выгрузка на SPIFFS только при заполнении
    File f = SPIFFS.open(DUMP_PATH, FILE_APPEND);
    if (f) { f.write((const uint8_t*)g_logbuf, g_loglen); f.close(); }
    g_loglen = 0;
  }
  memcpy(g_logbuf + g_loglen, line, n);
  g_loglen += n;
}

// ---------- CAN ----------
bool canSend(uint32_t id, const uint8_t *data, uint8_t len) {
  twai_message_t m;
  m.identifier = id;
  m.extd = 0; m.rtr = 0; m.data_length_code = len;
  for (uint8_t i = 0; i < len; i++) m.data[i] = data[i];
  logFrame("TX", id, data, len);
  txCount++;
  return twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK;
}

// ---------- пакет DLL ----------
// pkt16: [00 00 00 00][07 type][body 8][CRC_hi CRC_lo]
void mmcBuildPacket(uint8_t type, const uint8_t *body, uint8_t dyn11, uint8_t *pkt16) {
  memset(pkt16, 0, 4);
  pkt16[4] = 0x07; pkt16[5] = type;
  memcpy(&pkt16[6], body, 8);
  if (type == 0xE0 && body[0] == 0x42) pkt16[11] = dyn11; // байт 11 — динамика 42
  uint32_t s = 0;
  for (int i = 0; i < 14; i++) s += pkt16[i];
  uint16_t c = (uint16_t)(0x10000u - s);
  pkt16[14] = (uint8_t)(c >> 8);
  pkt16[15] = (uint8_t)(c & 0xFF);
}

void pktSendEvent(uint8_t type, const uint8_t *body) {
  uint8_t pkt[16], d1[8], d2[8];
  mmcBuildPacket(type, body, 0x07, pkt);
  memcpy(d1, pkt, 8);
  memcpy(d2, pkt + 8, 8);
  bool ok = canSend(CRUISE_ID, d1, 8);
  if (ok) {
    delayMicroseconds(500);
    canSend(CRUISE_ID, d2, 8);
    pktCount++;
  }
}

// тела клавиш (из дампа DLL)
const uint8_t BODY_A_PRESS[8]   = {0x0A, 0x06, 0xFF, 0xAA, 0xAA, 0xAA, 0xFC, 0x82}; // заполнитель CRC пересчитывается
const uint8_t BODY_A_RELEASE[8] = {0x0A, 0x00, 0x00, 0xAA, 0xAA, 0xAA, 0xFD, 0x87};
const uint8_t BODY_B_PRESS[8]   = {0x0D, 0x06, 0xFF, 0xAA, 0xAA, 0xAA, 0xFC, 0x7F};
const uint8_t BODY_B_RELEASE[8] = {0x0D, 0x00, 0x00, 0xAA, 0xAA, 0xAA, 0xFD, 0x84};

void sendKeyA(bool press) { pktSendEvent(0xE0, press ? BODY_A_PRESS : BODY_A_RELEASE); }
void sendKeyB(bool press) { pktSendEvent(0xE0, press ? BODY_B_PRESS : BODY_B_RELEASE); }

// слот: уровень в d1, держится пока клавиша «нажата» на странице
void cruiseSendNow() {
  uint8_t d[8] = {0,0,0,0,0,0,0,0};
  d[0] = 0x00;                 // формат A: кнопки в d1
  d[1] = slotMask;
  canSend(CRUISE_ID, d, 8);
}

// ---------- RX ----------
void canTask(void*) {
  twai_message_t m;
  for (;;) {
    if (twai_receive(&m, pdMS_TO_TICKS(50)) == ESP_OK) {
      if (m.identifier == CRUISE_ID) echoCount++;     // эхо своих
      if (m.identifier == STAT_ID) parse35D(m.data);
      logFrame("RX", m.identifier, m.data, m.data_length_code);
    }
  }
}

// ---------- конфиг: БЕЗ fscanf / FILE* ----------
void cfgSave() {
  File f = SPIFFS.open(CFG_PATH, FILE_WRITE);
  if (!f) return;
  f.printf("%u %u %lu\n", (unsigned)cfg.slotOn, (unsigned)cfg.pktOn, (unsigned long)cfg.slotPeriod);
  f.close();
}

void cfgLoad() {
  if (!SPIFFS.exists(CFG_PATH)) { cfgSave(); return; }
  File f = SPIFFS.open(CFG_PATH, FILE_READ);
  if (!f) return;
  String s = f.readString();
  f.close();
  int a = 0, b = 0;
  unsigned long p = 0;
  if (sscanf(s.c_str(), "%d %d %lu", &a, &b, &p) == 3) {
    cfg.slotOn = a != 0;
    cfg.pktOn  = b != 0;
    cfg.slotPeriod = p ? p : 100;
  }
}

// ---------- веб ----------
// PAGE_HTML объявлена ЗДЕСЬ, до handleRoot — фикс ошибки «not declared in this scope»
const char PAGE_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html><html><head><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<title>Granta CC 2.10</title><style>
body{font-family:sans-serif;background:#111;color:#eee;margin:12px}
button{padding:14px 18px;margin:6px;font-size:18px;border:0;border-radius:8px;background:#2a6;color:#fff}
button.b{background:#a62}.on{outline:3px solid #ff0}
.row{margin:8px 0}code{color:#8f8}
#d4,#d5{font-size:22px;font-weight:bold;color:#ffd}
</style></head><body>
<h2>Granta CC 2.10</h2>
<div class=row>Клавиша A (0A): <button onclick=c('a1')>нажать</button><button class=b onclick=c('a0')>отпустить</button></div>
<div class=row>Клавиша B (0D): <button onclick=c('b1')>нажать</button><button class=b onclick=c('b0')>отпустить</button></div>
<div class=row>Служебные: <button onclick=c('e42')>42 07 xx</button> <input id=v size=3 value=07> <button onclick=c('e3')>E3</button></div>
<hr>
<div class=row>Слот: <button id=sl onclick=c('sl')></button> Пакет: <button id=pk onclick=c('pk')></button></div>
<div class=row>Период слота (мс): <input id=per size=5 onchange=c('per')></div>
<hr>
<div class=row>d4: <span id=d4>00</span> d5: <span id=d5>00</span></div>
<div class=row>Пакетов: <span id=pc>0</span> Эхо: <span id=ec>0</span> TX: <span id=tc>0</span></div>
<div class=row><a href=/dump>выгрузить лог</a></div>
<script>
function c(x){fetch('/cmd?v='+x+(x=='per'?'&p='+document.getElementById('per').value:'')).then(r=>r.json()).then(upd)}
function upd(j){
 document.getElementById('d4').textContent=j.d4;
 document.getElementById('d5').textContent=j.d5;
 document.getElementById('pc').textContent=j.pc;
 document.getElementById('ec').textContent=j.ec;
 document.getElementById('tc').textContent=j.tc;
 var sl=document.getElementById('sl'),pk=document.getElementById('pk');
 sl.textContent=j.sl?'Слот ВКЛ':'Слот ВЫКЛ'; sl.className=j.sl?'on':'b';
 pk.textContent=j.pk?'Пакет ВКЛ':'Пакет ВЫКЛ'; pk.className=j.pk?'on':'b';
 if(!document.getElementById('per').value) document.getElementById('per').value=j.per;
}
setInterval(()=>fetch('/cmd?v=st').then(r=>r.json()).then(upd),700);
c('st');
</script></body></html>
)HTML";

String pageHtml() { return String(FPSTR(PAGE_HTML)); }

WebServer server(80);

void handleRoot() {
  server.send(200, "text/html", pageHtml());
}

void handleCmd() {
  String v = server.arg("v");
  if (v == "a1") { lastKeyA = true;  slotMask |= MASK_A; if (cfg.pktOn) sendKeyA(true);  }
  else if (v == "a0") { lastKeyA = false; slotMask &= ~MASK_A; if (cfg.pktOn) sendKeyA(false); }
  else if (v == "b1") { lastKeyB = true;  slotMask |= MASK_B; if (cfg.pktOn) sendKeyB(true);  }
  else if (v == "b0") { lastKeyB = false; slotMask &= ~MASK_B; if (cfg.pktOn) sendKeyB(false); }
  else if (v == "e42") {
    uint8_t body[8] = {0x42, 0x07, 0x07, 0xAA, 0xAA, 0xAA, 0, 0};
    if (cfg.pktOn) pktSendEvent(0xE0, body);
  }
  else if (v == "e3") {
    uint8_t body[8] = {0xFF, 0xFF, 0xFF, 0xAA, 0xAA, 0xAA, 0, 0};
    if (cfg.pktOn) pktSendEvent(0xE3, body);
  }
  else if (v == "sl") { cfg.slotOn = !cfg.slotOn; cfgSave(); }
  else if (v == "pk") { cfg.pktOn = !cfg.pktOn; cfgSave(); }
  else if (v == "per") {
    long p = server.arg("p").toInt();
    if (p >= 20 && p <= 1000) { cfg.slotPeriod = p; cfgSave(); }
  }
  char b2[3] = {0,0,0};
  snprintf(b2, sizeof(b2), "%02X", g_lastD4);
  char b5[3] = {0,0,0};
  snprintf(b5, sizeof(b5), "%02X", g_lastD5);
  String j = "{\"d4\":\"" + String(b2) + "\",\"d5\":\"" + String(b5) +
             "\",\"pc\":" + String(pktCount) + ",\"ec\":" + String(echoCount) +
             ",\"tc\":" + String(txCount) +
             ",\"sl\":" + String(cfg.slotOn ? 1 : 0) + ",\"pk\":" + String(cfg.pktOn ? 1 : 0) +
             ",\"per\":" + String(cfg.slotPeriod) + "}";
  server.send(200, "application/json", j);
}

void handleDump() {
  File f = SPIFFS.open(DUMP_PATH, FILE_READ);
  if (!f) { server.send(200, "text/plain", "(нет дампа)"); return; }
  server.streamFile(f, "text/csv");
  f.close();
}

// ---------- setup / loop ----------
void setup() {
  Serial.begin(115200);
  g_logbuf = (char*)malloc(LOG_MAX);
  SPIFFS.begin(true);
  cfgLoad();
  twai_general_config_t gc = TWAI_GENERAL_CONFIG_DEFAULT(GPIO_NUM_4, GPIO_NUM_5);
  twai_timing_config_t tc = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t fc = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  twai_driver_install(&gc, &tc, &fc);
  twai_start();
  xTaskCreatePinnedToCore(canTask, "can", 4096, NULL, 5, NULL, 0);
  WiFi.softAP("GrantaCC", "granta123");
  server.on("/", HTTP_GET, handleRoot);
  server.on("/cmd", HTTP_GET, handleCmd);
  server.on("/dump", HTTP_GET, handleDump);
  server.begin();
}

void loop() {
  server.handleClient();
  uint32_t now = millis();
  if (cfg.slotOn && now - lastSlotMs >= cfg.slotPeriod) {
    lastSlotMs = now;
    cruiseSendNow();
  }
}
