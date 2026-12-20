/*
  ============================================================
  Lada Granta cruise control emulator — v2.10 rev2
  ESP32 (S3) · TWAI (driver/twai.h) · формат A · пакет DLL
  ------------------------------------------------------------
  - Слот 4A2 каждые cfg.period мс, маска клавиш в d1 как УРОВЕНЬ
    (A = 0x01, B = 0x04), держится между нажатием и отпусканием.
  - Пакет кнопки: 16 байтов двумя кадрами 4A2 с паузой 500 мкс,
    тела из дампа DLL (CRC в телах уже посчитаны дампом).
  - Один пакет на действие, ретрай убран.
  - Клавиша A: 0A 06 FF (наж) / 0A 00 00 (отп)
  - Клавиша B: 0D 06 FF (наж) / 0D 00 00 (отп)
  - Кадр-заголовок пакета: 00 00 00 00 07 E0 05 2F
  - Панель читает 0x35D: d4 (0x80 ON-жёлтый, 0x40 SL,
    0x01/0x02 FIX-зелёный — гипотеза) и d5, весь байт в hex.
  - Эхо-фильтр: собственные TX 4A2 не считаются приёмом.
  - ОЗУ-лог (1000 кадров) -> SPIFFS при заполнении, /dump для выгрузки.
  - Все прототипы объявлены до использования (CI/arduino-cli 4.0.0).
  ============================================================
*/

#include <WiFi.h>
#include <WebServer.h>
#include <SPIFFS.h>
#include "driver/twai.h"

// ------------------- пины (правь под свою схему) -------------------
#define CAN_TX_PIN  GPIO_NUM_5
#define CAN_RX_PIN  GPIO_NUM_4

// ------------------- константы шины -------------------
#define CRUISE_ID   0x4A2   // наш TX: кнопки + слот
#define STATUS_ID   0x35D   // ЭБУ: состояние ламп
#define SPEED_ID    0x555   // ЭБУ: скорость при фиксации

#define MASK_A      0x01    // слот: клавиша A (CC)
#define MASK_B      0x04    // слот: клавиша B (SL)

// ------------------- прототипы (ВСЕ, до кода) -------------------
bool    canSend(uint16_t id, const uint8_t *d, uint8_t dlc);
bool    isEcho(const uint8_t *d);
void    canInit();
void    pktSendFrames(const uint8_t *body);
void    pktSendEvent(uint8_t key, bool press);
void    pktSendRaw42(uint8_t val);
void    pktSendE3();
void    slotSend();
void    tickSlot();
void    pumpCan();
void    logFrame(char dir, uint16_t id, const uint8_t *d, uint8_t dlc);
void    logFlush(bool force);
void    cfgLoad();
void    cfgSave();
void    netStart();
void    handleRoot();
void    handleApi();
void    handleDump();
String  jsonStatus();

// ------------------- страница (объявлена ДО handleRoot) -------------------
static const char PAGE_HTML[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Granta CC 2.10</title><style>
body{background:#111;color:#ddd;font-family:monospace;margin:16px}
h2{color:#9cf;margin:12px 0 6px}
button{display:block;width:100%;margin:4px 0;padding:12px;font-size:17px;border-radius:8px;
border:1px solid #555;background:#222;color:#eee}
button:active{background:#4a4}
.bA{border-color:#e80}.bB{border-color:#08f}
.row{display:flex;gap:6px}.row button{flex:1}
input[type=number]{width:90px;background:#222;color:#eee;border:1px solid #555;padding:8px}
.tg{display:flex;justify-content:space-between;align-items:center;margin:6px 0}
.tg button{width:auto;padding:10px 18px}
.ok{color:#7f7}.off{color:#f88}
.box{border:1px solid #444;border-radius:8px;padding:10px;margin:8px 0}
.lamp{display:inline-block;width:16px;height:16px;border-radius:50%;border:1px solid #666;margin-right:4px;vertical-align:middle}
.lOn{background:#fa0}.lOff{background:#333}
small{color:#888}
</style></head><body>
<h2>Granta CC 2.10</h2>
<div class="box">
<span class="lamp" id="lON"></span>ON жёлтая (d4=0x80) &nbsp;
<span class="lamp" id="lSL"></span>SL (d4=0x40) &nbsp;
<span class="lamp" id="lFX"></span>FIX зелёная (d4 0x01/0x02)<br>
<small>d4=<span id="d4">--</span> d5=<span id="d5">--</span> 555=<span id="c555">-</span></small><br>
<small>пакетов: <span id="pk">0</span>, эхо: <span id="ec">0</span>, период слота: <span id="per">100</span> мс</small>
</div>
<h2>Клавиша A (CC?)</h2>
<div class="row"><button class="bA" onclick="cmd('ap')">НАЖАТЬ</button><button onclick="cmd('ar')">ОТПУСТИТЬ</button></div>
<h2>Клавиша B (SL?)</h2>
<div class="row"><button class="bB" onclick="cmd('bp')">НАЖАТЬ</button><button onclick="cmd('br')">ОТПУСТИТЬ</button></div>
<h2>Тестовые кадры</h2>
<div class="row"><button onclick="cmd('e3')">E3</button>
<button onclick="cmd('r42')">42 07 xx</button>
<input type="number" id="v42" value="7" min="0" max="255" style="width:70px"></div>
<h2>Настройки</h2>
<div class="tg"><span>Слот</span><button id="tSlot" onclick="cmd('slot')">?</button></div>
<div class="tg"><span>Пакет DLL</span><button id="tPkt" onclick="cmd('pkt')">?</button></div>
<div class="tg"><span>Период слота, мс</span><input type="number" id="perIn" value="100" onchange="cmd('per')"></div>
<div class="tg"><span>Лог (CSV)</span><a href="/dump"><button style="width:auto;padding:10px 18px">Скачать</button></a></div>
<script>
async function cmd(c){
 let u='/api?c='+c;
 if(c=='r42'){u+='&v='+document.getElementById('v42').value;}
 if(c=='per'){u+='&v='+document.getElementById('perIn').value;}
 await fetch(u);poll();
}
async function poll(){
 try{let r=await(await fetch('/api')).json();
  document.getElementById('d4').textContent=r.d4;
  document.getElementById('d5').textContent=r.d5;
  document.getElementById('c555').textContent=r.s555;
  document.getElementById('pk').textContent=r.pk;
  document.getElementById('ec').textContent=r.ec;
  document.getElementById('per').textContent=r.per;
  document.getElementById('perIn').value=r.per;
  set('lON',r.on);set('lSL',r.sl);set('lFX',r.fx);
  tog('tSlot',r.slot);tog('tPkt',r.pkt);
 }catch(e){}
}
function set(id,v){document.getElementById(id).className='lamp '+(v?'lOn':'lOff');}
function tog(id,v){let e=document.getElementById(id);
 e.textContent=v?'ВКЛ':'ВЫКЛ';e.className=v?'ok':'off';}
poll();setInterval(poll,1000);
</script></body></html>)HTML";

// ------------------- конфиг -------------------
struct Cfg {
  uint8_t slotOn;
  uint8_t pktOn;
  uint32_t period;
  char ssid[33];
  char pass[65];
};
Cfg cfg = { 1, 1, 100, "", "" };

// ------------------- состояние -------------------
WebServer server(80);

uint8_t  slotMask   = 0;      // текущий уровень клавиш в слоте
bool     g_seen555  = false;
uint16_t g_lastD4   = 0;      // d4 кадра 0x35D
uint16_t g_lastD5   = 0;      // d5 кадра 0x35D
uint32_t g_pktCnt   = 0;      // отправлено пакетов
uint32_t g_echoCnt  = 0;      // пойманных эхо
uint32_t g_rx555    = 0;      // кадров 0x555

// эхо-фильтр: последние TX 4A2
struct EchoRec { uint32_t t; uint8_t d[8]; bool used; };
EchoRec echoBuf[6];
uint8_t echoIdx = 0;

// ОЗУ-лог: 1000 кадров
struct LogRec { uint32_t t; uint8_t dir; uint8_t dlc; uint16_t id; uint8_t d[8]; };
LogRec logBuf[1000];
uint16_t logHead = 0;
uint16_t logCnt  = 0;

const uint8_t PKT_F1[8]   = {0x00,0x00,0x00,0x00,0x07,0xE0,0x05,0x2F};
const uint8_t BODY_A_P[8] = {0x00,0x0A,0x06,0xFF,0xAA,0xAA,0xFC,0x82};
const uint8_t BODY_A_R[8] = {0x00,0x0A,0x00,0x00,0xAA,0xAA,0xFD,0x87};
const uint8_t BODY_B_P[8] = {0x00,0x0D,0x06,0xFF,0xAA,0xAA,0xFC,0x7F};
const uint8_t BODY_B_R[8] = {0x00,0x0D,0x00,0x00,0xAA,0xAA,0xFD,0x84};

// ================= CAN =================
void canInit() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) == ESP_OK) {
    twai_start();
    Serial.println("[CAN] TWAI started, 500 kbps");
  } else {
    Serial.println("[CAN] TWAI install FAILED");
  }
}

bool canSend(uint16_t id, const uint8_t *d, uint8_t dlc) {
  twai_message_t m;
  m.identifier = id;
  m.extd = 0;
  m.rtr = 0;
  m.data_length_code = dlc;
  for (uint8_t i = 0; i < dlc; i++) m.data[i] = d[i];
  esp_err_t err = twai_transmit(&m, pdMS_TO_TICKS(20));
  if (err != ESP_OK) return false;
  EchoRec *r = &echoBuf[echoIdx];
  r->t = millis();
  r->used = true;
  memcpy(r->d, d, 8);
  echoIdx = (echoIdx + 1) % 6;
  logFrame('T', id, d, dlc);
  return true;
}

bool isEcho(const uint8_t *d) {
  uint32_t now = millis();
  for (uint8_t i = 0; i < 6; i++) {
    EchoRec *r = &echoBuf[i];
    if (r->used && (now - r->t) < 120 && memcmp(r->d, d, 8) == 0) return true;
  }
  return false;
}

void pumpCan() {
  twai_message_t m;
  while (twai_read(&m, 0) == ESP_OK) {
    if (m.extd) continue;
    if (m.identifier == STATUS_ID) {
      if (m.data_length_code > 4) g_lastD4 = m.data[4];
      if (m.data_length_code > 5) g_lastD5 = m.data[5];
      logFrame('R', m.identifier, m.data, m.data_length_code);
    } else if (m.identifier == SPEED_ID) {
      g_seen555 = true;
      g_rx555++;
      logFrame('R', m.identifier, m.data, m.data_length_code);
    } else if (m.identifier == CRUISE_ID) {
      if (isEcho(m.data)) { g_echoCnt++; continue; }   // своё эхо — мимо
      logFrame('R', m.identifier, m.data, m.data_length_code);
    } else {
      logFrame('R', m.identifier, m.data, m.data_length_code);
    }
  }
}

// ================= пакеты DLL =================
// пакет = кадр-заголовок + 500 мкс + тело; один пакет на действие
void pktSendFrames(const uint8_t *body) {
  if (!cfg.pktOn) return;
  canSend(CRUISE_ID, PKT_F1, 8);
  delayMicroseconds(500);
  canSend(CRUISE_ID, body, 8);
  g_pktCnt++;
}

void pktSendEvent(uint8_t key, bool press) {
  const uint8_t *body;
  if (key == 'A') {
    body = press ? BODY_A_P : BODY_A_R;
    if (press) slotMask |= MASK_A; else slotMask &= ~MASK_A;
  } else {
    body = press ? BODY_B_P : BODY_B_R;
    if (press) slotMask |= MASK_B; else slotMask &= ~MASK_B;
  }
  pktSendFrames(body);
}

void pktSendRaw42(uint8_t val) {
  // тело 42 07 xx: CRC по формуле 0x10000 - сумма (проверится выездом)
  uint16_t sum = 0x42 + 0x07 + val;
  uint16_t crc = (uint16_t)(0x10000 - sum);
  uint8_t body[8] = {0x00, 0x42, 0x07, val, 0xAA, 0xAA,
                     (uint8_t)(crc >> 8), (uint8_t)(crc & 0xFF)};
  pktSendFrames(body);
}

void pktSendE3() {
  // тело E3 FF FF FF — из дампа; CRC уточним по логу выезда
  uint8_t body[8] = {0x00, 0xE3, 0xFF, 0xFF, 0xFF, 0xAA, 0xAA, 0x00};
  pktSendFrames(body);
}

// ================= слот =================
void slotSend() {
  uint8_t d[8] = {0x00, slotMask, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  canSend(CRUISE_ID, d, 8);
}

uint32_t lastSlotMs = 0;
void tickSlot() {
  if (!cfg.slotOn) return;
  if (millis() - lastSlotMs >= cfg.period) {
    lastSlotMs = millis();
    slotSend();
  }
}

// ================= лог =================
void logFrame(char dir, uint16_t id, const uint8_t *d, uint8_t dlc) {
  LogRec *r = &logBuf[logHead];
  r->t = millis();
  r->dir = (dir == 'T') ? 1 : 0;
  r->dlc = dlc;
  r->id = id;
  memcpy(r->d, d, 8);
  logHead = (logHead + 1) % 1000;
  if (logCnt < 1000) logCnt++;
  if (logCnt == 1000) logFlush(false);   // буфер полон — пишем на SPIFFS
}

void logFlush(bool force) {
  if (logCnt == 0) return;
  if (!force && logCnt < 1000) return;
  File f;
  const char *name = "/log.csv";
  if (SPIFFS.exists(name)) {
    f = SPIFFS.open(name, FILE_APPEND);
  } else {
    f = SPIFFS.open(name, FILE_WRITE);
  }
  if (!f) { logCnt = 0; return; }
  uint16_t start = (logCnt == 1000) ? logHead : 0;
  for (uint16_t n = 0; n < logCnt; n++) {
    LogRec *r = &logBuf[(start + n) % 1000];
    f.printf("%lu,%c,%X,%d,", (unsigned long)r->t, r->dir ? 'T' : 'R', r->id, r->dlc);
    for (uint8_t i = 0; i < r->dlc; i++) f.printf("%02X", r->d[i]);
    f.println();
  }
  f.close();
  logCnt = 0;
  logHead = 0;
}

// ================= конфиг =================
void cfgLoad() {
  if (!SPIFFS.exists("/cfg.txt")) return;
  File f = SPIFFS.open("/cfg.txt", "r");
  if (!f) return;
  String s = f.readString();
  f.close();
  unsigned a = 0, b = 0;
  unsigned long p = 100;
  char ssid[33] = "", pass[65] = "";
  if (sscanf(s.c_str(), "%u %u %lu %32s %64s", &a, &b, &p, ssid, pass) >= 3) {
    cfg.slotOn = a ? 1 : 0;
    cfg.pktOn  = b ? 1 : 0;
    cfg.period = (p >= 20 && p <= 5000) ? (uint32_t)p : 100;
    strncpy(cfg.ssid, ssid, 32); cfg.ssid[32] = 0;
    strncpy(cfg.pass, pass, 64); cfg.pass[64] = 0;
  }
}

void cfgSave() {
  File f = SPIFFS.open("/cfg.txt", "w");
  if (!f) return;
  f.printf("%u %u %lu %s %s", cfg.slotOn, cfg.pktOn,
           (unsigned long)cfg.period, cfg.ssid, cfg.pass);
  f.close();
}

// ================= веб =================
void handleRoot() {
  String p = PAGE_HTML;
  server.send(200, "text/html", p);
}

String jsonStatus() {
  String s = "{";
  s += "\"d4\":\"0x" + String(g_lastD4, HEX) + "\"";
  s += ",\"d5\":\"0x" + String(g_lastD5, HEX) + "\"";
  s += ",\"s555\":" + String(g_rx555);
  s += ",\"pk\":" + String(g_pktCnt);
  s += ",\"ec\":" + String(g_echoCnt);
  s += ",\"slot\":" + String(cfg.slotOn);
  s += ",\"pkt\":" + String(cfg.pktOn);
  s += ",\"per\":" + String(cfg.period);
  s += ",\"on\":" + String((g_lastD4 & 0x80) ? 1 : 0);
  s += ",\"sl\":" + String((g_lastD4 & 0x40) ? 1 : 0);
  s += ",\"fx\":" + String((g_lastD4 & 0x03) ? 1 : 0);
  s += "}";
  return s;
}

void handleApi() {
  if (server.hasArg("c")) {
    String c = server.arg("c");
    if (c == "ap") pktSendEvent('A', true);
    else if (c == "ar") pktSendEvent('A', false);
    else if (c == "bp") pktSendEvent('B', true);
    else if (c == "br") pktSendEvent('B', false);
    else if (c == "e3") pktSendE3();
    else if (c == "r42") pktSendRaw42((uint8_t)server.arg("v").toInt());
    else if (c == "slot") { cfg.slotOn ^= 1; cfgSave(); }
    else if (c == "pkt")  { cfg.pktOn  ^= 1; cfgSave(); }
    else if (c == "per") {
      uint32_t p = server.arg("v").toInt();
      if (p >= 20 && p <= 5000) { cfg.period = p; cfgSave(); }
    }
  }
  server.send(200, "application/json", jsonStatus());
}

void handleDump() {
  server.sendHeader("Content-Disposition", "attachment; filename=granta_log.csv");
  if (!SPIFFS.exists("/log.csv")) {
    server.send(200, "text/csv", "empty");
    return;
  }
  File f = SPIFFS.open("/log.csv", "r");
  server.streamFile(f, "text/csv");
  f.close();
}

// ================= WiFi =================
void netStart() {
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP("GrantaCC", "12345678");
  if (strlen(cfg.ssid) > 0) {
    WiFi.begin(cfg.ssid, cfg.pass);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 6000) delay(200);
  }
  Serial.print("[NET] AP: GrantaCC / http://");
  Serial.println(WiFi.softAPIP());
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[NET] STA: http://");
    Serial.println(WiFi.localIP());
  }
}

// ================= setup / loop =================
void setup() {
  Serial.begin(115200);
  delay(300);
  if (!SPIFFS.begin(true)) Serial.println("[FS] SPIFFS fail");
  cfgLoad();
  canInit();
  netStart();
  server.on("/", handleRoot);
  server.on("/api", handleApi);
  server.on("/dump", handleDump);
  server.begin();
  Serial.println("[CC] 2.10 rev2 ready");
}

void loop() {
  pumpCan();
  tickSlot();
  server.handleClient();
  logFlush(false);
}
