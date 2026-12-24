// =====================================================================
//  Круиз-контроль Lada Granta — ESP32-S3 (f6) — ТРАССОВЫЙ ТЕСТ
//  CAN-трансивер на пинах 16/17, отладочный UART убран.
//    TX 0x4A2 byte2: 0x40 SET- (доказано), 0x80 RES+, 0x08 пульс FSM,
//                    0x20 вкл/выкл, 0x01 отмена
//    RX 0x35D byte1: 0x10 круиз активен, 0x20 пульс активации
//  OTA: http://192.168.4.1/ota или http://granta.local/ota
//  Wi-Fi: точка доступа "Granta-Cruise" без пароля
// =====================================================================

#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include "driver/twai.h"

// ------------------- Настройки --------------------------------------
const char* AP_SSID = "Granta-Cruise";

#define CAN_TX_PIN    16       // TX ESP32 -> TX вход трансивера
#define CAN_RX_PIN    17       // RX ESP32 <- RX выход трансивера
#define CAN_SPEED     500000UL // 500 кбит — подтвердить по живому логу
#define PERIOD_4A2_MS 100      // период 4A2
#define ACK_WINDOW_MS 800      // окно ожидания пульса 0x20 после нажатия

const uint32_t CAN_ID_4A2 = 0x4A2;
const uint32_t CAN_ID_35D = 0x35D;

// ------------------- Состояние --------------------------------------
Preferences prefs;

bool    useCounter = true;   // byte0 — счётчик (кандидат)
uint8_t chkMode    = 0;      // byte1 — 0=нет, 1=XOR, 2=сумма (кандидат)

volatile bool cruiseActive = false;   // 35D byte1 bit 0x10
volatile bool speedSet     = false;   // 35D byte1 bit 0x40 (кандидат)
volatile uint8_t last35D[8] = {0};
bool got35D = false;

bool upHeld = false, downHeld = false;
bool pulseOnoff = false, pulseCancel = false, pulseFsm = false;

unsigned long lastCanTx = 0;
int32_t targetSpeedRaw = 0;
uint8_t canCounter4A2 = 0;

uint8_t lastSent4A2[8] = {0};
unsigned long lastCmdMs = 0, lastAckMs = 0;
bool sawAckAfterCmd = false;
const char* lastCmdName = "-";
uint8_t prevB1 = 0xFF;
bool prevCruise = false;

WebServer server(80);

// ------------------- CAN --------------------------------------------
void canInit() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN,
                                                        (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  twai_driver_install(&g, &t, &f);
  twai_start();
}

uint8_t calcChecksum4A2(const uint8_t d[8]) {
  if (chkMode == 1) {
    uint8_t x = 0;
    for (int i = 0; i < 8; i++) if (i != 1) x ^= d[i];
    return x;
  }
  if (chkMode == 2) {
    uint16_t s = 0;
    for (int i = 0; i < 8; i++) if (i != 1) s += d[i];
    return (uint8_t)s;
  }
  return 0;
}

void canSend4A2() {
  twai_message_t msg = {};
  msg.identifier = CAN_ID_4A2;
  msg.extd = 0;
  msg.data_length_code = 8;
  msg.data[2] = 0x00;
  if (upHeld)      msg.data[2] |= 0x80;
  if (downHeld)    msg.data[2] |= 0x40;   // SET- — главный бит этого теста
  if (pulseOnoff)  msg.data[2] |= 0x20;
  if (pulseCancel) msg.data[2] |= 0x01;
  if (pulseFsm)    msg.data[2] |= 0x08;
  msg.data[3] = (targetSpeedRaw >> 0) & 0xFF;
  msg.data[4] = (targetSpeedRaw >> 8) & 0xFF;
  msg.data[5] = 0x00;
  msg.data[6] = 0x00;
  msg.data[7] = 0x00;

  msg.data[0] = useCounter ? canCounter4A2++ : 0x00;
  msg.data[1] = calcChecksum4A2(msg.data);

  if (msg.data[2]) {
    for (int i = 0; i < 8; i++) lastSent4A2[i] = msg.data[i];
    lastCmdMs = millis();
    sawAckAfterCmd = false;
  }

  twai_transmit(&msg, pdMS_TO_TICKS(20));
  pulseOnoff = pulseCancel = pulseFsm = false;
}

void canPoll35D() {
  twai_message_t msg;
  while (twai_receive(&msg, 0) == ESP_OK) {
    if (msg.identifier == CAN_ID_35D) {
      for (int i = 0; i < 8; i++) last35D[i] = msg.data[i];
      got35D = true;
      bool wasActive = cruiseActive;
      cruiseActive = (msg.data[1] & 0x10) != 0;
      speedSet     = (msg.data[1] & 0x40) != 0;

      if (msg.data[1] != prevB1) prevB1 = msg.data[1];

      if (msg.data[1] & 0x20) {
        lastAckMs = millis();
        if (millis() - lastCmdMs <= ACK_WINDOW_MS) sawAckAfterCmd = true;
      }

      if (!wasActive && cruiseActive)  prevCruise = true;   // событие активации
      if (wasActive && !cruiseActive)  prevCruise = false;
    }
  }
}

// ------------------- Команды ----------------------------------------
void cmdPress(const char* c) {
  if (!strcmp(c, "UP"))   { upHeld = true;  pulseFsm = true;  lastCmdName = "RES+"; }
  if (!strcmp(c, "DOWN")) { downHeld = true; pulseFsm = true; lastCmdName = "SET-"; }
  if (!strcmp(c, "ON"))   { pulseOnoff = true;  lastCmdName = "ВКЛ/ВЫКЛ"; }
  if (!strcmp(c, "CN"))   { pulseCancel = true; lastCmdName = "ОТМЕНА"; }
}

void cmdRelease(const char* c) {
  if (!strcmp(c, "UP"))   upHeld = false;
  if (!strcmp(c, "DOWN")) downHeld = false;
}

// ------------------- Веб-пульт ---------------------------------------
const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Granta Cruise f6</title>
<style>
body{font-family:sans-serif;background:#111;color:#eee;text-align:center;padding:12px}
.st,.ack,.tx{padding:10px;border-radius:10px;margin:8px auto;max-width:280px;background:#1c1c1c;font-size:15px}
#led,#aled{display:inline-block;width:14px;height:14px;border-radius:7px;margin-right:8px;background:#333}
.ack{font-weight:bold}
button{width:90%;max-width:260px;padding:22px;margin:8px;font-size:20px;border:0;border-radius:12px;background:#2a7;color:#000}
button.big{background:#ff4400;color:#fff;font-size:26px;padding:30px}
button.sm{background:#555;color:#fff;font-size:16px;padding:14px}
button:active{background:#f80}
.set{margin:14px auto;max-width:280px;background:#1c1c1c;padding:10px;border-radius:10px;text-align:left;font-size:14px}
.set label{display:block;margin:4px 0}
select{width:100%;padding:6px;font-size:14px;border-radius:8px}
a{color:#6cf}
</style></head><body>
<h2>Тест круиза: одна кнопка</h2>
<div class="st"><span id="led"></span><span id="st">—</span></div>
<button class="big" ontouchstart="s('DOWN')" ontouchend="r('DOWN')" onmousedown="s('DOWN')" onmouseup="r('DOWN')">SET −</button>
<button class="sm" ontouchstart="s('UP')" ontouchend="r('UP')" onmousedown="s('UP')" onmouseup="r('UP')">RES +</button>
<button class="sm" onclick="t('ON')">ВКЛ / ВЫКЛ</button>

<button class="sm" onclick="t('CN')">ОТМЕНА</button>
<div class="ack"><span id="aled"></span><span id="ack">—</span></div>
<div class="tx">4A2: <span id="tx">—</span></div>
<div class="set">
  <label><input type="checkbox" id="cnt" onchange="setCfg()"> Счётчик в byte0</label>
  <label>Чексумма в byte1:
    <select id="chk" onchange="setCfg()">
      <option value="0">выкл (0x00)</option>
      <option value="1">XOR</option>
      <option value="2">сумма</option>
    </select>
  </label>
</div>
<p><a href="/ota">Прошивка (OTA)</a></p>
<script>
function c(m,b){fetch('/api/cmd',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:'c='+m+'&a='+b})}
function s(m){c(m,1)} function r(m){c(m,0)} function t(m){c(m,1)}
function setCfg(){
  fetch('/api/cfg',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},
    body:'cnt='+(document.getElementById('cnt').checked?1:0)+'&chk='+document.getElementById('chk').value});
}
async function loadCfg(){
  let j=await (await fetch('/api/status')).json();
  document.getElementById('cnt').checked=j.useCounter;
  document.getElementById('chk').value=j.chkMode;
}
loadCfg();
setInterval(async()=>{
 try{
  let j=await (await fetch('/api/status')).json();
  document.getElementById('led').style.background=j.cruise?'#0f0':'#333';
  document.getElementById('st').textContent=j.cruise?'КРУИЗ АКТИВЕН':'неактивен (35D '+j.raw+')';
  let a=document.getElementById('ack'), al=document.getElementById('aled');
  if(j.cmdAge<0){ a.textContent='—'; al.style.background='#333'; }
  else if(j.cmdAge>j.ackWin){ a.textContent='НЕТ ОТВЕТА ЭБУ (> '+j.ackWin+' мс)'; al.style.background='#c33'; }
  else if(j.ack){ a.textContent='ЭБУ ПОДТВЕРДИЛ ('+j.cmdName+')'; al.style.background='#0f0'; }
  else { a.textContent='отправлено ('+j.cmdName+'), ждём...'; al.style.background='#fa0'; }
  document.getElementById('tx').textContent=j.sent;
 }catch(e){}
},300);
</script></body></html>)HTML";

const char PAGE_OTA[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>OTA</title></head>
<body style="font-family:sans-serif;text-align:center;padding:20px">
<h2>Обновление прошивки</h2>
<form method="POST" action="/ota" enctype="multipart/form-data">
<input type="file" name="fw" accept=".bin" required><br><br>
<button type="submit" style="padding:14px 40px">Загрузить</button></form>
<p>После загрузки плата перезагрузится (~20-60 с).</p>
</body></html>)HTML";

void handleUpload() {
  HTTPUpload& up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    Serial.printf("OTA: %s\n", up.filename.c_str());
    Update.begin(UPDATE_SIZE_UNKNOWN);
  } else if (up.status == UPLOAD_FILE_WRITE) {
    Update.write(up.buf, up.currentSize);
  } else if (up.status == UPLOAD_FILE_END) {
    bool ok = Update.end(true);
    Serial.printf("OTA: %s\n", ok ? "OK" : Update.errorString());
    server.send(200, "text/plain", ok ? "OK, перезагрузка..." : Update.errorString());
    if (ok) delay(500), ESP.restart();
  } else if (up.status == UPLOAD_FILE_ABORTED) {
    Update.end();
  }
}

void webSetup() {
  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", PAGE); });
  server.on("/ota", HTTP_GET, []() { server.send_P(200, "text/html", PAGE_OTA); });
  server.on("/ota", HTTP_POST, []() { server.send(500, "text/plain", "FAIL"); }, handleUpload);
  server.on("/api/status", HTTP_GET, []() {
    char raw[6], sent[30];
    snprintf(raw, sizeof(raw), "%02X %02X", last35D[0], last35D[1]);
    snprintf(sent, sizeof(sent), "%02X %02X %02X", lastSent4A2[0], lastSent4A2[1], lastSent4A2[2]);
    long cmdAge = (lastCmdMs == 0) ? -1 : (long)(millis() - lastCmdMs);
    long ackAge = (lastAckMs == 0) ? -1 : (long)(millis() - lastAckMs);
    String j = "{\"cruise\":" + String(cruiseActive ? 1 : 0) +
               ",\"set\":" + String(speedSet ? 1 : 0) +
               ",\"raw\":\"" + raw + "\",\"sent\":\"" + sent + "\"" +
               ",\"cmdName\":\"" + lastCmdName + "\"" +
               ",\"cmdAge\":" + String(cmdAge) + ",\"ackAge\":" + String(ackAge) +
               ",\"ack\":" + String(sawAckAfterCmd ? 1 : 0) +
               ",\"ackWin\":" + String(ACK_WINDOW_MS) +
               ",\"got35D\":" + String(got35D ? 1 : 0) +
               ",\"useCounter\":" + String(useCounter ? 1 : 0) +
               ",\"chkMode\":" + String(chkMode) + "}";
    server.send(200, "application/json", j);
  });
  server.on("/api/cmd", HTTP_POST, []() {
    String c = server.arg("c"), a = server.arg("a");
    if (a == "1") cmdPress(c.c_str()); else cmdRelease(c.c_str());
    server.send(200, "text/plain", "ok");
  });
  server.on("/api/cfg", HTTP_POST, []() {
    useCounter = server.arg("cnt") == "1";
    int m = server.arg("chk").toInt();
    if (m >= 0 && m <= 2) chkMode = (uint8_t)m;
    prefs.begin("cruise", false);
    prefs.putBool("useCounter", useCounter);
    prefs.putUChar("chkMode", chkMode);
    prefs.end();
    server.send(200, "text/plain", "ok");
  });
  server.begin();
}

// ------------------- Wi-Fi ------------------------------------------
void wifiSetup() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID);
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());
  if (MDNS.begin("granta")) Serial.println("http://granta.local/ota");
}

// ------------------- Setup / Loop ------------------------------------
void setup() {
  Serial.begin(115200);          // USB-монитор, для дома; в машине не нужен
  prefs.begin("cruise", true);
  useCounter = prefs.getBool("useCounter", true);
  chkMode    = prefs.getUChar("chkMode", 0);
  prefs.end();
  canInit();
  wifiSetup();
  webSetup();
}

void loop() {
  server.handleClient();
  canPoll35D();
  unsigned long now = millis();
  if (now - lastCanTx >= PERIOD_4A2_MS) {
    lastCanTx = now;
    canSend4A2();
  }
}
