/* =====================================================================
   Lada Granta - круиз-контроль на ESP32-S3 (TWAI + Web + OTA)
   =====================================================================
   Кадры:
     TX 0x4A2 (DLC 8) - команды круиза в ЭБУ (эмуляция приборки)
     RX 0x35D (DLC 8) - статус круиза от ЭБУ (байт1: 0x10 активен,
                        0x40 скорость установлена, 0x20 пульс - гипотеза)
   Гипотетическая раскладка 4A2 (бриф, фаза 4, требует проверки живым логом):
     b0 = $249E - назначение НЕ ЗАКРЫТО (оставлено 0x00)
     b1 = $249F - счетчик кадра (+0x10, nibble вплетается - ВПИСАТЬ КАКОЙ!)
     b2 = $24A0 - биты команд: 0x10 RES+, 0x08 SET-, 0x20 пульс FSM (гипотезы)
     b3,b4 = $24A1.. - слово заданной скорости (LE); DLC теперь 8,
                  байты 5-7 = 0x00 (заполнение, раскладка НЕ ЗАКРЫТА)
   Сборка: Arduino IDE / PlatformIO, плата ESP32S3 Dev Module.
   Схема: TX(GPIO16) -> TXD SN65HVD230, RX(GPIO17) -> RXD, CANH/CANL - в шину.
   Для обкатки поставьте BUS_SILENT = true (только лог, без передачи).
   ===================================================================== */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Update.h>
#include <Preferences.h>
#include <driver/twai.h>

// ============================ НАСТРОЙКИ ============================
#define CAN_TX_PIN        GPIO_NUM_16
#define CAN_RX_PIN        GPIO_NUM_17
#define CAN_TIMING        TWAI_TIMING_CONFIG_500KBITS()   // подтвердить скорость!
#define ID_4A2            0x4A2
#define ID_35D            0x35D
#define DLC_4A2           8          // по требованию: полный кадр, байты 5-7 = 0x00
#define PERIOD_4A2_DEFAULT 100        // НЕ ЗАКРЫТО брифом: RTI 15 тиков, период тика неизвестен
#define HOLD_DEFAULT_MS   400        // сколько держим биты при нажатии кнопки
#define ECU_TIMEOUT_MS    3000       // нет 35D дольше - страховка: перестаем слать биты
#define LOG_CAP           1024

// Маски байта2 4A2 - ГИПОТЕЗЫ, уточнить живым логом (бриф: живые тесты 0x10/0x08)
#define CMD_RES           0x10   // RES+ (живой бит-тест 0x10 в хэндлере 0xC46BD2)
#define CMD_SETM          0x08   // SET- (живой бит-тест 0x08)
#define CMD_PULSE         0x20   // "пульс FSM" - гипотеза
#define CMD_BIT01         0x01   // неизвестно
#define CMD_BIT40         0x40   // неизвестно (ранние кандидаты, снять с логом)
#define CMD_BIT80         0x80   // неизвестно (соседний кадр-0x80 снимается при 4A2)

// Режим обкатки: true = TWAI слушает, ничего не шлет (без ACK контроллер зациклится на ретраях)
static const bool BUS_SILENT = false;

const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASS = "YOUR_WIFI_PASS";
const char* HOSTNAME  = "granta-cruise";
const char* AP_SSID   = "GrantaCruise";
const char* AP_PASS   = "granta2026";

// ============================ СОСТОЯНИЕ ============================
struct LogRec { uint32_t t; char dir; uint16_t id; uint8_t dlc; uint8_t d[8]; };
static LogRec s_log[LOG_CAP];
static volatile uint16_t s_logHead = 0, s_logLen = 0;
static uint32_t s_cntTx = 0, s_cntRx = 0, s_cntErr = 0;
static uint32_t s_period4a2 = PERIOD_4A2_DEFAULT;  // мс, меняется с веб-страницы, хранится в NVS
static uint32_t s_lastTxMs = 0, s_last35dMs = 0;
static uint8_t  s_last35d[8] = {0};
static uint8_t  s_last35dDlc = 0;
static uint8_t  s_counterNib = 0;
static uint8_t  s_holdMask = 0;
static uint32_t s_holdUntil = 0;
static uint16_t s_setSpeed = 0;   // сырые единицы, масштаб НЕ ЗАКРЫТ
static bool     s_wifiSta = false;
static WebServer server(80);

static void addLog(char dir, uint16_t id, uint8_t dlc, const uint8_t* d) {
  LogRec& r = s_log[s_logHead];
  r.t = millis(); r.dir = dir; r.id = id; r.dlc = dlc;
  memcpy(r.d, d, 8);
  s_logHead = (s_logHead + 1) % LOG_CAP;
  if (s_logLen < LOG_CAP) s_logLen++;
}

// ============================ CAN ============================
static bool send4A2(uint8_t cmd) {
  if (BUS_SILENT) return false;
  twai_message_t m = {};
  m.identifier = ID_4A2; m.extd = 0; m.rtr = 0; m.data_length_code = DLC_4A2;
  uint8_t d[8] = {0};
  s_counterNib = (s_counterNib + 1) & 0x0F;
  d[0] = 0x00;                    // $249E - раскладка неизвестна
  d[1] = s_counterNib;            // $249F - счетчик (какой nibble и где - ВПИСАТЬ по логу)
  d[2] = cmd;                     // $24A0 - биты команд
  d[3] = (uint8_t)(s_setSpeed & 0xFF);
  d[4] = (uint8_t)(s_setSpeed >> 8);
  memcpy(m.data, d, 8);
  esp_err_t e = twai_transmit(&m, pdMS_TO_TICKS(20));
  if (e != ESP_OK) { s_cntErr++; return false; }
  s_cntTx++;
  addLog('T', ID_4A2, DLC_4A2, d);
  return true;
}

static void pollCan() {
  twai_message_t rx;
  while (twai_receive(&rx, 0) == ESP_OK) {
    s_cntRx++;
    if (rx.identifier == ID_35D) {
      memcpy(s_last35d, rx.data, 8);
      s_last35dDlc = rx.data_length_code;
      s_last35dMs = millis();
    }
    if (rx.identifier == ID_4A2 || rx.identifier == ID_35D) {
      addLog('R', rx.identifier, rx.data_length_code, rx.data);
    }
  }
}

static bool ecuAlive() {
  return s_last35dMs != 0 && (millis() - s_last35dMs) < ECU_TIMEOUT_MS;
}

static bool canInit() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN,
      BUS_SILENT ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL);
  twai_timing_config_t t = CAN_TIMING;
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) != ESP_OK) return false;
  return twai_start() == ESP_OK;
}

// ============================ КОМАНДЫ ============================
static void pressCmd(uint8_t mask, uint32_t ms) {
  s_holdMask = mask;
  s_holdUntil = millis() + (ms ? ms : HOLD_DEFAULT_MS);
  send4A2(mask); // мгновенный кадр с битами, дальше держим по периодам
}

static uint8_t currentCmd() {
  if (s_holdMask && millis() < s_holdUntil) return s_holdMask;
  s_holdMask = 0;
  return 0x00; // нулевой кадр - клампы/биты сняты; формат "отпуска" уточнить логом
}

// ============================ OTA ============================
static void handleOtaUpload() {
  HTTPUpload& up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    Update.begin(UPDATE_SIZE_UNKNOWN);
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (Update.write(up.buf, up.currentSize) != up.currentSize) s_cntErr++;
  } else if (up.status == UPLOAD_FILE_END) {
    if (Update.end(true)) ESP.restart();
  }
}

// ============================ ВЕБ ============================
static const char PAGE_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Granta Cruise</title><style>
body{font-family:system-ui,sans-serif;background:#111;color:#ddd;margin:16px}
button{background:#2a5f8f;color:#fff;border:0;border-radius:8px;padding:14px 18px;font-size:16px;margin:4px}
button:active{background:#8f2a2a}
table{border-collapse:collapse;width:100%;font-family:monospace;font-size:12px}
td,th{border:1px solid #333;padding:2px 6px;text-align:left}
#st{font-family:monospace;white-space:pre-wrap}
input[type=file]{color:#ddd} .b2{background:#555} .b3{background:#7a3}
a.btn{display:inline-block;background:#3a7;color:#111;border:0;border-radius:8px;padding:14px 18px;font-size:16px;margin:4px;text-decoration:none;font-weight:bold}
</style></head><body>
<h2>Granta Cruise - 4A2/35D</h2>
<div id="st"></div>
<p>
<button onclick="cmd('res')">RES+</button>
<button onclick="cmd('setm')">SET-</button>
<button onclick="cmd('pulse')">Пульс</button>
<button class="b2" onclick="cmd('off')">Отпустить</button>
</p>
<p>
<button class="b3" onclick="spd(5)">Скорость +5</button>
<button class="b3" onclick="spd(-5)">Скорость -5</button>
<button class="b2" onclick="spd(0)">Сброс скорости</button>
</p>
<p>
Период 4A2, мс: <input id="per" type="number" min="10" max="5000" step="1" style="width:90px;background:#222;color:#ddd;border:1px solid #444;padding:6px">
<button onclick="savePer()">Применить период</button>
</p>
<h3>Журнал кадров (последние 60) <a class="btn" href="/log">Скачать журнал (CSV)</a></h3>
<table id="log"><thead><tr><th>время,мс</th><th>напр</th><th>ID</th><th>DLC</th><th>данные</th></tr></thead><tbody></tbody></table>
<h3>Прошивка по воздуху (OTA)</h3>
<form method="POST" action="/update" enctype="multipart/form-data">
<input type="file" name="firmware" accept=".bin">
<button type="submit">Залить и перезапустить</button>
</form>
<button class="b2" onclick="cmd('reboot')">Перезагрузка</button>
<script>
function cmd(c){fetch('/cmd?c='+c);}
function spd(v){fetch('/cmd?c=spd&v='+v);}
function savePer(){fetch('/cfg?p='+document.getElementById('per').value).then(()=>refresh());}
async function refresh(){
 try{
  let s=await(await fetch('/api/status')).json();
  document.getElementById('st').textContent=
   'wifi: '+(s.sta?'AP: '+s.ap+' | RSSI '+s.rssi+' dBm':'AP: '+s.ap)+
   '\nTX 4A2: '+s.tx+'   RX всего: '+s.rx+'   ошибки: '+s.err+
   '\nЭБУ (35D) живой: '+(s.ecu?'да':'НЕТ')+
   '\nПоследний 35D: '+s.last35d+
   '\nФлаги 35D: активен='+(s.f&0x10?'ДА':'нет')+' скорость уст.='+(s.f&0x40?'ДА':'нет')+' пульс='+(s.f&0x20?'ДА':'нет')+
   '\nЗаданная скорость (raw): '+s.speed+'\nПериод 4A2: '+s.per+' мс';
  let pe=document.getElementById('per'); if(document.activeElement!==pe) pe.value=s.per;
 }catch(e){}
}
async function refreshLog(){
 try{
  let rows=await(await fetch('/api/log?n=60')).json();
  let tb=document.querySelector('#log tbody');tb.innerHTML='';
  for(let r of rows){
   let hex=[...r.d.slice(0,r.dlc)].map(x=>x.toString(16).padStart(2,'0')).join(' ');
   tb.innerHTML+='<tr><td>'+r.t+'</td><td>'+(r.dir=='T'?'TX':'RX')+'</td><td>'+r.id.toString(16)+
    '</td><td>'+r.dlc+'</td><td>'+hex+'</td></tr>';
  }
 }catch(e){}
}
setInterval(refresh,1000);setInterval(refreshLog,1500);refresh();refreshLog();
</script></body></html>
)rawliteral";

static void handleCmd() {
  String c = server.arg("c");
  if (c == "res")    pressCmd(CMD_RES, HOLD_DEFAULT_MS);
  else if (c == "setm")  pressCmd(CMD_SETM, HOLD_DEFAULT_MS);
  else if (c == "pulse") pressCmd(CMD_PULSE, HOLD_DEFAULT_MS);
  else if (c == "off")   { s_holdMask = 0; s_holdUntil = 0; send4A2(0x00); }
  else if (c == "spd") {
    int v = server.arg("v").toInt();
    s_setSpeed = (v == 0) ? 0 : (uint16_t)max(0, (int)s_setSpeed + v);
  }
  else if (c == "reboot") { delay(200); ESP.restart(); }
  server.send(200, "text/plain", "ok");
}

static void handleStatus() {
  char j[400];
  uint8_t f = (s_last35dDlc > 1) ? s_last35d[1] : 0;
  char hex[32];
  int n = 0;
  for (int i = 0; i < s_last35dDlc && i < 8; i++) n += snprintf(hex + n, sizeof(hex) - n, "%02x ", s_last35d[i]);
  snprintf(j, sizeof(j),
    "{\"tx\":%u,\"rx\":%u,\"err\":%u,\"sta\":%d,\"ap\":\"%s\",\"rssi\":%d,"
    "\"ecu\":%d,\"last35d\":\"%s\",\"f\":%u,\"speed\":%u,\"per\":%u}",
    s_cntTx, s_cntRx, s_cntErr, s_wifiSta ? 1 : 0, s_wifiSta ? WIFI_SSID : AP_SSID,
    s_wifiSta ? WiFi.RSSI() : 0, ecuAlive() ? 1 : 0, hex, f, s_setSpeed, s_period4a2);
  server.send(200, "application/json", j);
}

static void handleLog() {
  int want = server.arg("n").toInt(); if (want < 1 || want > LOG_CAP) want = 60;
  String out = "[";
  uint16_t idx = s_logHead, total = s_logLen;
  for (int i = 0; i < want && i < total; i++) {
    idx = (idx + LOG_CAP - 1) % LOG_CAP;
    LogRec& r = s_log[idx];
    out += (i ? "," : "");
    out += "{\"t\":" + String(r.t) + ",\"dir\":\"" + String(r.dir) + "\",\"id\":" +
           String(r.id) + ",\"dlc\":" + String(r.dlc) + ",\"d\":[";
    for (int k = 0; k < 8; k++) out += (k ? "," : "") + String(r.d[k]);
    out += "]}";
  }
  out += "]";
  server.send(200, "application/json", out);
}

static void handleCfg() {
  int p = server.arg("p").toInt();
  if (p < 10 || p > 5000) { server.send(400, "text/plain", "диапазон 10..5000"); return; }
  s_period4a2 = (uint32_t)p;
  Preferences prefs;
  prefs.begin("cruise", false);
  prefs.putUInt("p4a2", s_period4a2);
  prefs.end();
  server.send(200, "text/plain", "ok");
}

// Скачивание всего журнала CSV-файлом: ';' + BOM, открывается в Excel
static void handleLogDownload() {
  String out = "\xEF\xBB\xBFвремя_мс;направление;ID_hex;DLC;d0;d1;d2;d3;d4;d5;d6;d7\n";
  uint16_t start = (s_logLen < LOG_CAP) ? 0 : s_logHead;   // старые первыми
  for (uint16_t i = 0; i < s_logLen; i++) {
    LogRec& r = s_log[(start + i) % LOG_CAP];
    out += String(r.t) + ";" + (r.dir == 'T' ? "TX" : "RX") + ";" +
           String(r.id, HEX) + ";" + String(r.dlc);
    for (int k = 0; k < 8; k++) out += ";" + String(r.d[k]);
    out += "\n";
  }
  server.sendHeader("Content-Disposition", "attachment; filename=can_log.csv");
  server.send(200, "text/csv; charset=utf-8", out);
}

static void handleUpdate() {
  server.sendHeader("Connection", "close");
  if (!Update.hasError() && Update.end(true)) server.send(200, "text/plain", "OK, перезапуск...");
  else server.send(500, "text/plain", "FAIL");
  delay(300); ESP.restart();
}

static void setupWeb() {
  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", PAGE_HTML); });
  server.on("/cmd", HTTP_GET, handleCmd);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/log", HTTP_GET, handleLog);
  server.on("/log", HTTP_GET, handleLogDownload);
  server.on("/cfg", HTTP_GET, handleCfg);
  server.on("/update", HTTP_POST, handleUpdate, handleOtaUpload);
  server.begin();
}

static void setupWifi() {
  WiFi.mode(WIFI_AP_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) delay(200);
  s_wifiSta = (WiFi.status() == WL_CONNECTED);
  WiFi.softAP(AP_SSID, AP_PASS);
  if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);
}

void setup() {
  Serial.begin(115200);
  {
    Preferences prefs;
    prefs.begin("cruise", true);
    s_period4a2 = prefs.getUInt("p4a2", PERIOD_4A2_DEFAULT);
    if (s_period4a2 < 10 || s_period4a2 > 5000) s_period4a2 = PERIOD_4A2_DEFAULT;
    prefs.end();
  }
  canInit();
  setupWifi();
  setupWeb();
  addLog('T', 0, 0, s_last35d); // стартовая метка в журнал
}

void loop() {
  pollCan();
  uint32_t now = millis();
  if (!BUS_SILENT && now - s_lastTxMs >= s_period4a2) {
    s_lastTxMs = now;
    uint8_t cmd = ecuAlive() ? currentCmd() : 0x00; // страховка: без 35D биты не держим
    send4A2(cmd);
  }
  server.handleClient();
}
