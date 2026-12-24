/* =====================================================================
   Lada Granta - круиз-контроль на ESP32-S3 (TWAI + Web + OTA)
   =====================================================================
   Кадры:
     TX 0x4A2 (DLC 8) - команды круиза в ЭБУ (эмуляция приборки)
     RX 0x35D (DLC 8) - статус круиза от ЭБУ (по живому логу 2026-12-24):
          флаги - в байте 4 (кандидаты 0x80 / 0x40 / 0x10-бурсты),
          счетчик кадра - в байте 6 (шаг +0x10, цикл 16 кадров, 1.6 с).
          Байт 1 в живом логе всегда 0 - прежняя гипотеза снята.
   Гипотетическая раскладка 4A2 (бриф, фаза 4; требует проверки логом):
     b0 = $249E - назначение НЕ ЗАКРЫТО (оставлено 0x00)
     b1 = $249F - счетчик кадра, шаг +0x10 (подтверждено в 35D d6)
     b2 = $24A0 - биты команд: 0x10 RES+, 0x08 SET-, 0x20 пульс FSM (гипотезы)
     b3..b4     - заданная скорость, младший байт первым (масштаб НЕ ЗАКРЫТ)
     b5..b7     - 0x00 (не заполнялись)
   Сборка: Arduino IDE / PlatformIO, плата ESP32S3 Dev Module, ядро esp32 3.x.
   Схема: TX(GPIO16) -> TXD SN65HVD230, RX(GPIO17) -> RXD, CANH/CANL - в шину.
   BUS_SILENT = true включает режим прослушки (только лог, без передачи).
   Период 4A2 меняется с веб-страницы (10..5000 мс) и хранится в NVS.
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
#define DLC_4A2           8          // кадр шлется полными 8 байтами
#define PERIOD_4A2_DEF    100        // стартовое значение; менять с веб-страницы
#define PERIOD_4A2_MIN    10
#define PERIOD_4A2_MAX    5000
#define HOLD_DEFAULT_MS   400        // сколько держим биты при нажатии кнопки
#define PULSE_MS          100        // длительность одиночного импульса FSM
#define ECU_TIMEOUT_MS    3000       // нет 35D дольше - страховка: биты снимаем
#define LOG_CAP           1024

// Маски байта2 4A2 - ГИПОТЕЗЫ, уточнить живым логом (бриф: живые тесты 0x10/0x08)
#define CMD_RES           0x10   // RES+ (живой бит-тест 0x10 в хэндлере 0xC46BD2)
#define CMD_SETM          0x08   // SET- (живой бит-тест 0x08)
#define CMD_PULSE         0x20   // "пульс FSM" - гипотеза

// Режим обкатки: true = TWAI слушает, ничего не шлет (без ACK контроллер
// зациклится на ретраях). Дефолт false - передача включена.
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
static uint32_t s_lastTxMs = 0, s_last35dMs = 0;
static uint8_t  s_last35d[8] = {0};
static uint8_t  s_last35dDlc = 0;
static uint32_t s_cnt35d = 0;          // принято кадров 35D
static uint8_t  s_cnt35Last = 0;       // последний счетчик d6
static bool     s_cnt35Init = false;
static uint32_t s_cnt35Skip = 0;       // сбои последовательности счетчика
static uint8_t  s_counter4A2 = 0;      // наш счетчик b1, шаг +0x10
static uint8_t  s_holdMask = 0;
static uint32_t s_holdUntil = 0;
static uint16_t s_setSpeed = 0;        // сырые единицы, масштаб НЕ ЗАКРЫТ
static uint16_t s_period4A2 = PERIOD_4A2_DEF;
static bool     s_wifiSta = false;
static Preferences prefs;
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
  uint8_t d[8] = {0};               // b5..b7 остаются нулями
  s_counter4A2 = (uint8_t)((s_counter4A2 + 0x10) & 0xF0);  // шаг +0x10, мл. ниббл = 0
  d[0] = 0x00;                      // $249E - раскладка неизвестна
  d[1] = s_counter4A2;              // $249F - счетчик
  d[2] = cmd;                       // $24A0 - биты команд
  d[3] = (uint8_t)(s_setSpeed & 0xFF);
  d[4] = (uint8_t)((s_setSpeed >> 8) & 0xFF);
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
      s_cnt35d++;
      if (rx.data_length_code > 6) {
        uint8_t c = rx.data[6] & 0xF0;
        if (s_cnt35Init && c != (uint8_t)((s_cnt35Last + 0x10) & 0xF0)) s_cnt35Skip++;
        s_cnt35Last = c;
        s_cnt35Init = true;
      }
    }
    if (rx.identifier == ID_4A2 || rx.identifier == ID_35D) {
      addLog('R', rx.identifier, rx.data_length_code, rx.data);
    }
  }
}

static bool ecuAlive() {
  return s_last35dMs != 0 && (millis() - s_last35dMs) < ECU_TIMEOUT_MS;
}

static bool busAck() {
  twai_status_info_t st;
  if (twai_get_status_info(&st) != ESP_OK) return false;
  return (st.state == TWAI_STATE_RUNNING) && (st.tx_error_counter < 128);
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
  return 0x00; // нулевой кадр - биты сняты; формат "отпуска" уточнить логом
}

// ============================ OTA ============================
static void handleOtaUpload() {
  HTTPUpload& up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    Update.begin(UPDATE_SIZE_UNKNOWN);
    Update.onProgress([](size_t p, size_t t) {
      Serial.printf("OTA: %u/%u\n", (unsigned)p, (unsigned)t);
    });
    Serial.printf("OTA: старт %s\n", up.filename.c_str());
  } else if (up.status == UPLOAD_FILE_WRITE) {
    size_t w = Update.write(up.buf, up.currentSize);
    if (w != up.currentSize) { Serial.println("OTA: ошибка записи"); s_cntErr++; }
  } else if (up.status == UPLOAD_FILE_END) {
    if (Update.end(true)) { Serial.println("OTA: OK, перезапуск"); ESP.restart(); }
    else Serial.printf("OTA: ошибка завершения, код %u\n", Update.getError());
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
input[type=file]{color:#ddd} input[type=number]{background:#222;color:#ddd;border:1px solid #444;padding:6px;width:90px}
.b2{background:#555} .b3{background:#7a3} .dl{color:#8c8;cursor:pointer;text-decoration:underline}
#oprog{font-family:monospace;margin-top:6px;color:#9c6}
</style></head><body>
<h2>Granta Cruise - 4A2/35D</h2>
<div id="st"></div>
<p>
<button onclick="cmd('res')">RES+</button>
<button onclick="cmd('setm')">SET-</button>
<button onclick="cmd('pulse')">Пульс FSM</button>
<button class="b2" onclick="cmd('off')">Отпустить</button>
</p>
<p>
<button class="b3" onclick="spd(5)">Скорость +5</button>
<button class="b3" onclick="spd(-5)">Скорость -5</button>
<button class="b2" onclick="spd(0)">Сброс скорости</button>
</p>
<p>Период 4A2, мс: <input id="per" type="number" min="10" max="5000" value="100">
<button onclick="setPer()">Применить</button></p>
<h3>Журнал 4A2 (последние 60) <span class="dl" onclick="dlCsv()">Скачать журнал (CSV)</span></h3>
<table id="log4a2"><thead><tr><th>время,мс</th><th>напр</th><th>ID</th><th>DLC</th><th>данные</th></tr></thead><tbody></tbody></table>
<h3>Журнал 35D (последние 60)</h3>
<table id="log35d"><thead><tr><th>время,мс</th><th>напр</th><th>ID</th><th>DLC</th><th>данные</th></tr></thead><tbody></tbody></table>
<h3>Прошивка по воздуху (OTA)</h3>
<input type="file" id="ota" accept=".bin">
<button onclick="doOta()">Залить и перезапустить</button>
<div id="oprog"></div>
<p><button class="b2" onclick="cmd('reboot')">Перезагрузка</button></p>
<script>
function cmd(c){fetch('/cmd?c='+c);}
function spd(v){fetch('/cmd?c=spd&v='+v);}
function setPer(){fetch('/period?p='+document.getElementById('per').value);}
function dlCsv(){window.location='/log';}
async function refresh(){
 try{
  let s=await(await fetch('/api/status')).json();
  document.getElementById('st').textContent=
   'WiFi: '+(s.sta?'STA: '+s.ap+' | RSSI '+s.rssi+' dBm':'AP: '+s.ap)+
   '\nШина CAN: '+(s.ack?'ACK есть':'ACK нет')+(s.silent?' (режим прослушки)':'')+
   '\nTX 4A2: '+s.tx+'   RX всего: '+s.rx+'   ошибки TX: '+s.err+
   '\nПериод 4A2: '+s.per+' мс   Заданная скорость (raw): '+s.speed+
   '\nЭБУ (35D): '+(s.ecu?'живой':'НЕТ')+'   принято 35D: '+s.cnt+
   '\nПоследний 35D: '+s.last+
   '\nФлаги d4: 0x80='+(s.f&0x80?'ДА':'нет')+' 0x40='+(s.f&0x40?'ДА':'нет')+' 0x10='+(s.f&0x10?'ДА':'нет')+
   '\nСчетчик 35D (d6): 0x'+s.cnt35.toString(16).toUpperCase().padStart(2,'0')+'   сбоев последовательности: '+s.sk;
  if(document.activeElement!==document.getElementById('per'))document.getElementById('per').value=s.per;
 }catch(e){}
}
async function refreshLog(id,table){
 try{
  let rows=await(await fetch('/api/log?id='+id+'&n=60')).json();
  let tb=document.querySelector(table+' tbody');tb.innerHTML='';
  for(let r of rows){
   let hex=[...r.d.slice(0,r.dlc)].map(x=>x.toString(16).padStart(2,'0')).join(' ');
   tb.innerHTML+='<tr><td>'+r.t+'</td><td>'+(r.dir=='T'?'TX':'RX')+'</td><td>'+r.id.toString(16)+
    '</td><td>'+r.dlc+'</td><td>'+hex+'</td></tr>';
  }
 }catch(e){}
}
function doOta(){
 const f=document.getElementById('ota').files[0]; if(!f) return;
 const xhr=new XMLHttpRequest();
 xhr.open('POST','/update');
 xhr.upload.onprogress=e=>{ if(e.lengthComputable){
  document.getElementById('oprog').textContent='Загрузка: '+Math.round(e.loaded*100/e.total)+'%'; }};
 xhr.onload=()=>{ document.getElementById('oprog').textContent='Ответ: '+xhr.responseText; };
 const fd=new FormData(); fd.append('firmware',f,f.name); xhr.send(fd);
}
setInterval(refresh,1000);
setInterval(()=>{refreshLog('4A2','#log4a2');refreshLog('35D','#log35d');},1500);
refresh();refreshLog('4A2','#log4a2');refreshLog('35D','#log35d');
</script></body></html>
)rawliteral";

static void handleCmd() {
  String c = server.arg("c");
  if (c == "res")        pressCmd(CMD_RES,   HOLD_DEFAULT_MS);
  else if (c == "setm")  pressCmd(CMD_SETM,  HOLD_DEFAULT_MS);
  else if (c == "pulse") pressCmd(CMD_PULSE, PULSE_MS);
  else if (c == "off")   { s_holdMask = 0; s_holdUntil = 0; send4A2(0x00); }
  else if (c == "spd") {
    int v = server.arg("v").toInt();
    s_setSpeed = (v == 0) ? 0 : (uint16_t)max(0, (int)s_setSpeed + v);
  }
  else if (c == "reboot") { delay(200); ESP.restart(); }
  server.send(200, "text/plain", "ok");
}

static void handlePeriod() {
  int p = server.arg("p").toInt();
  if (p < PERIOD_4A2_MIN || p > PERIOD_4A2_MAX) {
    server.send(400, "text/plain", "bad range"); return;
  }
  s_period4A2 = (uint16_t)p;
  prefs.putUShort("p4a2", s_period4A2);
  server.send(200, "text/plain", "ok");
}

static void handleStatus() {
  char j[512];
  uint8_t f = (s_last35dDlc > 4) ? s_last35d[4] : 0;
  char hex[32];
  int n = 0;
  for (int i = 0; i < s_last35dDlc && i < 8; i++)
    n += snprintf(hex + n, sizeof(hex) - n, "%02x ", s_last35d[i]);
  snprintf(j, sizeof(j),
    "{\"tx\":%u,\"rx\":%u,\"err\":%u,\"sta\":%d,\"ap\":\"%s\",\"rssi\":%d,"
    "\"ack\":%d,\"silent\":%d,\"ecu\":%d,\"cnt\":%u,\"last\":\"%s\",\"f\":%u,"
    "\"cnt35\":%u,\"sk\":%u,\"per\":%u,\"speed\":%u}",
    s_cntTx, s_cntRx, s_cntErr, s_wifiSta ? 1 : 0, s_wifiSta ? WIFI_SSID : AP_SSID,
    s_wifiSta ? WiFi.RSSI() : 0, busAck() ? 1 : 0, BUS_SILENT ? 1 : 0,
    ecuAlive() ? 1 : 0, s_cnt35d, hex, f, s_cnt35Last, s_cnt35Skip,
    s_period4A2, s_setSpeed);
  server.send(200, "application/json", j);
}

static void handleLog() {
  int want = server.arg("n").toInt(); if (want < 1 || want > 200) want = 60;
  String idf = server.arg("id");
  uint16_t filter = 0;
  if (idf == "4A2") filter = ID_4A2;
  else if (idf == "35D") filter = ID_35D;
  String out = "[";
  uint16_t idx = s_logHead, shown = 0;
  for (int i = 0; i < s_logLen && shown < want; i++) {
    idx = (idx + LOG_CAP - 1) % LOG_CAP;
    LogRec& r = s_log[idx];
    if (filter && r.id != filter) continue;
    shown++;
    out += (shown > 1 ? "," : "");
    out += "{\"t\":" + String(r.t) + ",\"dir\":\"" + String(r.dir) + "\",\"id\":" +
           String(r.id) + ",\"dlc\":" + String(r.dlc) + ",\"d\":[";
    for (int k = 0; k < 8; k++) out += (k ? "," : "") + String(r.d[k]);
    out += "]}";
  }
  out += "]";
  server.send(200, "application/json", out);
}

// CSV: время_мс;направление;ID;DLC;d0..d7, старые записи первыми
static void handleCsv() {
  String out;
  out.reserve(s_logLen * 48 + 128);
  out += "\xEF\xBB\xBF";
  out += "время_мс;направление;ID;DLC;d0;d1;d2;d3;d4;d5;d6;d7\r\n";
  uint16_t start = (s_logLen < LOG_CAP) ? 0 : s_logHead;
  char line[96];
  for (uint16_t i = 0; i < s_logLen; i++) {
    LogRec& r = s_log[(start + i) % LOG_CAP];
    int n = snprintf(line, sizeof(line), "%u;%c;%X;%u", r.t, r.dir, r.id, r.dlc);
    for (int k = 0; k < 8; k++) n += snprintf(line + n, sizeof(line) - n, ";%u", r.d[k]);
    n += snprintf(line + n, sizeof(line) - n, "\r\n");
    out += line;
  }
  server.sendHeader("Content-Disposition", "attachment; filename=can_log.csv");
  server.send(200, "text/csv", out);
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
  server.on("/period", HTTP_GET, handlePeriod);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/log", HTTP_GET, handleLog);
  server.on("/log", HTTP_GET, handleCsv);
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
  prefs.begin("cruise", false);
  s_period4A2 = prefs.getUShort("p4a2", PERIOD_4A2_DEF);
  canInit();
  setupWifi();
  setupWeb();
}

void loop() {
  pollCan();
  uint32_t now = millis();
  if (!BUS_SILENT && now - s_lastTxMs >= s_period4A2) {
    s_lastTxMs = now;
    uint8_t cmd = ecuAlive() ? currentCmd() : 0x00; // страховка: без 35D биты не держим
    send4A2(cmd);
  }
  server.handleClient();
}
