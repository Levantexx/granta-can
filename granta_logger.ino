/*1111
  ============================================================================
  Круиз-контроль Lada Granta — эмулятор кадра 4A2 / приёмник 35D
  Плата: ESP32-S3, трансивер: SN65HVD230
  TX = GPIO16, RX = GPIO17, шина 500 кбит/с

  Веб-интерфейс:  http://granta-cruise.local  или http://192.168.4.1 (AP)
  OTA-прошивка:   вкладка "Прошивка" на той же странице (.bin)
  Журнал:         кнопка "Скачать журнал (CSV)" на странице

  Гипотезы (все — в константах ниже, правятся без перекопки кода):
    - счётчик 4A2 (байт 1): шаг 0x10 за кадр — по брифу $261D и по
      конвенции счётчика 35D, наблюдённой на реальной шине (байт 6).
    - команды в байте 2: 0x10 = RES+, 0x08 = SET-, 0x20 = пульс FSM.
    - статус 35D теперь читается из БАЙТА 4 (по логу байт 1 всегда 0):
      0x80 / 0x40 — статус-биты (кандидаты), 0x10 — одноразовое событие
      (бурсты ~1.5 c, видны в логе 279.6-287.0 с).
    - счётчик 35D — байт 6: шаг 0x10, цикл 16 кадров, младший ниббл = 0.
  ============================================================================
*/

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Update.h>
#include <Preferences.h>
#include "driver/twai.h"

// ----------------------- Конфигурация (правится здесь) ---------------------
#define CAN_TX_PIN          16
#define CAN_RX_PIN          17
#define ID_4A2              0x4A2
#define ID_35D              0x35D
#define DLC_4A2             8          // DLC кадра 4A2 = 8 (по требованию)

#define PERIOD_4A2_DEFAULT  100        // мс; меняется с веб-страницы, хранится в NVS
#define PULSE_MS            100        // длительность пульса FSM
#define WATCHDOG_35D_MS     3000       // тишина 35D дольше этого -> снять команды

#define AP_SSID             "GrantaCruise"
#define AP_PASS             "granta2026"
#define HOSTNAME            "granta-cruise"

// Биты команд 4A2 (гипотезы из хэндлера 0xC46BD2)
#define BIT_RES             0x10
#define BIT_SET             0x08
#define BIT_PULSE           0x20

// Биты статуса 35D байта 4 (кандидаты по логу)
#define S35_80              0x80
#define S35_40              0x40
#define S35_10              0x10

// Установи true, чтобы слушать шину без передачи (тест на столе без ACK)
static bool BUS_SILENT = false;

// ----------------------- Состояние -----------------------------------------
static WebServer   server(80);
static Preferences prefs;

static uint32_t    period4a2 = PERIOD_4A2_DEFAULT;
static uint8_t     ctr4a2    = 0;        // счётчик 4A2, шаг 0x10
static uint8_t     cmdBits   = 0;        // собранные командные биты байта 2
static uint32_t    pulseUntil = 0;

static bool        wifiConnected = false;
static bool        ackOk     = false;    // последний TX прошёл с ACK
static bool        silentNow = false;

// 35D
static bool        f35_80 = false, f35_40 = false, f35_10 = false;
static uint8_t     cnt35      = 0;
static bool        cnt35valid = false;
static uint32_t    cnt35skips = 0;      // пропуски счётчика (шаг != 0x10)
static uint32_t    last35dMs  = 0;
static uint32_t    rx35Count  = 0;
static uint32_t    tx42Count  = 0;

// Журнал: общий кольцевой буфер TX+RX
struct LogEntry { uint32_t t; uint8_t dir; uint8_t dlc; uint8_t d[8]; };
#define LOG_SIZE 1024
static LogEntry    logBuf[LOG_SIZE];
static volatile size_t logHead = 0, logCount = 0;

static void logPush(const twai_message_t &m, uint8_t dir) {
  LogEntry e;
  e.t = millis(); e.dir = dir; e.dlc = m.data_length_code;
  for (int i = 0; i < 8; i++) e.d[i] = (i < e.dlc) ? m.data[i] : 0;
  portDISABLE_INTERRUPTS();
  logBuf[logHead] = e;
  logHead = (logHead + 1) % LOG_SIZE;
  if (logCount < LOG_SIZE) logCount++;
  portENABLE_INTERRUPTS();
}

// ----------------------- CAN ------------------------------------------------
static void canInit() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN,
                                                        (gpio_num_t)CAN_RX_PIN,
                                                        TWAI_MODE_NORMAL);
  twai_timing_config_t  t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t  f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) != ESP_OK) {
    Serial.println("TWAI: ошибка установки драйвера");
  }
  twai_start();
  if (BUS_SILENT) {
    twai_mode_t mode;
    // режим прослушки делаем перезапуском в LISTEN_ONLY
    twai_stop();
    g.mode = TWAI_MODE_LISTEN_ONLY;
    twai_driver_install(&g, &t, &f);
    twai_start();
  }
  Serial.println(BUS_SILENT ? "CAN: режим прослушки" : "CAN: передача включена");
}

static void send4a2() {
  uint8_t d[8] = {0};
  d[0] = 0x00;                       // байт 0: раскладка не закрыта
  d[1] = ctr4a2;                     // счётчик, шаг 0x10
  d[2] = cmdBits;                    // командные биты
  // d3..d7 = 0

  twai_message_t msg;
  msg.identifier = ID_4A2;
  msg.extd = 0; msg.rtr = 0; msg.ss = 0;
  msg.data_length_code = DLC_4A2;
  for (int i = 0; i < DLC_4A2; i++) msg.data[i] = d[i];

  if (!BUS_SILENT) {
    esp_err_t r = twai_transmit(&msg, pdMS_TO_TICKS(20));
    if (r == ESP_OK) { ackOk = true; }
    else if (r == ESP_ERR_TIMEOUT || r == ESP_FAIL) { ackOk = false; }
  }
  logPush(msg, 'T');
  ctr4a2 = (uint8_t)(ctr4a2 + 0x10);   // шаг счётчика: 0x10 за кадр
  tx42Count++;
}

static void pollRx() {
  twai_message_t msg;
  while (twai_receive(&msg, 0) == ESP_OK) {
    logPush(msg, 'R');
    if (msg.identifier == ID_35D && !msg.rtr && !msg.extd) {
      uint8_t d4 = (msg.data_length_code > 4) ? msg.data[4] : 0;
      uint8_t d6 = (msg.data_length_code > 6) ? msg.data[6] : 0;
      f35_80 = d4 & S35_80;
      f35_40 = d4 & S35_40;
      f35_10 = d4 & S35_10;
      if (cnt35valid && d6 != ((uint8_t)(cnt35 + 0x10))) cnt35skips++;
      cnt35 = d6; cnt35valid = true;
      last35dMs = millis();
      rx35Count++;
    }
  }
}

// ----------------------- Веб-страница ---------------------------------------
static const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Круиз Гранта — пульт</title>
<style>
body{font-family:system-ui,Segoe UI,Arial;background:#14171c;color:#e8eaed;margin:0;padding:16px;max-width:860px;margin:auto}
h1{font-size:1.3em;margin:0 0 12px}
.card{background:#1e232b;border-radius:10px;padding:12px 14px;margin-bottom:14px}
.row{display:flex;flex-wrap:wrap;gap:10px;align-items:center}
.kv{font-size:.92em;margin-right:14px}
.ok{color:#5fd67f}.bad{color:#ff6b6b}.mut{color:#8b93a1}
button{border:0;border-radius:8px;padding:12px 18px;font-size:1em;color:#fff;cursor:pointer;user-select:none;-webkit-user-select:none;touch-action:none}
button:active{filter:brightness(1.25)}
.res{background:#2f7fd1}.set{background:#2f9e4f}.pls{background:#a8752f}.clr{background:#7a3b3b}
input[type=number]{width:90px;padding:8px;border-radius:6px;border:1px solid #3a4350;background:#14171c;color:#e8eaed}
table{width:100%;border-collapse:collapse;font-family:ui-monospace,Consolas,monospace;font-size:.82em}
td,th{padding:2px 6px;text-align:left;white-space:nowrap}
th{color:#8b93a1;font-weight:normal;border-bottom:1px solid #3a4350}
.log4a2 td.dir{color:#5fd67f}.log35d td.dir{color:#6bc5f2}
.btnhead{display:flex;justify-content:space-between;align-items:center;margin-bottom:6px}
a.dl{color:#5fd67f;text-decoration:none;border:1px solid #3a5a44;padding:5px 10px;border-radius:6px;font-size:.9em}
#bar{height:14px;background:#14171c;border:1px solid #3a4350;border-radius:7px;overflow:hidden}
#fill{height:100%;width:0;background:#2f7fd1;transition:width .2s}
.ota{background:#0;display:none}
</style></head><body>
<h1>Круиз-контроль Гранта — пульт ESP32</h1>

<div class="card"><div class="row" id="st">
 <span class="kv">ACK: <b id="s_ack">—</b></span>
 <span class="kv">Режим: <b id="s_mode">—</b></span>
 <span class="kv">Период 4A2: <b id="s_per">—</b> мс</span>
 <span class="kv">Команда: <b id="s_cmd">—</b></span>
 <span class="kv">35D биты d4: <b id="s_f">—</b></span>
 <span class="kv">Сч. 4A2: <b id="s_c42">—</b></span>
 <span class="kv">Сч. 35D: <b id="s_c35">—</b> (сбоев: <b id="s_sk">0</b>)</span>
 <span class="kv">35D молчит: <b id="s_wd">—</b> с</span>
</div></div>

<div class="card"><div class="row">
 <button class="res" id="b_res">RES+ (держать)</button>
 <button class="set" id="b_set">SET− (держать)</button>
 <button class="pls" id="b_pls">Пульс FSM</button>
 <button class="clr" id="b_clr">Отпустить</button>
</div></div>

<div class="card"><div class="row">
 <span class="kv">Период 4A2, мс:</span>
 <input type="number" id="per" min="10" max="5000" step="10">
 <button class="res" id="b_per">Применить</button>
 <span class="mut">сохраняется в NVS</span>
</div></div>

<div class="card"><div class="btnhead"><b>Журнал кадров</b>
 <a class="dl" href="/log">Скачать журнал (CSV)</a></div>
 <div class="log4a2"><b class="mut">4A2 (TX, наши)</b><table><tr><th>мс</th><th></th><th>DLC</th><th>d0</th><th>d1</th><th>d2</th><th>d3</th><th>d4</th><th>d5</th><th>d6</th><th>d7</th></tr><tbody id="l42"></tbody></table></div>
 <div class="log35d" style="margin-top:10px"><b class="mut">35D (RX, шина)</b><table><tr><th>мс</th><th></th><th>DLC</th><th>d0</th><th>d1</th><th>d2</th><th>d3</th><th>d4</th><th>d5</th><th>d6</th><th>d7</th></tr><tbody id="l35"></tbody></table></div>
</div>

<div class="card"><b>Прошивка (OTA)</b>
 <p class="mut" style="font-size:.9em">Выбери .bin и жми «Прошить». После загрузки плата перезапустится сама.</p>
 <input type="file" id="f" accept=".bin">
 <button class="res" id="b_up">Прошить</button>
 <div id="bar" style="margin-top:10px"><div id="fill"></div></div>
 <div id="omsg" class="mut"></div>
</div>

<script>
const hx=v=>v.toString(16).padStart(2,'0');
function hold(btn,bit){
  const dn=e=>{e.preventDefault();fetch('/api/cmd?act=press&bit='+bit);};
  const up=e=>{e.preventDefault();fetch('/api/cmd?act=release&bit='+bit);};
  btn.addEventListener('pointerdown',dn);
  btn.addEventListener('pointerup',up);btn.addEventListener('pointerleave',up);
}
hold(document.getElementById('b_res'),16);
hold(document.getElementById('b_set'),8);
document.getElementById('b_pls').onclick=()=>fetch('/api/cmd?act=pulse');
document.getElementById('b_clr').onclick=()=>fetch('/api/cmd?act=clear');
document.getElementById('b_per').onclick=()=>{
  fetch('/api/period?p='+document.getElementById('per').value).then(r=>r.json()).then(j=>{
    document.getElementById('s_per').textContent=j.period;});
};
function rows(tbody,arr,cls){
  tbody.innerHTML=arr.map(r=>`<tr class="${cls}"><td>${r[0]}</td><td class="dir">${r[1]}</td><td>${r[2]}</td><td>${r.slice(3).map(hx).join('</td><td>')}</td></tr>`).join('');
}
async function refresh(){
  try{
    const s=await (await fetch('/api/status')).json();
    document.getElementById('s_ack').textContent=s.ack?'есть':'нет';
    document.getElementById('s_ack').className=s.ack?'ok':'bad';
    document.getElementById('s_mode').textContent=s.silent?'прослушка':'передача';
    document.getElementById('s_per').textContent=s.period;
    document.getElementById('per').value=s.period;
    document.getElementById('s_cmd').textContent='0x'+hx(s.cmd);
    document.getElementById('s_f').textContent=(s.f80?'80 ':'')+(s.f40?'40 ':'')+(s.f10?'10':'')||'нет';
    document.getElementById('s_c42').textContent='0x'+hx(s.ctr);
    document.getElementById('s_c35').textContent=s.cnt35valid?('0x'+hx(s.cnt35)):'—';
    document.getElementById('s_sk').textContent=s.skips;
    document.getElementById('s_wd').textContent=Math.max(0,Math.round(s.silent_ms/1000));
    const lg=await (await fetch('/api/log')).json();
    rows(document.getElementById('l42'),lg.a42,'log4a2');
    rows(document.getElementById('l35'),lg.d35,'log35d');
  }catch(e){}
}
refresh();setInterval(refresh,1000);
document.getElementById('b_up').onclick=()=>{
  const f=document.getElementById('f').files[0];if(!f)return;
  const xhr=new XMLHttpRequest();const fill=document.getElementById('fill');
  const omsg=document.getElementById('omsg');
  xhr.open('POST','/update');xhr.timeout=120000;
  xhr.upload.onprogress=e=>{if(e.lengthComputable){const p=Math.round(e.loaded/e.total*100);fill.style.width=p+'%';omsg.textContent='Загрузка: '+p+'%';}};
  xhr.onload=()=>{omsg.textContent=xhr.status==200?'Готово — плата перезапускается...':'Ошибка: HTTP '+xhr.status;
    if(xhr.status==200)setTimeout(()=>location.reload(),8000);};
  xhr.onerror=()=>omsg.textContent='Ошибка сети при загрузке';
  xhr.send(f);
};
</script></body></html>
)rawliteral";

// ----------------------- HTTP -----------------------------------------------
static String statusJson() {
  uint32_t now = millis();
  uint32_t sil = (rx35Count && now > last35dMs) ? now - last35dMs : (rx35Count ? 0 : 999999);
  String s = "{";
  s += "\"ack\":" + String(ackOk ? 1 : 0);
  s += ",\"silent\":" + String(BUS_SILENT ? 1 : 0);
  s += ",\"period\":" + String(period4a2);
  s += ",\"cmd\":" + String(cmdBits, HEX);
  s += ",\"f80\":" + String(f35_80 ? 1 : 0);
  s += ",\"f40\":" + String(f35_40 ? 1 : 0);
  s += ",\"f10\":" + String(f35_10 ? 1 : 0);
  s += ",\"ctr\":" + String(ctr4a2, HEX);
  s += ",\"cnt35\":" + String(cnt35, HEX);
  s += ",\"cnt35valid\":" + String(cnt35valid ? 1 : 0);
  s += ",\"skips\":" + String(cnt35skips);
  s += ",\"silent_ms\":" + String(rx35Count ? (now > last35dMs ? now - last35dMs : 0) : -1);
  s += "}";
  return s;
}

static void logJson(uint8_t dir, const char* key, String &out) {
  out += "\"" + String(key) + "\":[";
  // собираем последние 60 записей нужного направления, от старых к новым
  LogEntry pick[60]; int n = 0;
  portDISABLE_INTERRUPTS();
  size_t sz = logCount, h = logHead;
  size_t start = (sz > 60) ? sz - 60 : 0;
  for (size_t k = start; k < sz && n < 60; k++) {
    size_t idx = (h + LOG_SIZE - (sz - k)) % LOG_SIZE;
    if (logBuf[idx].dir == dir) pick[n++] = logBuf[idx];
  }
  portENABLE_INTERRUPTS();
  for (int i = 0; i < n; i++) {
    if (i) out += ",";
    out += "[" + String(pick[i].t) + ",\"" + (char)pick[i].dir + "\"," + String(pick[i].dlc);
    for (int b = 0; b < 8; b++) out += "," + String(pick[i].d[b]);
    out += "]";
  }
  out += "]";
}

static void webSetup() {
  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", PAGE); });

  server.on("/api/status", HTTP_GET, []() { server.send(200, "application/json", statusJson()); });

  server.on("/api/cmd", HTTP_GET, []() {
    String act = server.arg("act");
    if (act == "press")   cmdBits |= (uint8_t)server.arg("bit").toInt();
    else if (act == "release") cmdBits &= (uint8_t)~(uint8_t)server.arg("bit").toInt();
    else if (act == "pulse")   pulseUntil = millis() + PULSE_MS;
    else if (act == "clear")   cmdBits = 0;
    server.send(200, "application/json", "{\"ok\":1}");
  });

  server.on("/api/period", HTTP_GET, []() {
    long p = server.arg("p").toInt();
    if (p >= 10 && p <= 5000) {
      period4a2 = (uint32_t)p;
      prefs.putUInt("period", period4a2);
    }
    server.send(200, "application/json", "{\"period\":" + String(period4a2) + "}");
  });

  server.on("/api/log", HTTP_GET, []() {
    String out = "{";
    logJson('T', "a42", out);
    out += ",";
    logJson('R', "d35", out);
    out += "}";
    server.send(200, "application/json", out);
  });

  // CSV с BOM: время_мс;направление;ID_hex;DLC;d0..d7
  server.on("/log", HTTP_GET, []() {
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, "text/csv", "");
    server.sendContent("\xEF\xBB\xBFвремя_мс;направление;ID_hex;DLC;d0;d1;d2;d3;d4;d5;d6;d7\r\n");
    portDISABLE_INTERRUPTS();
    size_t sz = logCount, h = logHead;
    LogEntry tmp[64]; int n = 0;
    for (size_t k = 0; k < sz; k++) {
      size_t idx = (h + LOG_SIZE - (sz - k)) % LOG_SIZE;
      tmp[n++] = logBuf[idx];
      if (n == 64) {
        String s;
        for (int i = 0; i < n; i++) {
          s += String(tmp[i].t) + ";" + (char)tmp[i].dir + ";";
          s += (tmp[i].dir == 'T' ? "4a2" : "35d");
          s += ";" + String(tmp[i].dlc);
          for (int b = 0; b < tmp[i].dlc; b++) s += ";" + String(tmp[i].d[b]);
          s += "\r\n";
        }
        portENABLE_INTERRUPTS();
        server.sendContent(s);
        n = 0;
      }
    }
    portENABLE_INTERRUPTS();
    if (n) {
      String s;
      for (int i = 0; i < n; i++) {
        s += String(tmp[i].t) + ";" + (char)tmp[i].dir + ";";
        s += (tmp[i].dir == 'T' ? "4a2" : "35d");
        s += ";" + String(tmp[i].dlc);
        for (int b = 0; b < tmp[i].dlc; b++) s += ";" + String(tmp[i].d[b]);
        s += "\r\n";
      }
      server.sendContent(s);
    }
    server.sendContent(""); // конец
  });

  // OTA
  server.on("/update", HTTP_POST, []() {
    bool ok = !Update.hasError();
    server.send(200, "text/plain", ok ? "OK" : "FAIL");
    delay(300);
    ESP.restart();
  }, []() {
    HTTPRaw &raw = server.upload();
    if (raw.status == UPLOAD_FILE_START) {
      Serial.printf("OTA: старт %s\n", raw.filename.c_str());
      Update.begin(UPDATE_SIZE_UNKNOWN);
    } else if (raw.status == UPLOAD_FILE_WRITE) {
      size_t w = Update.write(raw.buf, raw.len);
      if (w != raw.len) Serial.println("OTA: ошибка записи");
    } else if (raw.status == UPLOAD_FILE_END) {
      if (Update.end(true)) Serial.printf("OTA: готово, %u байт\n", (unsigned)Update.size());
      else Serial.printf("OTA: ошибка %u\n", (unsigned)Update.getError());
    }
    yield();
  });

  server.begin();
}

// ----------------------- Wi-Fi ----------------------------------------------
static void wifiSetup() {
  char ssid[33] = {0}, pass[65] = {0};
  prefs.getString("ssid", ssid, sizeof(ssid));
  prefs.getString("pass", pass, sizeof(pass));

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("AP: %s / %s  -> http://192.168.4.1\n", AP_SSID, AP_PASS);

  if (strlen(ssid)) {
    WiFi.begin(ssid, pass);
    Serial.printf("STA: подключение к %s...\n", ssid);
    for (int i = 0; i < 20 && WiFi.status() != WL_CONNECTED; i++) delay(500);
    if (WiFi.status() == WL_CONNECTED) {
      wifiConnected = true;
      Serial.printf("STA: подключено, IP: %s\n", WiFi.localIP().toString().c_str());
    }
  }
  if (wifiConnected && MDNS.begin(HOSTNAME)) {
    Serial.printf("mDNS: http://%s.local\n", HOSTNAME);
  }
}

// ----------------------- setup / loop ---------------------------------------
static uint32_t lastTx = 0;

void setup() {
  Serial.begin(115200);
  prefs.begin("cruise", false);
  period4a2 = prefs.getUInt("period", PERIOD_4A2_DEFAULT);
  wifiSetup();
  canInit();
  webSetup();
  Serial.println("Готово.");
}

void loop() {
  server.handleClient();
  pollRx();

  // пульс FSM: живёт PULSE_MS после запроса
  uint8_t eff = cmdBits;
  if (millis() < pulseUntil) eff |= BIT_PULSE;

  // страховка: ЭБУ молчит дольше WATCHDOG_35D_MS -> снять команды
  if (rx35Count && (millis() - last35dMs > WATCHDOG_35D_MS) && cmdBits) {
    cmdBits = 0;
    Serial.println("35D молчит — команды сняты");
  }

  if (!BUS_SILENT && millis() - lastTx >= period4a2) {
    lastTx = millis();
    // в кадр уходит актуальный набор битов: удержания + активный пульс
    twai_message_t msg; // собрать кадр с eff, а не с cmdBits
    uint8_t d[8] = {0};
    d[1] = ctr4a2;
    d[2] = eff;
    msg.identifier = ID_4A2; msg.extd = 0; msg.rtr = 0; msg.ss = 0;
    msg.data_length_code = DLC_4A2;
    for (int i = 0; i < DLC_4A2; i++) msg.data[i] = d[i];
    esp_err_t r = twai_transmit(&msg, pdMS_TO_TICKS(20));
    if (r == ESP_OK) ackOk = true;
    else ackOk = false;
    logPush(msg, 'T');
    ctr4a2 = (uint8_t)(ctr4a2 + 0x10);
    tx42Count++;
  }
  delay(2);
}
