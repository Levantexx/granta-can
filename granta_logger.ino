
/* ============================================================
   Круиз Гранта — v3.7 (ESP32-S3)
   Что изменилось относительно v3.6:
   - инициализация TWAI возвращена к конфигурации v3.5 ОДИН В ОДИН
     (это и была причина полной тишины на шине в v3.6);
   - журнал: каждое нажатие пишется ВСЕГДА, независимо от результата TX;
   - светодиод платы: короткий мигок на любой принятый кадр,
     двойной — на попытку передачи (жив ли CAN видно без браузера);
   - блок РЕАКЦИЯ под кнопками: ответ панели после каждого нажатия;
   - RAW: захват только 0x35D, буфер 4000 кадров (~6-7 минут);
   - плитки битов 0x64/0x65/0x66: b0..b7, вспышка при изменении;
   - сравнение в журнале: только байты 4 и 5 (байт 6 — счётчик).
   ВАЖНО: при прошивке ПО КАБЕЛЮ в Arduino IDE выбирайте
   Инструменты -> Partition Scheme -> "Default 4MB with spiffs"
   (нужны ДВА app-раздела, иначе OTA недоступна — как на v3.6).
   ============================================================ */

// ================= ВАШИ НАСТРОЙКИ =================
// Имя и пароль точки доступа, которую поднимает сама плата.
// Меняйте на свои прежние из v3.5 при желании — больше ничего
// в сетевой части не трогайте.
#define AP_SSID   "CruiseGranta"
#define AP_PASS   "granta2026"
// ===================================================

#include <WiFi.h>
#include <WebServer.h>
#include <driver/twai.h>
#include <Update.h>

#define CAN_TX_PIN   4      // GPIO к TX трансивера (как в v3.5)
#define CAN_RX_PIN   5      // GPIO к RX трансивера (как в v3.5)
#define LED_PIN      48     // светодиод платы (как на вашей плате)
#define LED_ACTIVE_LOW 1

#define ID_SW        0x4A2  // подрулевой пульт (мы передаём)
#define ID_LAMP      0x35D  // статус индикаторов (панель/КСУД)
#define ID_A         0x064  // плитки битов
#define ID_B         0x065
#define ID_C         0x066

#define JN           500    // строк журнала
#define JLEN         96
#define RAWN         4000   // кадров RAW

const char* VER = "v3.7";

WebServer srv(80);

// --- состояние ---
int fsm = 0;                    // 0 OFF, 1 CC, 2 SL
uint8_t cnt = 2;                // счётчик кадров 4A2
bool recording = true;
bool rawOn = false;

// --- журнал ---
char JR[JN][JLEN];
int jrHead = 0, jrCount = 0;
uint32_t bootMs = 0;

// --- RAW ---
struct RawF { uint32_t ms; uint16_t id; uint8_t dlc; uint8_t d[8]; };
RawF* rawBuf = nullptr;
int rawCount = 0;
bool rawOverflow = false;

// --- плитки ---
uint8_t tile[3][8];             // 64,65,66
uint32_t tileFlash[3];          // millis последнего изменения
bool tileValid[3] = {false,false,false};

// --- реакция ---
char reactMsg[128] = "---";
bool reactPending = false;
char reactCmdName[8] = "";
uint32_t reactStart = 0;
uint8_t lastB4 = 0, lastB5 = 0;
bool lastValid = false;

// --- таблица 3-го байта 4A2 (из логов v3.5, машина, cnt 2..5) ---
const uint8_t B2_BY_CNT[4] = {0x1C, 0x50, 0xC4, 0x88};
const char* FSM_NAME[3] = {"OFF", "CC", "SL"};

void ledBlink(int n) {
  for (int i = 0; i < n; i++) {
#if LED_ACTIVE_LOW
    digitalWrite(LED_PIN, LOW); delay(15); digitalWrite(LED_PIN, HIGH); delay(15);
#else
    digitalWrite(LED_PIN, HIGH); delay(15); digitalWrite(LED_PIN, LOW); delay(15);
#endif
  }
}

void journalAdd(const char* line) {
  if (recording) {
    snprintf(JR[jrHead], JLEN, "%s", line);
    jrHead = (jrHead + 1) % JN;
    if (jrCount < JN) jrCount++;
  }
}

void journalEvent(const char* fmt, ...) {
  char buf[JLEN];
  char ts[16];
  snprintf(ts, sizeof(ts), "%.1fs", (millis() - bootMs) / 1000.0);
  va_list ap; va_start(ap, fmt);
  snprintf(buf, JLEN, "%s %s", ts, fmt);   // %s в конце не нужен: собираем вручную
  va_end(ap);
  journalAdd(buf);
}

// журнал с подстановкой параметров
void jEv(const char* ts_and_rest) { journalAdd(ts_and_rest); }

void sendFrame4A2(const char* name, uint8_t b0) {
  uint8_t b2 = B2_BY_CNT[cnt & 3];
  twai_message_t m = {};
  m.identifier = ID_SW;
  m.data_length_code = 3;
  m.data[0] = b0;
  m.data[1] = cnt;
  m.data[2] = b2;

  char ts[16], hex[16], line[JLEN];
  snprintf(ts, sizeof(ts), "%.1fs", (millis() - bootMs) / 1000.0);

  // журналируем НАЖАТИЕ всегда, до всяких проверок TX
  snprintf(line, JLEN, "%s [КНОПКА] %s", ts, name);
  journalAdd(line);
  snprintf(line, JLEN, "%s [РЕЖИМ] fsm=%d - %s", ts, fsm, FSM_NAME[fsm]);
  journalAdd(line);

  esp_err_t r = twai_transmit(&m, pdMS_TO_TICKS(3000));
  if (r == ESP_OK) {
    snprintf(hex, sizeof(hex), "%02X %02X %02X", m.data[0], m.data[1], m.data[2]);
    snprintf(line, JLEN, "%s [TX] 4A2: %s (%s, fsm=%d)", ts, hex, name, fsm);
    journalAdd(line);
  } else {
    snprintf(line, JLEN, "%s [TX] кадр не ушёл за 3 с - шина занята, сбрасываю", ts);
    journalAdd(line);
  }
  ledBlink(2);

  // запуск отслеживания реакции
  snprintf(reactMsg, sizeof(reactMsg), "%s -> жду ответ панели...", name);
  strncpy(reactCmdName, name, sizeof(reactCmdName) - 1);
  reactPending = true;
  reactStart = millis();

  cnt++;
}

void handleRx() {
  twai_message_t m;
  while (twai_read(&m, 0) == ESP_OK) {
    ledBlink(1);
    bool isLamp = (m.identifier == ID_LAMP);
    // RAW: только 35D
    if (isLamp && rawOn && rawBuf) {
      if (rawCount < RAWN) {
        RawF* f = &rawBuf[rawCount++];
        f->ms = millis() - bootMs;
        f->id = (uint16_t)m.identifier;
        f->dlc = m.data_length_code;
        for (int i = 0; i < 8; i++) f->d[i] = (i < m.data_length_code) ? m.data[i] : 0;
      } else rawOverflow = true;
    }
    // плитки
    int ti = -1;
    if (m.identifier == ID_A) ti = 0;
    else if (m.identifier == ID_B) ti = 1;
    else if (m.identifier == ID_C) ti = 2;
    if (ti >= 0 && !m.rtr) {
      uint8_t old[8];
      bool wasValid = tileValid[ti];
      for (int i = 0; i < 8; i++) old[i] = tile[ti][i];
      for (int i = 0; i < 8; i++) tile[ti][i] = (i < m.data_length_code) ? m.data[i] : 0;
      tileValid[ti] = true;
      bool changed = false;
      if (wasValid) {
        for (int i = 0; i < 8; i++) if (old[i] != tile[ti][i]) { changed = true; break; }
      } else changed = true;
      if (changed) tileFlash[ti] = millis();
    }
    // реакция по 35D: сравниваем ТОЛЬКО b4 и b5
    if (isLamp && m.data_length_code > 4) {
      if (reactPending && lastValid) {
        if (m.data[4] != lastB4 || m.data[5] != lastB5) {
          uint32_t dt = millis() - reactStart;
          char ts[16], line[JLEN];
          snprintf(ts, sizeof(ts), "%.1fs", (millis() - bootMs) / 1000.0);
          char d4[48], d5[32];
          if (m.data[4] != lastB4) snprintf(d4, sizeof(d4), "b4: 0x%02X->0x%02X", lastB4, m.data[4]);
          else snprintf(d4, sizeof(d4), "b4: без изменений");
          if (m.data[5] != lastB5) snprintf(d5, sizeof(d5), "b5: 0x%02X->0x%02X", lastB5, m.data[5]);
          else snprintf(d5, sizeof(d5), "b5: без изменений");
          snprintf(reactMsg, sizeof(reactMsg), "%s -> реакция через %lu мс: %s · %s",
                   reactCmdName, (unsigned long)dt, d4, d5);
          snprintf(line, JLEN, "%s [РЕАКЦ] %s", ts, reactMsg);
          journalAdd(line);
          reactPending = false;
        }
      }
      lastB4 = m.data[4];
      lastB5 = m.data[5];
      lastValid = true;
    }
  }
  // таймаут реакции 10 с
  if (reactPending && millis() - reactStart > 10000) {
    reactPending = false;
    char ts[16], line[JLEN];
    snprintf(ts, sizeof(ts), "%.1fs", (millis() - bootMs) / 1000.0);
    snprintf(reactMsg, sizeof(reactMsg), "%s -> реакции нет (10 с)", reactCmdName);
    snprintf(line, JLEN, "%s [РЕАКЦ] %s", ts, reactMsg);
    journalAdd(line);
  }
}

// ---------------- веб-страница ----------------
const char PAGE[] PROGMEM = R"rawliteral(<!DOCTYPE html><html><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1">
<title>Круиз Гранта</title><style>
body{background:#111;color:#ddd;font-family:sans-serif;margin:0;padding:12px}
h1{font-size:24px;margin:8px 0}
.v{color:#6de06d}
#hdr{color:#888;font-size:13px;margin-bottom:14px}
.row3{display:flex;gap:8px;margin-bottom:8px}
.row3 button{flex:1;padding:18px 0;font-size:18px;background:#1d2430;color:#ccc;border:1px solid #333;border-radius:8px}
.row3 button.sel{background:#2a3140;color:#fff;border-color:#777}
.wide{width:100%;padding:16px 0;font-size:18px;background:#1d2430;color:#ccc;border:1px solid #333;border-radius:8px;margin-bottom:8px}
.val{background:#1a1f2e;border:1px solid #2a3140;border-radius:10px;padding:22px 0;text-align:center;margin-bottom:8px}
.val #speed{font-size:40px;color:#eee}
.val .sub{color:#889;font-size:14px;margin-top:6px}
#react{border:1px solid #2a3140;border-radius:8px;padding:14px;font-size:16px;margin-bottom:8px;min-height:22px}
.cans{border:1px solid #2a3140;border-radius:8px;padding:10px;margin-bottom:8px;font-size:14px}
.crow{display:flex;align-items:center;gap:8px;margin:6px 0}
.crow .id{width:34px;color:#aaa}
.crow .hv{width:44px;color:#aaa}
.bt{width:26px;height:22px;border-radius:5px;border:1px solid #333;background:#181c26;color:#555;font-size:10px;display:inline-flex;align-items:center;justify-content:center;margin-right:3px}
.bt.on{background:#123c1f;color:#7fe07f;border-color:#2c5c38}
.bt.fl{background:#5c3a12;color:#ffc46b;border-color:#7a5420}
.legend{color:#777;font-size:11px;margin-top:8px;line-height:1.5}
.row4{display:flex;gap:8px;margin-bottom:8px}
.row4 button{flex:1;padding:14px 0;font-size:15px;background:#1d2430;color:#ccc;border:1px solid #333;border-radius:8px}
.log{background:#000;color:#9f9;font-family:monospace;font-size:11px;border-radius:8px;padding:10px;min-height:120px;white-space:pre-wrap}
#foot{color:#888;font-size:13px;margin-top:10px}
a{color:#7fb3ff}
</style></head><body>
<h1>Круиз Гранта &mdash; <span class="v" id="ver">v3.7</span></h1>
<div id="hdr">сборка: %BUILD% | OTA-разделов: %OTA% | журнал: <span id="jc">0</span> стр. | RAW: <span id="rc">0</span></div>
<div class="row3"><button id="m0" onclick="setMode(0)">OFF</button><button id="m1" onclick="setMode(1)">CC</button><button id="m2" onclick="setMode(2)">SL</button></div>
<div class="val"><div id="speed">—</div><div class="sub">установленное значение, км/ч</div></div>
<button class="wide" onclick="cmd('brake')">ТОРМОЗ</button>
<div class="row3"><button onclick="cmd('set')">SET</button><button onclick="cmd('up')">RES+</button><button onclick="cmd('down')">RES-</button></div>
<div id="react">—</div>
<div class="cans">
<div id="cand">нет данных CAN</div>
<div class="crow" id="cr0"><span class="id">64</span><span class="hv">—</span></div>
<div class="crow" id="cr1"><span class="id">65</span><span class="hv">—</span></div>
<div class="crow" id="cr2"><span class="id">66</span><span class="hv">—</span></div>
<div class="legend">64: b0 — лампа круиза · b1 — лампа ограничителя · b6 — мигание · b7 — зелёная лампа · б6 — счётчик</div>
</div>
<div class="row4"><button onclick="dl()">ЖУРНАЛ</button><button onclick="clr()">ОЧИСТИТЬ</button><button id="brec" onclick="rec()">СТОП</button><button id="braw" onclick="raw()">СЫРОЙ</button></div>
<div class="log" id="log">...</div>
<div id="foot">CAN: TX 4A2 / RX 35D · обновление раз в секунду</div>
<div style="margin-top:10px"><a href="/ota">прошивка (OTA)</a></div>
<script>
var pv=["","",""],ld=0;
function btiles(ti,hex,fl){
 var row=document.getElementById("cr"+ti);
 if(!hex){row.innerHTML='<span class="id">'+(64+ti)+'</span><span class="hv">—</span>';pv[ti]="";return;}
 var h=hex.toUpperCase();
 var bits="";
 for(var i=0;i<8;i++){var on=((parseInt(h,16)>>(7-i))&1)==1;
  bits+='<span class="bt'+(on?' on':'')+(fl?' fl':'')+'">b'+i+'</span>';}
 row.innerHTML='<span class="id">'+(64+ti)+'</span><span class="hv">'+h+'</span>'+bits;}
function poll(){
 fetch("/status").then(r=>r.json()).then(j=>{
  document.getElementById("ver").textContent=j.ver;
  document.getElementById("jc").textContent=j.jc;
  document.getElementById("rc").textContent=j.rc;
  document.getElementById("speed").textContent=j.spd;
  document.getElementById("react").textContent=j.react;
  document.getElementById("cand").textContent=j.cand;
  document.getElementById("log").textContent=j.tail;
  for(var i=0;i<3;i++){var fl=false;
   if(j.tile[i]&&pv[i]&&j.tile[i]!=pv[i]){fl=true;setTimeout(function(e){return function(){e.classList.remove("fl");}}(null),2000);}
   btiles(i,j.tile[i],fl);pv[i]=j.tile[i];}
  for(var i=0;i<3;i++)document.getElementById("m"+i).className=(j.fsm==i)?"sel":"";
  document.getElementById("brec").textContent=j.rec?"СТОП":"ПУСК";
  document.getElementById("braw").textContent=j.raw?"СЫРОЙ (идёт)":"СЫРОЙ";});}
function cmd(c){fetch("/cmd?c="+c);}
function setMode(m){fetch("/mode?m="+m);}
function dl(){window.open("/journal/dl");}
function clr(){fetch("/clear");}
function rec(){fetch("/rec");}
function raw(){fetch("/raw");}
setInterval(poll,1000);poll();
</script></body></html>)rawliteral";

const char OTA_PAGE[] PROGMEM = R"rawliteral(<!DOCTYPE html><html><head><meta charset=utf-8>
<title>OTA</title><style>body{background:#111;color:#ddd;font-family:sans-serif;padding:20px}a{color:#7fb3ff}</style>
</head><body><h2>Прошивка по воздуху</h2>
<form method="POST" action="/otaup" enctype="multipart/form-data">
<input type="file" name="bin" accept=".bin"><br><br>
<button type="submit">Залить</button>
</form>
<p>Файл: cruiz_granta_v3_7.ino.bin</p>
<p><a href="/">на главную</a></p></body></html>)rawliteral";

// ---------------- HTTP ----------------
void handleRoot() {
  String p = PAGE;
  p.replace("%BUILD%", __DATE__);
  p.replace("%OTA%", "1");
  srv.send(200, "text/html", p);
}

void handleStatus() {
  char tail[JLEN * 14];
  tail[0] = 0;
  int start = (jrCount < 14) ? 0 : (jrHead - 14 + JN) % JN;
  int n = (jrCount < 14) ? jrCount : 14;
  for (int i = 0; i < n; i++) {
    int idx = (start + i) % JN;
    strncat(tail, JR[idx], JLEN);
    strncat(tail, "\n", 2);
  }
  String s = "{\"ver\":\"" VER "\",\"fsm\":" + String(fsm);
  s += ",\"spd\":\"—\"";
  s += ",\"jc\":" + String(jrCount);
  s += ",\"rc\":" + String(rawCount);
  s += ",\"rec\":" + String(recording ? "true" : "false");
  s += ",\"raw\":" + String(rawOn ? "true" : "false");
  s += ",\"cand\":\"" + String(tileValid[0] || tileValid[1] || tileValid[2] ? "данные CAN" : "нет данных CAN") + "\"";
  s += ",\"react\":\"" + String(reactMsg) + "\"";
  for (int i = 0; i < 3; i++) {
    if (tileValid[i]) {
      char hx[8]; snprintf(hx, sizeof(hx), "%02X%02X", tile[i][4], tile[i][5]);
      s += ",\"tile\":" + String("\"") + hx + "\"";
    } else {
      s += ",\"tile\":null";
    }
  }
  s += ",\"tail\":\"";
  for (const char* q = tail; *q; q++) {
    if (*q == '"') s += "\\\"";
    else if (*q == '\n') s += "\\n";
    else s += *q;
  }
  s += "\"}";
  srv.send(200, "application/json", s);
}

void handleCmd() {
  String c = srv.arg("c");
  if (c == "set") { fsm = (fsm + 1) % 3; sendFrame4A2("SET", 0x00); }
  else if (c == "up") sendFrame4A2("UP (RES+)", 0x80);
  else if (c == "down") sendFrame4A2("DOWN (RES-)", 0x40);
  else if (c == "brake") {
    char ts[16], line[JLEN];
    snprintf(ts, sizeof(ts), "%.1fs", (millis() - bootMs) / 1000.0);
    snprintf(line, JLEN, "%s [КНОПКА] ТОРМОЗ", ts);
    journalAdd(line);
    fsm = 0;
  }
  srv.send(200, "text/plain", "ok");
}

void handleMode() {
  int m = srv.arg("m").toInt();
  if (m >= 0 && m <= 2) fsm = m;
  srv.send(200, "text/plain", "ok");
}

void handleJournal() { srv.send(200, "text/plain", "используйте /journal/dl"); }

void handleJournalDl() {
  String out = "Круиз Гранта " VER " | сборка " __DATE__ "\n";
  out += "строк в журнале: " + String(jrCount) + "\n";
  out += "RAW-КАДРОВ: " + String(rawCount) + (rawOverflow ? " (ПЕРЕПОЛНЕНИЕ)" : "") + "\n\n";
  out += "--- ЖУРНАЛ ---\n";
  int start = (jrCount < JN) ? 0 : jrHead;
  for (int i = 0; i < jrCount; i++) {
    int idx = (start + i) % JN;
    out += JR[idx];
    out += "\n";
  }
  if (rawCount > 0) {
    out += "\n--- RAW-КАДРЫ 35D ---\n";
    for (int i = 0; i < rawCount; i++) {
      RawF* f = &rawBuf[i];
      char line[96];
      char hb[32]; hb[0] = 0;
      for (int b = 0; b < f->dlc; b++) {
        char bb[6]; snprintf(bb, sizeof(bb), "%02X ", f->d[b]);
        strncat(hb, bb, sizeof(hb) - strlen(hb) - 1);
      }
      snprintf(line, sizeof(line), "%.1fs 35D %d: %s\n", f->ms / 1000.0, f->dlc, hb);
      out += line;
    }
  }
  srv.sendHeader("Content-Disposition", "attachment; filename=granta_journal.txt");
  srv.send(200, "text/plain", out);
}

void handleClear() {
  jrHead = 0; jrCount = 0;
  rawCount = 0; rawOverflow = false;
  char ts[16], line[JLEN];
  snprintf(ts, sizeof(ts), "%.1fs", (millis() - bootMs) / 1000.0);
  snprintf(line, JLEN, "%s журнал очищен", ts);
  journalAdd(line);
  srv.send(200, "text/plain", "ok");
}

void handleRec() {
  recording = !recording;
  char ts[16], line[JLEN];
  snprintf(ts, sizeof(ts), "%.1fs", (millis() - bootMs) / 1000.0);
  snprintf(line, JLEN, "%s [ЖУРНАЛ] запись %s", ts, recording ? "ПУСК" : "СТОП");
  journalAdd(line);
  srv.send(200, "text/plain", recording ? "1" : "0");
}

void handleRaw() {
  rawOn = !rawOn;
  if (rawOn) { rawCount = 0; rawOverflow = false; }
  char ts[16], line[JLEN];
  snprintf(ts, sizeof(ts), "%.1fs", (millis() - bootMs) / 1000.0);
  snprintf(line, JLEN, "%s [RAW] захват %s", ts, rawOn ? "ВКЛ (только 35D)" : "ВЫКЛ");
  journalAdd(line);
  srv.send(200, "text/plain", rawOn ? "1" : "0");
}

void handleOtaPage() { srv.send(200, "text/html", OTA_PAGE); }

void handleOtaUp() {
  HTTPUpload& up = srv.upload();
  if (up.status == UPLOAD_FILE_START) {
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      Update.printError(Serial);
    }
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (Update.write(up.buf, up.currentSize) != up.currentSize) {
      Update.printError(Serial);
    }
  } else if (up.status == UPLOAD_FILE_END) {
    if (Update.end(true)) {
      journalAdd("OTA: обновление принято, перезагрузка");
      delay(300);
      ESP.restart();
    } else {
      Update.printError(Serial);
    }
  }
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
#if LED_ACTIVE_LOW
  digitalWrite(LED_PIN, HIGH);
#else
  digitalWrite(LED_PIN, LOW);
#endif
  bootMs = millis();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  delay(200);

  // --- TWAI: конфигурация v3.5 ОДИН В ОДИН ---
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBPS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL;
  if (twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK) {
    journalAdd("CAN: TWAI запущен, 500 кбит/с");
  } else {
    journalAdd("CAN: ОШИБКА запуска TWAI");
  }

  rawBuf = (RawF*)malloc(sizeof(RawF) * RAWN);

  srv.on("/", handleRoot);
  srv.on("/status", handleStatus);
  srv.on("/cmd", handleCmd);
  srv.on("/mode", handleMode);
  srv.on("/journal", handleJournal);
  srv.on("/journal/dl", handleJournalDl);
  srv.on("/clear", handleClear);
  srv.on("/rec", handleRec);
  srv.on("/raw", handleRaw);
  srv.on("/ota", handleOtaPage);
  srv.on("/otaup", HTTP_POST, []() { srv.send(200, "text/plain", "ok"); }, handleOtaUp);
  srv.begin();
  journalAdd("система запущена");
}

void loop() {
  srv.handleClient();
  handleRx();
}
