/*
  Круиз Гранта — v3.6
  ESP32-S3 + TWAI (CAN 500 кбит/с)
  TX 4A2 (подрулевой пульт) / RX 35D (статус ламп круиза/ограничителя)
  Разбор 35D по DBC granta_advanced (Хабр):
    b4.0 — оранжевая лампа круиза, b4.1 — лампа ограничителя,
    b4.6 — мигание оранжевой лампы, b4.7 — зелёная лампа; b6 — счётчик.
  Изменения против v3.5:
    1. Единый путь приёма: обработчик кадров работает всегда, RAW — дописывающая копия.
    2. Фильтр «принимать всё» на контроллере, разбор по ID в коде.
    3. RAW пишет только 35D — окно захвата ~6-7 минут.
    4. Сравнение в журнале — только байты 4 и 5 (байт 6 — счётчик).
    5. Блок РЕАКЦИЯ: после каждой команды видно, ответила панель или нет.
*/

#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <driver/twai.h>
#include <esp_partition.h>

// ===================== НАСТРОЙКИ =====================
#define FW_VERSION   "v3.6"
#define CAN_BAUD     (500000)
#define CAN_TX_PIN   4        // пин TX трансивера
#define CAN_RX_PIN   5        // пин RX трансивера
#define ID_TX        0x4A2    // подрулевой пульт
#define ID_KSM       0x35D    // статус ламп круиза/ограничителя
#define JOURNAL_MAX  500      // строк журнала
#define RAW_MAX      4000     // кадров сырого захвата (~64 КБ)
#define REACT_TIMEOUT 10000   // мс ожидания реакции панели
#define AP_SSID      "CruiseGranta"
#define AP_PASS      "granta2026"

WebServer server(80);

// ===================== СОСТОЯНИЕ =====================
// журнал
String journalLines[JOURNAL_MAX];
int jHead = 0, jCount = 0, eventCount = 0;
bool logging = true;

// сырой захват: только 35D
struct RawFrame { uint32_t ts; uint8_t dlc; uint8_t data[8]; };
RawFrame rawBuf[RAW_MAX];
int rawHead = 0, rawCount = 0;
bool rawOn = false;

// режимы: 0=OFF, 1=CC (круиз), 2=SL (ограничитель)
int fsm = 0;
uint8_t cnt = 0x0F;              // первый отправленный кадр получит 0x10

// снимок 35D (для дельт): байты 4 и 5
bool haveSnapshot = false;
uint8_t snapB4 = 0, snapB5 = 0;
uint32_t lastKsmMs = 0;
bool everKsm = false;

// реакция
bool reactPending = false;
uint32_t reactSinceMs = 0;
String reactMsg = "—";
String reactState = "idle";      // idle | wait | ok | none
String lastCmdName = "";

// плитки: текущие байты 4/5/6 и «вспышка» изменившихся битов
uint8_t curB4 = 0, curB5 = 0, curB6 = 0;
uint32_t flashMask = 0;          // биты, изменившиеся в последнем кадре (для вспышки)
uint32_t flashUntilMs = 0;

// ===================== ТАБЛИЦА КОНТРОЛЬНЫХ БАЙТОВ =====================
// base[cnt & 0x0F] снята с логов 2.x; UP/DOWN добавляют поправку +0x40
const uint8_t baseTable[16] = {
  0x45, 0x48, 0x1C, 0x50, 0x84, 0x48, 0x5C, 0x10,
  0xC4, 0x88, 0x1C, 0x50, 0x45, 0x48, 0x1C, 0x50
};

// ===================== ЖУРНАЛ =====================
void journalAdd(const String &s) {
  if (!logging) return;
  String t = String(millis() / 1000.0, 1) + " " + s;
  journalLines[jHead] = t;
  jHead = (jHead + 1) % JOURNAL_MAX;
  if (jCount < JOURNAL_MAX) jCount++;
  if (s.startsWith("[КНОПКА]")) eventCount++;
}

// ===================== TX =====================
void sendCmd(uint8_t code) { // 0=SET, 1=UP(RES+), 2=DOWN(RES-)
  cnt++;
  uint8_t b0 = (code == 0) ? 0x00 : (code == 1) ? 0x80 : 0x40;
  uint8_t b2 = baseTable[cnt & 0x0F];
  if (code != 0) b2 += 0x40;   // поправка RES+/RES-
  uint8_t d[3] = { b0, cnt, b2 };
  twai_message_t m = {};
  m.identifier = ID_TX;
  m.data_length_code = 3;
  m.data[0] = b0; m.data[1] = cnt; m.data[2] = b2;
  if (twai_transmit(&m, pdMS_TO_TICKS(3000)) == ESP_OK) {
    journalAdd("[TX] 4A2: " + String(b0, HEX) + " " + String(cnt, HEX) + " " + String(b2, HEX) +
               " (" + lastCmdName + ", fsm=" + String(fsm) + ")");
    // запускаем ожидание реакции
    reactPending = true;
    reactSinceMs = millis();
    reactState = "wait";
    reactMsg = lastCmdName + " → жду ответ панели…";
  } else {
    journalAdd("[TX] кадр не ушёл за 3 с — шина занята, сбрасываю");
    reactState = "none";
    reactMsg = lastCmdName + " → кадр не ушёл (шина занята)";
  }
}

void pressSet() {
  lastCmdName = "SET";
  journalAdd("[КНОПКА] SET");
  fsm = (fsm + 1) % 3;
  if (fsm == 1) journalAdd("[РЕЖИМ] fsm=1 — CC (запрос круиза)");
  else if (fsm == 2) journalAdd("[РЕЖИМ] fsm=2 — SL (запрос ограничителя)");
  else journalAdd("[РЕЖИМ] fsm=0 — OFF");
  sendCmd(0);
}

void pressRes(bool up) {
  lastCmdName = up ? "UP" : "DOWN";
  journalAdd(up ? "[КНОПКА] UP (RES+)" : "[КНОПКА] DOWN (RES-)");
  if (fsm == 0) {
    journalAdd("[TX] не отправлено — режим OFF, рез +/- не имеет смысла");
    reactState = "idle"; reactMsg = lastCmdName + " → режим OFF, команда не отправлена";
    return;
  }
  sendCmd(up ? 1 : 2);
}

// ===================== RX =====================
void handleFrame(const twai_message_t &m) {
  if (m.identifier != ID_KSM) return;      // разбираем только 35D
  if (m.data_length_code < 7) return;
  uint32_t now = millis();
  lastKsmMs = now; everKsm = true;

  uint8_t nb4 = m.data[4], nb5 = m.data[5], nb6 = m.data[6];
  bool ch4 = (!haveSnapshot || nb4 != snapB4);
  bool ch5 = (!haveSnapshot || nb5 != snapB5);

  // вспышка изменившихся битов (12 бит: b4.0..b4.7 -> 0..7, b5.0..b5.3 -> 8..11)
  flashMask = 0;
  if (haveSnapshot) {
    for (int i = 0; i < 8; i++)
      if (((nb4 ^ snapB4) >> i) & 1) flashMask |= (1UL << i);
    for (int i = 0; i < 4; i++)
      if (((nb5 ^ snapB5) >> i) & 1) flashMask |= (1UL << (8 + i));
  }
  flashUntilMs = now + 2000;

  // реакция на последнюю команду
  if (reactPending && (now - reactSinceMs) <= REACT_TIMEOUT) {
    uint32_t lat = now - reactSinceMs;
    String d;
    if (ch4) d = "b4 0x" + String(snapB4, HEX) + "→0x" + String(nb4, HEX);
    else d = "b4 без изменений";
    if (ch5) d += " · b5 0x" + String(snapB5, HEX) + "→0x" + String(nb5, HEX);
    else d += " · b5 без изменений";
    if (!haveSnapshot) d = "первый кадр 35D, сравнивать не с чем";
    reactState = "ok";
    reactMsg = lastCmdName + " → реакция через " + String(lat) + " мс: " + d;
    journalAdd("[РЕАКЦ] " + reactMsg);
    reactPending = false;
  }

  // журнал: пишем при изменении только байтов 4 и 5 (б6 — счётчик)
  if (haveSnapshot && (ch4 || ch5)) {
    journalAdd("[КП] 35D b4=0x" + String(nb4, HEX) + " биты " + bitList(nb4) +
               " | b5=0x" + String(nb5, HEX) + " биты " + bitList(nb5) +
               " | б6=0x" + String(nb6, HEX) + " (счётчик)");
  } else if (!haveSnapshot) {
    journalAdd("[КП] первый 35D: b4=0x" + String(nb4, HEX) + " b5=0x" + String(nb5, HEX) +
               " б6=0x" + String(nb6, HEX) + " (счётчик)");
  }

  snapB4 = nb4; snapB5 = nb5; curB4 = nb4; curB5 = nb5; curB6 = nb6;
  haveSnapshot = true;

  // сырой захват: пишем каждый 35D
  if (rawOn) {
    rawBuf[rawHead].ts = now;
    rawBuf[rawHead].dlc = m.data_length_code;
    for (int i = 0; i < m.data_length_code && i < 8; i++) rawBuf[rawHead].data[i] = m.data[i];
    rawHead = (rawHead + 1) % RAW_MAX;
    if (rawCount < RAW_MAX) rawCount++;
  }
}

String bitList(uint8_t v) {
  String s = "";
  bool first = true;
  for (int i = 0; i < 8; i++) if ((v >> i) & 1) {
    if (!first) s += ",";
    s += String(i); first = false;
  }
  if (first) s = "нет";
  return s;
}

// таймаут реакции — проверяется в loop()
void checkReactTimeout() {
  if (reactPending && (millis() - reactSinceMs) > REACT_TIMEOUT) {
    reactPending = false;
    reactState = "none";
    reactMsg = lastCmdName + " → реакции нет (" + String(REACT_TIMEOUT / 1000) + " с)";
    journalAdd("[РЕАКЦ] " + reactMsg);
  }
}

// ===================== СБОРКА ФАЙЛА ЖУРНАЛА =====================
String buildLogFile() {
  String out;
  out += "Круиз Гранта " FW_VERSION " — журнал\n";
  out += "сборка: " + String(__DATE__) + " | событий: " + String(eventCount) +
         " | строк: " + String(jCount) + " | RAW-кадров: " + String(rawCount) + "\n\n";
  for (int i = 0; i < jCount; i++) {
    int idx = (jHead - jCount + i + JOURNAL_MAX) % JOURNAL_MAX;
    out += journalLines[idx] + "\n";
  }
  out += "\n=== RAW-КАДРЫ (" + String(rawCount) + ", только 35D) ===\n";
  for (int i = 0; i < rawCount; i++) {
    int idx = (rawHead - rawCount + i + RAW_MAX) % RAW_MAX;
    out += "t=" + String(rawBuf[idx].ts / 1000.0, 3) + " 35D dl=" + String(rawBuf[idx].dlc) + ":";
    for (int b = 0; b < rawBuf[idx].dlc; b++) out += " " + String(rawBuf[idx].data[b], HEX);
    out += "\n";
  }
  return out;
}

// ===================== СТРАНИЦА =====================
const char PAGE_PROLOG[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Круиз Гранта — v3.6</title><style>
body{background:#0d0f12;color:#e8e8e8;font-family:sans-serif;margin:0;padding:12px}
h1{font-size:22px;margin:8px 0} .ver{color:#4ade80}
.meta{color:#9aa0a6;font-size:13px;margin-bottom:14px}
.tile{border:1px solid #3a3f46;border-radius:10px;padding:18px 0;text-align:center;font-size:18px;color:#9aa0a6;flex:1;cursor:pointer;user-select:none}
.tile.act{border-color:#e8e8e8;color:#fff;font-weight:bold}
.row{display:flex;gap:10px;margin:10px 0}
.big{background:#181c26;border:1px solid #2a2f3a;border-radius:10px;text-align:center;padding:22px 0;font-size:34px;color:#9aa0a6}
.wide{border:1px solid #3a3f46;border-radius:10px;padding:16px 0;text-align:center;font-size:18px;color:#9aa0a6;margin:10px 0}
.btn{border:1px solid #3a3f46;background:#20242b;color:#e8e8e8;border-radius:10px;padding:18px 0;text-align:center;font-size:18px;flex:1;cursor:pointer;user-select:none}
.react{border:1px solid #2a2f3a;border-radius:10px;padding:12px;margin:10px 0;font-size:14px;min-height:38px;background:#12151c}
.bits{border:1px solid #2a2f3a;border-radius:10px;padding:10px 12px;margin:10px 0;background:#12151c}
.bitshead{color:#9aa0a6;font-size:14px;margin-bottom:8px}
.brow{display:flex;align-items:center;gap:6px;margin:4px 0}
.blab{width:26px;color:#9aa0a6;font-size:13px}
.bhex{width:44px;color:#9aa0a6;font-size:13px}
.bit{flex:1;height:26px;border-radius:5px;background:#22262e;border:1px solid #333842;text-align:center;font-size:11px;line-height:26px;color:#6b7280}
.bit.on{background:#14532d;border-color:#166534;color:#bbf7d0}
.bit.flash{background:#7c2d12;border-color:#9a3412;color:#fed7aa}
.legend{color:#6b7280;font-size:11px;margin-top:8px}
.buttons{display:flex;gap:10px;margin:14px 0}
.logbox{background:#000;border-radius:10px;padding:10px;font-family:monospace;font-size:12px;color:#4ade80;white-space:pre-wrap;min-height:200px;max-height:420px;overflow-y:auto}
.foot{color:#9aa0a6;font-size:13px;margin:12px 0}
.otalink{color:#9aa0a6;font-size:13px;text-decoration:underline}
</style></head><body>
<h1>Круиз Гранта — <span class="ver" id="ver">v3.6</span></h1>
<div class="meta" id="meta">…</div>
<div class="row">
  <div class="tile" id="t0" onclick="setMode(0)">OFF</div>
  <div class="tile" id="t1" onclick="setMode(1)">CC</div>
  <div class="tile" id="t2" onclick="setMode(2)">SL</div>
</div>
<div class="big" id="speed">—<br><span style="font-size:15px">установленное значение, км/ч</span></div>
<div class="wide">ТОРМОЗ</div>
<div class="row">
  <div class="btn" onclick="cmd('set')">SET</div>
  <div class="btn" onclick="cmd('up')">RES+</div>
  <div class="btn" onclick="cmd('down')">RES-</div>
</div>
<div class="react" id="react">—</div>
<div class="bits">
  <div class="bitshead" id="bitshead">нет данных CAN</div>
  <div class="brow"><span class="blab">б4</span><span class="bhex" id="hex4">—</span><span class="bit" id="b40">b0</span><span class="bit" id="b41">b1</span><span class="bit" id="b42">b2</span><span class="bit" id="b43">b3</span><span class="bit" id="b44">b4</span><span class="bit" id="b45">b5</span><span class="bit" id="b46">b6</span><span class="bit" id="b47">b7</span></div>
  <div class="brow"><span class="blab">б5</span><span class="bhex" id="hex5">—</span><span class="bit" id="b50">b0</span><span class="bit" id="b51">b1</span><span class="bit" id="b52">b2</span><span class="bit" id="b53">b3</span><span class="bit" id="b54">b4</span><span class="bit" id="b55">b5</span><span class="bit" id="b56">b6</span><span class="bit" id="b57">b7</span></div>
  <div class="brow"><span class="blab">б6</span><span class="bhex" id="hex6">—</span><span class="bit" id="b60">b0</span><span class="bit" id="b61">b1</span><span class="bit" id="b62">b2</span><span class="bit" id="b63">b3</span><span class="bit" id="b64">b4</span><span class="bit" id="b65">b5</span><span class="bit" id="b66">b6</span><span class="bit" id="b67">b7</span></div>
  <div class="legend">б4: b0 — лампа круиза · b1 — лампа ограничителя · b6 — мигание · b7 — зелёная лампа · б6 — счётчик</div>
</div>
<div class="buttons">
  <a class="btn" href="/log" style="text-decoration:none">ЖУРНАЛ</a>
  <div class="btn" onclick="cmd('clear')">ОЧИСТИТЬ</div>
  <div class="btn" id="stopbtn" onclick="cmd('stop')">СТОП</div>
  <div class="btn" id="rawbtn" onclick="cmd('raw')">СЫРОЙ</div>
</div>
<div class="logbox" id="log">…</div>
<div class="foot">CAN: TX 4A2 / RX 35D · обновление раз в секунду</div>
<a class="otalink" href="/ota">прошивка (OTA)</a>
<script>
function cmd(o){fetch('/cmd?op='+o).then(r=>r.json()).then(update)}
function setMode(m){fetch('/mode?m='+m).then(r=>r.json()).then(update)}
function update(j){
  document.getElementById('meta').textContent=j.meta;
  document.getElementById('speed').innerHTML=(j.speed<0?'—':j.speed)+'<br><span style="font-size:15px">установленное значение, км/ч</span>';
  for(let i=0;i<3;i++)document.getElementById('t'+i).className='tile'+(j.fsm==i?' act':'');
  document.getElementById('react').textContent=j.react;
  document.getElementById('bitshead').textContent=j.bitshead;
  document.getElementById('hex4').textContent=j.h4;
  document.getElementById('hex5').textContent=j.h5;
  document.getElementById('hex6').textContent=j.h6;
  const bits=[j.b4,j.b5,j.b6],flash=j.flash;
  for(let r=0;r<3;r++)for(let b=0;b<8;b++){
    const el=document.getElementById('b'+r+b);
    let on=(bits[r]>>b)&1, fl=(flash>>(r*8+b))&1;
    el.className='bit'+(fl?' flash':on?' on':'');
  }
  document.getElementById('log').textContent=j.log;
  document.getElementById('stopbtn').textContent=j.logging?'СТОП':'ПУСК';
  document.getElementById('rawbtn').textContent=j.raw?'СЫРОЙ ВЫКЛ':'СЫРОЙ';
}
setInterval(()=>fetch('/status').then(r=>r.json()).then(update),1000);
fetch('/status').then(r=>r.json()).then(update);
</script></body></html>)HTML";

const char PAGE_OTA[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta charset="utf-8"><title>OTA</title></head><body style="background:#0d0f12;color:#e8e8e8;font-family:sans-serif">
<h2>Прошивка по OTA</h2><p>Выберите файл .bin и нажмите «Залить». Обновление займёт ~20 секунд, после плата перезагрузится.</p>
<form method="POST" action="/ota" enctype="multipart/form-data">
<input type="file" name="fw" accept=".bin"><br><br><button type="submit" style="padding:10px 24px">Залить</button></form>
<p><a href="/" style="color:#9aa0a6">← на главную</a></p></body></html>)HTML";

// ===================== HTTP =====================
void sendStatus() {
  String log;
  int shown = jCount < 20 ? jCount : 20;
  for (int i = 0; i < shown; i++) {
    int idx = (jHead - shown + i + JOURNAL_MAX) % JOURNAL_MAX;
    log += journalLines[idx] + "\n";
  }
  String meta = "сборка: " + String(__DATE__) + " | OTA-разделов: " + String(otaCount()) +
                " | журнал: " + String(eventCount) + " стр. | RAW: " + String(rawCount);
  String bh;
  if (!everKsm) bh = "нет данных CAN";
  else bh = "35D: обновлён " + String((millis() - lastKsmMs) / 1000) + " с назад";
  String j = "{\"meta\":\"" + esc(meta) + "\",\"fsm\":" + String(fsm) +
             ",\"speed\":-1,\"react\":\"" + esc(reactMsg) + "\"" +
             ",\"bitshead\":\"" + esc(bh) + "\",\"h4\":\"" + (everKsm ? hex2(curB4) : "—") +
             "\",\"h5\":\"" + (everKsm ? hex2(curB5) : "—") +
             "\",\"h6\":\"" + (everKsm ? hex2(curB6) : "—") +
             "\",\"b4\":" + String(curB4) + ",\"b5\":" + String(curB5) + ",\"b6\":" + String(curB6) +
             ",\"flash\":" + String((millis() < flashUntilMs) ? flashMask : 0UL) +
             ",\"log\":\"" + esc(log) + "\",\"logging\":" + String(logging ? 1 : 0) +
             ",\"raw\":" + String(rawOn ? 1 : 0) + "}";
  server.send(200, "application/json", j);
}

String esc(String s) {
  s.replace("\\", "\\\\"); s.replace("\"", "\\\"");
  s.replace("\n", "\\n"); s.replace("\r", "");
  return s;
}
String hex2(uint8_t v) { return "0x" + String(v < 16 ? "0" : "") + String(v, HEX); }
int otaCount() {
  esp_partition_iterator_t it = esp_partition_find(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_OTA, NULL);
  int n = 0; while (it) { n++; it = esp_partition_next(it); }
  esp_partition_iterator_release(it);
  return n;
}

void setupServer() {
  server.on("/", []() { server.send_P(200, "text/html", PAGE_PROLOG); });
  server.on("/status", []() { sendStatus(); });
  server.on("/mode", []() {
    int m = server.arg("m").toInt();
    if (m >= 0 && m <= 2) { fsm = m; journalAdd("[РЕЖИМ] fsm=" + String(fsm) + (fsm==0?" — OFF":fsm==1?" — CC":" — SL")); }
    sendStatus();
  });
  server.on("/cmd", []() {
    String op = server.arg("op");
    if (op == "set") pressSet();
    else if (op == "up") pressRes(true);
    else if (op == "down") pressRes(false);
    else if (op == "clear") {
      jHead = 0; jCount = 0; eventCount = 0;
      journalAdd("[ЖУРНАЛ] очищен");
    } else if (op == "stop") {
      logging = !logging;
      journalAdd(logging ? "[ЖУРНАЛ] запись ПУСК" : "[ЖУРНАЛ] запись СТОП");
    } else if (op == "raw") {
      rawOn = !rawOn;
      if (rawOn) { rawHead = 0; rawCount = 0; journalAdd("[ЖУРНАЛ] Сырой ВКЛ — буфер сброшен"); }
      else journalAdd("[ЖУРНАЛ] Сырой ВЫКЛ");
    }
    sendStatus();
  });
  server.on("/log", []() {
    server.sendHeader("Content-Disposition", "attachment; filename=granta_journal.txt");
    server.send(200, "text/plain", buildLogFile());
  });
  server.on("/ota", HTTP_GET, []() { server.send_P(200, "text/html", PAGE_OTA); });
  server.on("/ota", HTTP_POST, []() {
    server.send(200, "text/plain", "OK, перезагружаюсь…");
    delay(500);
    ESP.restart();
  }, []() {
    HTTPUpload &up = server.upload();
    if (up.status == UPLOAD_FILE_START) { Update.begin(UPDATE_SIZE_UNKNOWN); }
    else if (up.status == UPLOAD_FILE_WRITE) { Update.write(up.buf, up.currentSize); }
    else if (up.status == UPLOAD_FILE_END) { Update.end(true); }
  });
}

// ===================== SETUP / LOOP =====================
void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  journalAdd("Старт " FW_VERSION);

  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  g.rx_queue_len = 64;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();   // принимаем всё, разбор в коде
  twai_driver_install(&g, &t, &f);
  twai_start();

  setupServer();
  server.begin();
}

void loop() {
  server.handleClient();
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) handleFrame(m);
  checkReactTimeout();
  delay(2);
}
