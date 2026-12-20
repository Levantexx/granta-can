/*
 * ============================================================
 *  Granta CC 2.10 — эмулятор круиз-контроля / SL (ESP32 + TWAI)
 *  База: 2.9. Исправление сборки CI: canSend теперь возвращает
 *  bool, прототипы вынесены в начало, порядок функций не важен.
 *
 *  Каналы:
 *   - Слот  : периодический кадр 4A2, маска кнопок в d1 (уровень)
 *   - Пакет : настоящий пакет DLL, 16 байтов -> два кадра 4A2
 *             (кадр1 + 500 мкс + кадр2), CRC = 0x10000 - сумма 14 б.
 *
 *  Клавиши (по логам и мануалу Гранта ФЛ):
 *   Клавиша A: нажать  = 0A 06 FF  (CC, круиз)
 *              отпустить = 0A 00 00
 *   Клавиша B: нажать  = 0D 06 FF  (SL, ограничитель)
 *              отпустить = 0D 00 00
 *   Пакет 42: 0A 42 07 xx (динамика xx, поле ввода)
 *   Пакет E3: FF FF FF
 *
 *  Лампы (кадр 35D, байт d4):
 *   0x80 — круиз включён (жёлтая)   0x40 — SL
 *   зелёная (уставка) — бит неизвестен, панель показывает весь d4 в hex
 * ============================================================
 */

#include <WiFi.h>
#include <WebServer.h>
#include <SPIFFS.h>
#include "driver/twai.h"

// ------------------- прототипы (порядок функций не важен) -------------------
bool    canSend(uint32_t id, const uint8_t *data, uint8_t len);
void    pktSend(uint8_t type, const uint8_t body[8], uint8_t dyn11);
void    slotSendNow();
void    cfgSave();
void    cfgLoad();
void    logLine(const char *dir, uint32_t id, const uint8_t *d, uint8_t len);
void    handleRoot();
void    handleAct();
void    handleCfg();
void    handleLog();
void    handleLogDown();

// ------------------- пины и константы -------------------
#define CAN_TX_PIN     27
#define CAN_RX_PIN     26
#define CRUISE_ID      0x4A2
#define AP_SSID        "GrantaCC"
#define AP_PASS        "granta2024"
#define LOG_RAM_SIZE   16384
#define LOG_FILE       "/log.txt"

// тела пакетов (байты 6..13 кадра-сборки)
static const uint8_t BODY_A_PRESS[8] = {0x05,0x2F,0x00,0x0A,0x06,0xFF,0xAA,0xAA};
static const uint8_t BODY_A_REL  [8] = {0x05,0x2F,0x00,0x0A,0x00,0x00,0xAA,0xAA};
static const uint8_t BODY_B_PRESS[8] = {0x05,0x2F,0x00,0x0D,0x06,0xFF,0xAA,0xAA};
static const uint8_t BODY_B_REL  [8] = {0x05,0x2F,0x00,0x0D,0x00,0x00,0xAA,0xAA};
static const uint8_t BODY_VAL    [8] = {0x05,0x2F,0x00,0x42,0x07,0x00,0xAA,0xAA};
static const uint8_t BODY_E3     [8] = {0x05,0x2F,0xFF,0xFF,0xFF,0xAA,0xAA,0xAA};

// ------------------- конфиг -------------------
struct Cfg {
  uint8_t  slotEn;     // слот вкл/выкл
  uint8_t  pktEn;      // пакеты вкл/выкл
  uint8_t  fmtA;       // формат A (кнопка в d1)
  uint16_t periodMs;   // период слота
};
Cfg cfg = { 1, 1, 1, 100 };

// ------------------- состояние -------------------
volatile uint8_t  slotMask    = 0x00;   // маска удерживаемых клавиш (A=0x01, B=0x04)
volatile uint8_t  lampD4      = 0x00;   // d4 из 35D
volatile uint8_t  lampD5      = 0x00;   // d5 из 35D
volatile uint32_t rx2DEcount  = 0;
volatile uint32_t rx35Dcount  = 0;
volatile uint32_t echoCount   = 0;
volatile uint32_t pktCount    = 0;
volatile uint32_t pktFail     = 0;
volatile uint32_t txCount     = 0;
uint8_t  lastTxPkt[16];
bool     lastTxValid = false;

// ОЗУ-лог: кольцевой буфер, при заполнении — сброс в SPIFFS
static char    logBuf[LOG_RAM_SIZE];
static size_t  logHead = 0;
static bool    logWrapped = false;
static uint32_t logDropped = 0;

WebServer server(80);

// ------------------- лог -------------------
void logFlushToFile() {
  File f = SPIFFS.open(LOG_FILE, FILE_APPEND);
  if (!f) return;
  if (logWrapped) f.write((const uint8_t*)(logBuf + logHead), LOG_RAM_SIZE - logHead);
  f.write((const uint8_t*)logBuf, logHead);
  f.close();
  logHead = 0;
  logWrapped = false;
}

void logLine(const char *dir, uint32_t id, const uint8_t *d, uint8_t len) {
  char line[80];
  int n = snprintf(line, sizeof(line), "%lu,%s,%lX,8,%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X\r\n",
                   (unsigned long)millis(), dir, (unsigned long)id,
                   d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
  if (n + logHead >= LOG_RAM_SIZE) {
    if (logWrapped) logDropped += LOG_RAM_SIZE;
    logWrapped = true;
  }
  if (logWrapped) { logFlushToFile(); }
  memcpy(logBuf + logHead, line, n);
  logHead += n;
}

// ------------------- CAN TX/RX -------------------
bool canSend(uint32_t id, const uint8_t *data, uint8_t len) {
  twai_message_t m;
  memset(&m, 0, sizeof(m));
  m.identifier = id;
  m.extd = 0;
  m.rtr = 0;
  m.data_length_code = len;
  memcpy(m.data, data, len);
  bool ok = (twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK);
  if (ok) {
    txCount++;
    if (id == CRUISE_ID) logLine("TX", id, data, len);
  }
  return ok;
}

void slotSendNow() {
  uint8_t d[8] = {0x00, slotMask, 0, 0, 0, 0, 0, 0};
  canSend(CRUISE_ID, d, 8);
}

// пакет DLL: 16 байтов -> два кадра 4A2 с паузой 500 мкс
void pktSend(uint8_t type, const uint8_t body[8], uint8_t dyn11) {
  uint8_t pkt[16];
  memset(pkt, 0, 4);
  pkt[4] = 0x07;
  pkt[5] = type;
  memcpy(pkt + 6, body, 8);
  if (type == 0xE0 && body[3] == 0x42) pkt[11] = dyn11;
  uint32_t s = 0;
  for (int i = 0; i < 14; i++) s += pkt[i];
  uint16_t c = (uint16_t)(0x10000u - s);
  pkt[14] = (uint8_t)(c >> 8);
  pkt[15] = (uint8_t)(c & 0xFF);
  memcpy(lastTxPkt, pkt, 16);
  lastTxValid = true;
  if (!pktOn()) { return; }
  if (!canSend(CRUISE_ID, pkt, 8)) { pktFail++; return; }
  delayMicroseconds(500);
  if (!canSend(CRUISE_ID, pkt + 8, 8)) { pktFail++; return; }
  pktCount++;
}

bool pktOn() { return cfg.pktEn != 0; }

// ------------------- веб-обработчики -------------------
void handleAct() {
  String k = server.arg("k");
  if (k == "A1") {
    slotMask |= 0x01;
    if (cfg.pktEn) pktSend(0xE0, BODY_A_PRESS, 0);
    server.send(200, "text/plain", "A press");
  } else if (k == "A0") {
    slotMask &= (uint8_t)~0x01;
    if (cfg.pktEn) pktSend(0xE0, BODY_A_REL, 0);
    server.send(200, "text/plain", "A release");
  } else if (k == "B1") {
    slotMask |= 0x04;
    if (cfg.pktEn) pktSend(0xE0, BODY_B_PRESS, 0);
    server.send(200, "text/plain", "B press");
  } else if (k == "B0") {
    slotMask &= (uint8_t)~0x04;
    if (cfg.pktEn) pktSend(0xE0, BODY_B_REL, 0);
    server.send(200, "text/plain", "B release");
  } else if (k == "val") {
    uint8_t v = (uint8_t)strtol(server.arg("v").c_str(), 0, 16);
    uint8_t body[8]; memcpy(body, BODY_VAL, 8); body[5] = v;
    if (cfg.pktEn) pktSend(0xE0, body, v);
    server.send(200, "text/plain", "val sent");
  } else if (k == "e3") {
    if (cfg.pktEn) pktSend(0xE3, BODY_E3, 0);
    server.send(200, "text/plain", "e3 sent");
  } else {
    server.send(400, "text/plain", "bad key");
  }
}

void handleCfg() {
  if (server.hasArg("slot"))  cfg.slotEn  = server.arg("slot").toInt() ? 1 : 0;
  if (server.hasArg("pkt"))   cfg.pktEn   = server.arg("pkt").toInt() ? 1 : 0;
  if (server.hasArg("fmtA"))  cfg.fmtA    = server.arg("fmtA").toInt() ? 1 : 0;
  if (server.hasArg("period")) {
    int p = server.arg("period").toInt();
    if (p >= 10 && p <= 1000) cfg.periodMs = (uint16_t)p;
  }
  cfgSave();
  server.send(200, "text/plain", "ok");
}

void handleLog() {
  String s = "";
  if (logWrapped) {
    s.reserve(LOG_RAM_SIZE - logHead + logHead);
    s.concat(String(logBuf + logHead, LOG_RAM_SIZE - logHead));
  }
  s.concat(String(logBuf, logHead));
  s += String("dropped=") + logDropped + "\r\n";
  server.send(200, "text/csv", s);
}

void handleLogDown() {
  File f = SPIFFS.open(LOG_FILE, FILE_READ);
  if (!f) { server.send(200, "text/plain", "no file"); return; }
  String hdr = "attachment; filename=granta_log_esp32.csv";
  server.sendHeader("Content-Disposition", hdr);
  server.streamFile(f, "text/csv");
  f.close();
}

void handleRoot() {
  String p = PAGE_HTML;
  p.replace("%D4%", String(lampD4, HEX));
  p.replace("%D5%", String(lampD5, HEX));
  p.replace("%SLOT%", cfg.slotEn ? "ВКЛ" : "выкл");
  p.replace("%PKT%", cfg.pktEn ? "ВКЛ" : "выкл");
  p.replace("%PER%", String(cfg.periodMs));
  p.replace("%TX%", String(txCount));
  p.replace("%PKTC%", String(pktCount));
  p.replace("%ECHO%", String(echoCount));
  p.replace("%35D%", String(rx35Dcount));
  p.replace("%2DE%", String(rx2DEcount));
  server.send(200, "text/html", p);
}

// страница (компактная, все переключатели и кнопки на одной)
const char PAGE_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html><html><head><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<title>Granta CC 2.10</title><style>
body{background:#111;color:#ddd;font-family:sans-serif;margin:10px}
button{margin:4px;padding:12px 18px;font-size:16px;border-radius:8px;border:0;background:#2a4a8f;color:#fff}
button.off{background:#555}
.tg{display:inline-block;margin:6px;padding:8px 14px;border-radius:8px;background:#333}
.on{background:#1f7a33}.off{background:#7a1f1f}
#d4{font-size:28px;font-weight:bold;color:#ffd24d}
small{color:#888}
</style></head><body>
<h2>Granta CC 2.10</h2>
<div>Лампы 35D: d4=<span id=d4>%D4%</span> d5=%D5% <small>(0x80 круиз жёлт / 0x40 SL; зелёная — смотрим весь байт)</small></div>
<hr>
<h3>Клавиши</h3>
<button onclick="f('A1')">Клавиша A: НАЖАТЬ (CC)</button>
<button onclick="f('A0')">Клавиша A: ОТПУСТИТЬ</button><br>
<button onclick="f('B1')">Клавиша B: НАЖАТЬ (SL)</button>
<button onclick="f('B0')">Клавиша B: ОТПУСТИТЬ</button>
<h3>Доп. пакеты</h3>
<button onclick="f('val&v='+document.getElementById('vv').value)">Пакет 42 (значение)</button>
<input id=vv value="00" size=4>
<button onclick="f('e3')">Пакет E3</button>
<h3>Каналы</h3>
<div class=tg id=tslot onclick="cf('slot',%SLOT2%)">Слот: %SLOT%</div>
<div class=tg id=tpkt onclick="cf('pkt',%PKT2%)">Пакет: %PKT%</div>
<div>Период слота, мс: <input id=per value="%PER%" size=5>
<button onclick="cf('period',document.getElementById('per').value)">задать</button></div>
<h3>Счётчики</h3>
<div>TX 4A2: %TX% | пакетов: %PKTC% | эхо 4A2: %ECHO% | 35D: %35D% | 2DE: %2DE%</div>
<p><a href="/log">Скачать лог (файл)</a> | <a href="/live">Свежая часть лога</a></p>
<script>
function f(k){fetch('/act?k='+k).then(r=>r.text()).then(t=>{setTimeout(()=>location.reload(),120)});}
function cf(k,v){fetch('/cfg?'+k+'='+v).then(r=>r.text()).then(t=>{setTimeout(()=>location.reload(),120)});}
</script></body></html>
)HTML";

// ------------------- конфиг SPIFFS -------------------
void cfgSave() {
  File f = SPIFFS.open("/cfg.txt", FILE_WRITE);
  if (!f) return;
  f.printf("%u %u %u %u\n", cfg.slotEn, cfg.pktEn, cfg.fmtA, cfg.periodMs);
  f.close();
}

void cfgLoad() {
  File f = SPIFFS.open("/cfg.txt", FILE_READ);
  if (!f) return;
  unsigned a,b,c,d;
  if (fscanf((FILE*)f, "%u %u %u %u", &a,&b,&c,&d) == 4) {
    cfg.slotEn = a; cfg.pktEn = b; cfg.fmtA = c; cfg.periodMs = d;
  }
  f.close();
}

// ------------------- RX-диспетчер -------------------
void rxDispatch(const twai_message_t &m) {
  if (m.identifier == 0x35D) {
    lampD4 = m.data[4];
    lampD5 = m.data[5];
    rx35Dcount++;
    logLine("RX", m.identifier, m.data, 8);
  } else if (m.identifier == 0x2DE) {
    rx2DEcount++;
    // 2DE не логируем целиком — слишком шумный, только счётчик
  } else if (m.identifier == CRUISE_ID) {
    // эхо своих кадров: сверяем с последним отправленным пакетом/слотом
    if (lastTxValid) {
      bool isEcho = false;
      if (!memcmp(m.data, lastTxPkt, 8) || !memcmp(m.data, lastTxPkt + 8, 8)) isEcho = true;
      uint8_t slotF[8] = {0x00, slotMask, 0,0,0,0,0,0};
      if (!memcmp(m.data, slotF, 8)) isEcho = true;
      if (isEcho) { echoCount++; return; }
    }
    logLine("RX", m.identifier, m.data, 8);
  }
}

// ------------------- setup / loop -------------------
void setup() {
  Serial.begin(115200);
  delay(300);
  if (!SPIFFS.begin(true)) Serial.println("SPIFFS fail");
  cfgLoad();

  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t fl = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  twai_driver_install(&g, &t, &fl);
  twai_start();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);

  server.on("/", handleRoot);
  server.on("/act", handleAct);
  server.on("/cfg", handleCfg);
  server.on("/log", handleLog);
  server.on("/down", handleLogDown);
  server.begin();

  Serial.println("Granta CC 2.10 started");
}

void loop() {
  server.handleClient();

  // приём
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {
    rxDispatch(m);
  }

  // слот
  static uint32_t lastSlot = 0;
  uint32_t now = millis();
  if (cfg.slotEn && now - lastSlot >= cfg.periodMs) {
    lastSlot = now;
    slotSendNow();
  }

  // автосброс лога на SPIFFS при заполнении
  static uint32_t lastFlush = 0;
  if (logWrapped && millis() - lastFlush > 2000) {
    lastFlush = millis();
    logFlushToFile();
  }
}
