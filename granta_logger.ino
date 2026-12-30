/*
 * Granta CAN probe v2.3
 * Плата: ESP32-S3, схема разделов: 8M with spiffs (3MB APP / 1.5MB SPIFFS)
 *
 * CAN: TX 4A2 (команды), RX 35D (приём)
 * Пины: GPIO17 = TX -> D трансивера SN65HVD230
 *       GPIO16 = RX <- R трансивера SN65HVD230
 *
 * Что изменилось в v2.3 (диагностика проблемы приёма):
 *  1. Фильтр приёма открыт наглухо (принимаем ВСЕ кадры) — чтобы выяснить,
 *     теряется 35D из-за фильтра или кадр не доходит до контроллера.
 *  2. Приём опрашивается в каждом обороте loop(): счётчик всех принятых кадров,
 *     лог каждого нового ID (до 60 уникальных), периодика раз в секунду.
 *  3. Детектор 35D: если 0x35D приходил за последние 5 с — статус "35D есть".
 *  4. Всё прежнее сохранено: прогон только по кнопке, "Стоп" работает всегда,
 *     фон 00 20 84 (100 мс), /dl отдаёт файл, OTA на два раздела.
 */

#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <esp_partition.h>
#include "driver/twai.h"
#include <set>

#define RX_PIN GPIO_NUM_16
#define TX_PIN GPIO_NUM_17
#define AP_SSID "CanGR"
#define AP_PASS "12345678"

WebServer server(80);

// ---------------- журнал ----------------
std::vector<String> logLines;
static void addLog(const String& s) {
  logLines.push_back("[" + String("T+") + String(millis()) + "] " + s);
  if (logLines.size() > 400) logLines.erase(logLines.begin(), logLines.begin() + 100);
}
static String hex2(uint8_t v) { String s(v, HEX); if (s.length() < 2) s = "0" + s; s.toUpperCase(); return s; }
static String hexId(uint32_t id) { String s = String(id, HEX); s.toUpperCase(); return s; }

// ---------------- CAN ----------------
static uint32_t txErr = 0;
static uint32_t lastTxWarn = 0;
static bool txErrExplained = false;

static bool send4A2(const uint8_t d[8]) {
  twai_message_t m;
  m.identifier = 0x4A2; m.extd = 0; m.rtr = 0; m.data_length_code = 8;
  for (int i = 0; i < 8; i++) m.data[i] = d[i];
  esp_err_t e = twai_transmit(&m, pdMS_TO_TICKS(20));
  if (e != ESP_OK) {
    txErr++;
    if (!txErrExplained) {
      txErrExplained = true;
      addLog("[TX] ошибка передачи: шина не отвечает (ACK нет; на столе без машины это норма)");
    } else if (millis() - lastTxWarn > 3000) {
      lastTxWarn = millis();
      addLog("[TX] шина всё ещё не отвечает (" + String(txErr) + " попыток)");
    }
    return false;
  }
  txErr = 0;
  return true;
}

static String frameHex(const uint8_t d[8]) {
  String s;
  for (int i = 0; i < 8; i++) { if (i) s += " "; s += hex2(d[i]); }
  return s;
}

// ---------------- приём (открытый фильтр, диагностика) ----------------
static uint32_t rxTotal = 0;
static uint32_t lastRxId = 0, last35D = 0;
static std::set<uint32_t> seenIds;

static void pumpRx() {
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {
    rxTotal++;
    lastRxId = m.identifier;
    if (m.identifier == 0x35D) last35D = millis();
    if (seenIds.find(m.identifier) == seenIds.end() && seenIds.size() < 60) {
      seenIds.insert(m.identifier);
      addLog("[RX] новый ID 0x" + hexId(m.identifier) + " (всего " + String(rxTotal) + ")");
    }
  }
}

static bool hb35D() { return last35D && (millis() - last35D < 5000); }

// ---------------- фон ----------------
static const uint8_t BG[8] = {0x00, 0x20, 0x84, 0x00, 0x00, 0x00, 0x00, 0x00};
static bool bgOn = true;
static uint32_t lastBg = 0;
static const uint32_t BG_PERIOD_MS = 100;

// ---------------- таблица тестов (39 шагов) ----------------
// TBL из логов: {0x84, 0xC8, 0x1C, 0x50}, XOR 0x40 по чётности байта 1.
// Первый SET: 40 / 10 / 45 — подтверждён на 194 кадрах, зашит как есть.
static const uint8_t TBL[4] = {0x84, 0xC8, 0x1C, 0x50};

struct Step {
  const char* name;   // подпись для журнала
  uint8_t b0, b1;     // байты 0 и 1
  int  repeats;       // 2 или 3 повтора
  bool silence;       // шаг-тишина (T9)
  bool isSet;         // фиксированный байт 2 = 0x45 (SET)
  int  tblIdx;        // >=0: фикс. индекс TBL; -1: авто по чётности b1
};

// T0: базовые лампы; T1-T4: подкоды в круизе; T5a-l: 40 с разными TBL;
// T6: SET; T7a-d: подкоды в ограничителе; T8a-l: 80 с разными TBL;
// T9: тишина 10 с; T10: возврат к фону.
static const Step STEPS[39] = {
  {"T0a 60=40 сам: лампа круиза?",      0x40, 0x20, 3, false, false,  0},
  {"T0b 60=80 сам: лампа ограничителя?",0x80, 0x20, 3, false, false,  0},
  {"T0c 60=00 сам: сброс ламп?",        0x00, 0x20, 3, false, false,  0},
  {"T1 40/21 RES+?",                    0x40, 0x21, 3, false, false, -1},
  {"T2 40/25 RES-?",                    0x40, 0x25, 3, false, false, -1},
  {"T3 40/29 SET?",                     0x40, 0x29, 3, false, false, -1},
  {"T4 40/2D ?",                        0x40, 0x2D, 3, false, false, -1},
  {"T5a 40/21 TBL0",                    0x40, 0x21, 2, false, false,  0},
  {"T5b 40/21 TBL1",                    0x40, 0x21, 2, false, false,  1},
  {"T5c 40/21 TBL2",                    0x40, 0x21, 2, false, false,  2},
  {"T5d 40/25 TBL0",                    0x40, 0x25, 2, false, false,  0},
  {"T5e 40/25 TBL1",                    0x40, 0x25, 2, false, false,  1},
  {"T5f 40/25 TBL2",                    0x40, 0x25, 2, false, false,  2},
  {"T5g 40/29 TBL0",                    0x40, 0x29, 2, false, false,  0},
  {"T5h 40/29 TBL1",                    0x40, 0x29, 2, false, false,  1},
  {"T5i 40/29 TBL2",                    0x40, 0x29, 2, false, false,  2},
  {"T5j 40/2D TBL0",                    0x40, 0x2D, 2, false, false,  0},
  {"T5k 40/2D TBL1",                    0x40, 0x2D, 2, false, false,  1},
  {"T5l 40/2D TBL2",                    0x40, 0x2D, 2, false, false,  2},
  {"T6a SET 40/10/45",                  0x40, 0x10, 3, false, true,  -1},
  {"T6b SET повтор",                    0x40, 0x10, 3, false, true,  -1},
  {"T7a 80/21 RES+? (огранич.)",        0x80, 0x21, 3, false, false, -1},
  {"T7b 80/25 RES-? (огранич.)",        0x80, 0x25, 3, false, false, -1},
  {"T7c 80/29 SET? (огранич.)",         0x80, 0x29, 3, false, false, -1},
  {"T7d 80/2D ? (огранич.)",            0x80, 0x2D, 3, false, false, -1},
  {"T8a 80/21 TBL0",                    0x80, 0x21, 2, false, false,  0},
  {"T8b 80/21 TBL1",                    0x80, 0x21, 2, false, false,  1},
  {"T8c 80/21 TBL2",                    0x80, 0x21, 2, false, false,  2},
  {"T8d 80/25 TBL0",                    0x80, 0x25, 2, false, false,  0},
  {"T8e 80/25 TBL1",                    0x80, 0x25, 2, false, false,  1},
  {"T8f 80/25 TBL2",                    0x80, 0x25, 2, false, false,  2},
  {"T8g 80/29 TBL0",                    0x80, 0x29, 2, false, false,  0},
  {"T8h 80/29 TBL1",                    0x80, 0x29, 2, false, false,  1},
  {"T8i 80/29 TBL2",                    0x80, 0x29, 2, false, false,  2},
  {"T8j 80/2D TBL0",                    0x80, 0x2D, 2, false, false,  0},
  {"T8k 80/2D TBL1",                    0x80, 0x2D, 2, false, false,  1},
  {"T8l 80/2D TBL2",                    0x80, 0x2D, 2, false, false,  2},
  {"T9 ТИШИНА 10 с",                    0x00, 0x00, 0, true,  false, -1},
  {"T10 возврат к фону 00/20",          0x00, 0x20, 3, false, false,  0},
};
static const int N_STEPS = 39;

// ---------------- машина состояния прогона ----------------
static const uint32_t CMD_GAP_MS   = 250;    // между повторами внутри шага
static const uint32_t STAGE_GAP_MS = 5000;   // между шагами
static const uint32_t SILENCE_MS   = 10000;  // T9

static bool     running = false;
static int      stepIdx = 0;
static int      repIdx  = 0;
static uint32_t phaseStart = 0;

static uint8_t byte2For(const Step& s) {
  if (s.isSet) return 0x45;                              // подтверждённый SET
  int i = (s.tblIdx >= 0) ? s.tblIdx : (stepIdx % 4);    // авто-правило: индекс по шагу
  uint8_t b2 = TBL[i & 3];
  if ((s.b1 & 1) == 0) b2 ^= 0x40;                       // знак по чётности счётчика
  return b2;
}

static void sendStep(const Step& s) {
  uint8_t f[8] = {s.b0, s.b1, byte2For(s), 0x00, 0x00, 0x00, 0x00, 0x00};
  send4A2(f);
  addLog(String("[TX] 4A2: ") + frameHex(f) + "  <- " + s.name);
}

static void nextStep() {
  stepIdx++;
  repIdx = 0;
  phaseStart = millis();
  if (stepIdx >= N_STEPS) {
    running = false;
    addLog("=== ПРОГОН ЗАВЕРШЁН ===");
    return;
  }
  addLog(String("=== Шаг ") + (stepIdx + 1) + "/" + N_STEPS + ": " + STEPS[stepIdx].name + " ===");
}

static void startRun() {
  if (running) return;
  running = true; stepIdx = 0; repIdx = 0; phaseStart = millis();
  addLog("=== ПРОГОН ЗАПУЩЕН (шаг 1/39) ===");
}
static void stopRun() {
  if (!running) return;
  running = false;
  addLog("=== ПРОГОН ОСТАНОВЛЕН ПО КНОПКЕ ===");
}

// ---------------- OTA ----------------
static int otaPartitions() {
  int n = 0;
  if (esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, nullptr)) n++;
  if (esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_1, nullptr)) n++;
  return n;
}

// ---------------- веб ----------------
static const char PAGE_TOP[] = R"HTML(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Granta CAN probe v2.3</title><style>
body{background:#000;color:#39ff7a;font-family:monospace;margin:12px}
h1{color:#39ff7a;font-size:1.4em} h1 span{color:#7cffb0}
a.b{display:inline-block;background:#4a4a4a;color:#eee;text-decoration:none;
padding:14px 18px;margin:4px;border-radius:6px;font-size:1.05em}
#log{background:#111;border:1px solid #333;padding:8px;min-height:260px;
white-space:pre-wrap;overflow-y:auto;max-height:60vh;font-size:13px}
.sub{color:#9ab}.hb{color:#ffd24a}
</style></head><body>
<h1>Granta CAN probe <span>v2.3</span></h1>
<a class="b" href="/run">Прогнать все тесты</a><a class="b" href="/stop">Стоп</a><br>
<a class="b" href="/bg">Фон вкл/выкл</a><a class="b" href="/clear">Очистить</a><br>
<a class="b" href="/dl">Скачать лог</a><a class="b" href="/upd">Прошивка (OTA)</a><br>
)HTML";

static const char PAGE_UPD[] = R"HTML(
<h3>Прошивка (OTA)</h3>
<p>Выберите файл .bin и нажмите загрузить.</p>
<form method="POST" action="/update" enctype="multipart/form-data">
<input type="file" name="firmware" accept=".bin">
<input type="submit" value="Загрузить">
</form><p><a href="/">Назад</a></p>
)HTML";

static String statusLine() {
  String s = "Фон: ";
  s += (bgOn ? "вкл" : "выкл");
  s += ", период 100 мс | журнал: " + String(logLines.size()) + " стр. | OTA-разделов: " + String(otaPartitions());
  s += "<br>Прогон: <b>простой</b> — тесты запускаются кнопкой";
  return s;
}

static String hbLine() {
  return String(hb35D() ? "<span class='hb'>35D есть</span>" : "35D нет");
}

static String logText() {
  String s;
  for (auto& l : logLines) { s += l; s += "\n"; }
  return s;
}

static void handleRoot() {
  String p = PAGE_TOP;
  p += statusLine() + "<br>" + hbLine() +
       "<div id='log'></div>"
       "<p class='sub'>CAN: TX 4A2 / RX 35D · обновление раз в секунду</p>"
       "<script>setInterval(async()=>{try{const r=await fetch('/api');"
       "document.getElementById('log').textContent=await r.text();}catch(e){}},1000);"
       "fetch('/api').then(r=>r.text()).then(t=>{document.getElementById('log').textContent=t;});</script>"
       "</body></html>";
  server.send(200, "text/html; charset=utf-8", p);
}

static void handleApi() {
  String s = statusLine() + "\n" + hbLine() + "\n" + logText();
  server.send(200, "text/plain; charset=utf-8", s);
}

static void handleDl() {
  String s = "=== Granta CAN probe v2.3, журнал ===\n" + logText() + "=== КОНЕЦ ===\n";
  server.sendHeader("Content-Disposition", "attachment; filename=\"granta_log.txt\"");
  server.send(200, "text/plain; charset=utf-8", s);
}

// OTA-загрузка
static void otaUpload() {
  HTTPUpload& up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    addLog("[OTA] началась загрузка: " + up.filename);
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) addLog("[OTA] не смог начать Update");
  } else if (up.status == UPLOAD_FILE_WRITE) {
    size_t w = Update.write(up.buf, up.currentSize);
    if (w != up.currentSize) addLog("[OTA] ошибка записи");
  } else if (up.status == UPLOAD_FILE_END) {
    if (Update.end(true)) addLog("[OTA] образ принят, перезагрузка...");
    else addLog("[OTA] ошибка: " + String(Update.errorString()));
  }
}

static void handleUpdateDone() {
  server.sendHeader("Connection", "close");
  bool ok = !Update.hasError();
  server.send(ok ? 200 : 500, "text/plain; charset=utf-8", ok ? "OK, перезагрузка" : "FAIL");
  if (ok) { delay(1500); ESP.restart(); }
}

// ---------------- setup ----------------
void setup() {
  Serial.begin(115200);
  delay(200);
  addLog("=== granta_can_probe v2.3, старт ===");

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  addLog("AP: " + String(AP_SSID) + ", веб на http://192.168.4.1/");

  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(TX_PIN, RX_PIN, TWAI_MODE_NORMAL);
  g.rx_queue_len = 30;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  // Фильтр открыт наглухо: все биты "не проверять" -> принимаем всё.
  twai_filter_config_t f;
  f.acceptance_code = 0;
  f.acceptance_mask = 0xFFFFFFFF;
  f.single_filter = true;

  if (twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK) {
    addLog("TWAI: OK, 500 kbit/s");
  } else {
    addLog("TWAI: ОШИБКА инициализации");
  }

  server.on("/", handleRoot);
  server.on("/api", HTTP_GET, handleApi);
  server.on("/run", [](){ startRun(); server.sendHeader("Location", "/"); server.send(302, "text/plain", ""); });
  server.on("/stop", [](){ stopRun(); server.sendHeader("Location", "/"); server.send(302, "text/plain", ""); });
  server.on("/bg", [](){ bgOn = !bgOn; addLog(String("[ФОН] ") + (bgOn ? "вкл" : "выкл"));
                          server.sendHeader("Location", "/"); server.send(302, "text/plain", ""); });
  server.on("/clear", [](){ logLines.clear(); addLog("[ЖУРНАЛ] очищен");
                            server.sendHeader("Location", "/"); server.send(302, "text/plain", ""); });
  server.on("/dl", HTTP_GET, handleDl);
  server.on("/upd", [](){ server.send(200, "text/html; charset=utf-8", PAGE_TOP + PAGE_UPD + "</body></html>"); });
  server.on("/update", HTTP_POST, handleUpdateDone, otaUpload);
  server.onNotFound([](){ server.sendHeader("Location", "/"); server.send(302, "text/plain", ""); });
  server.begin();
  addLog("Веб: OK. Прогон ждёт кнопки.");
}

void loop() {
  server.handleClient();
  pumpRx();

  uint32_t now = millis();

  // приём: периодика раз в секунду
  static uint32_t lastRxLog = 0;
  if (now - lastRxLog >= 1000) {
    lastRxLog = now;
    if (rxTotal > 0)
      addLog("[RX] всего " + String(rxTotal) + ", посл. 0x" + hexId(lastRxId) +
             ", 35D " + (hb35D() ? "есть" : "нет"));
  }

  // фон (глушим только на T9)
  bool silenceNow = running && STEPS[stepIdx].silence;
  if (bgOn && !silenceNow && now - lastBg >= BG_PERIOD_MS) {
    lastBg = now;
    send4A2(BG);
  }

  // прогон: неблокирующая машина состояний
  if (running) {
    const Step& s = STEPS[stepIdx];
    if (s.silence) {
      if (now - phaseStart >= SILENCE_MS) nextStep();
    } else {
      uint32_t gap = (repIdx < s.repeats - 1) ? CMD_GAP_MS : STAGE_GAP_MS;
      if (now - phaseStart >= gap) {
        if (repIdx < s.repeats) { sendStep(s); repIdx++; phaseStart = now; }
        else nextStep();
      }
    }
  }
}
