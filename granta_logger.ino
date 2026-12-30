/* ============================================================
   Granta CAN probe v2.4
   ESP32-S3 + SN65HVD230 (TX=GPIO16, RX=GPIO17), 500 kbit/s
   Точка доступа: CanGR, веб-интерфейс: http://192.168.4.1/

   v2.4 (главное):
   - логируется СОДЕРЖИМОЕ кадров: новый ID - строка целиком;
     изменение байтов уже известного ID - строка "старое -> новое"
     (троттлинг 300 мс на каждый ID, чтобы журнал не тонул в
     счётчиках скорости/одометра, которые меняются постоянно)
   - это и есть A/B-метод: прогон в покое = эталон, прогон тестов =
     сравнение. Реакция ЭБУ на SET/подкоды ищется в строках "->"
   - пины TX=16 / RX=17 (под фактическую разводку)
   - чётность под кода - отдельное поле inv в шаге (инверсия только T8)
   - форма OTA в единственном экземпляре (кнопка -> /upd)
   - "Очистить" сбрасывает журнал И счётчики RX
   - приём открыт наглухо; ошибки TX: первая подробно, далее раз в 3 с
   - автостарта нет: прогон только кнопкой; "Стоп" мгновенный (millis)
   - "Скачать лог" отдаёт granta_log.txt (attachment, utf-8)
   ============================================================ */

#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <driver/twai.h>

/* ---------- ПИНЫ (фактическая разводка) ---------- */
static const int PIN_CAN_TX = 16;   /* передача  -> нога D трансивера */
static const int PIN_CAN_RX = 17;   /* приём     <- нога R трансивера */

/* ---------- ВРЕМЕНА ---------- */
static const uint32_t CMD_GAP_MS    = 250;    // между повторами внутри шага
static const uint32_t STAGE_GAP_MS  = 5000;   // пауза между шагами (фон идёт)
static const uint32_t T9_SILENCE_MS = 10000;  // T9: чистая тишина
static const uint32_t BG_PERIOD_MS  = 100;    // период фона 4A2
static const uint32_t TX_ERR_EVERY  = 3000;   // троттлинг ошибок передачи
static const uint32_t RX_LOG_EVERY  = 1000;   // строка RX-счётчика раз в секунду
static const uint32_t CHG_THROTTLE_MS = 300;  // не чаще одной строки изменений на ID

/* ---------- ПАРТИЦИИ / OTA ----------
   Схема: "8M with spiffs (3MB APP/1.5MB SPIFFS)" - совпадает с CI,
   оба OTA-раздела. Не менять, иначе OTA слетает. */

/* ============================================================
   СТРУКТУРА ШАГА - объявлена ДО всех функций.
   inv: 1 = инверсная чётность под кода (только шаги T8)
   ============================================================ */
struct Step {
  const char* name;   // "T0a"
  const char* desc;   // что проверяем
  uint8_t  b0;        // байт 0: 0x00 фон / 0x40 SET ...
  int16_t  b2;        // байт 2: подкод; -1 = оставить 0x84 (фон)
  uint8_t  b4;        // байт 4: лампы (0x40 круиз / 0x80 ограничитель)
  uint8_t  repeats;   // повторов внутри шага (0 = шаг-тишина, T9)
  uint8_t  inv;       // 1 = инверсная чётность байта 2
};

/* Явные прототипы - чтобы Arduino-препроцессор ничего не выдумывал */
static uint8_t byte2For(const Step& s);
static void    sendStep(const Step& s);
static void    addLog(const String& line);
static void    nextStep();
static void    progonTick();
static void    txTick();
static void    rxTick();
static String  logText();
static int     seenFind(uint32_t id);
static String  dataStr(const uint8_t* d, uint8_t dlc);

/* ---------- ТАБЛИЦА ТЕСТОВ: 39 шагов ---------- */
/* Байт 2: старшие 7 бит - значение, младший бит - чётность (XOR)
   старших битов; inv=1 инвертирует чётность. SET-команды байта 0:
   0x40 / 0x10 / 0x45 - как в референсе. */
static const Step STEPS[] = {
  /* --- T0: лампы от байта 4 --- */
  {"T0a", "60=40 сам: лампа круиза?",          0x00,  -1, 0x40, 3, 0},
  {"T0b", "60=80 сам: лампа ограничителя?",    0x00,  -1, 0x80, 3, 0},
  {"T0c", "60=00 сам: сброс ламп?",            0x00,  -1, 0x00, 3, 0},
  /* --- T1..T4: команды SET байта 0 --- */
  {"T1",  "SET 40: запрос включения",          0x40,  -1, 0x00, 3, 0},
  {"T2",  "SET 10: следующий подкод",          0x10,  -1, 0x00, 3, 0},
  {"T3",  "SET 45: фиксация подкода",          0x45,  -1, 0x00, 3, 0},
  {"T4",  "сброс после SET",                   0x00,  -1, 0x00, 3, 0},
  /* --- T5a..l: 12 под кодов TBL, чётность прямая --- */
  {"T5a", "TBL под код 01",                    0x00, 0x01, 0x00, 2, 0},
  {"T5b", "TBL под код 02",                    0x00, 0x02, 0x00, 2, 0},
  {"T5c", "TBL под код 03",                    0x00, 0x03, 0x00, 2, 0},
  {"T5d", "TBL под код 04",                    0x00, 0x04, 0x00, 2, 0},
  {"T5e", "TBL под код 05",                    0x00, 0x05, 0x00, 2, 0},
  {"T5f", "TBL под код 06",                    0x00, 0x06, 0x00, 2, 0},
  {"T5g", "TBL под код 07",                    0x00, 0x07, 0x00, 2, 0},
  {"T5h", "TBL под код 08",                    0x00, 0x08, 0x00, 2, 0},
  {"T5i", "TBL под код 09",                    0x00, 0x09, 0x00, 2, 0},
  {"T5j", "TBL под код 0A",                    0x00, 0x0A, 0x00, 2, 0},
  {"T5k", "TBL под код 0B",                    0x00, 0x0B, 0x00, 2, 0},
  {"T5l", "TBL под код 0C",                    0x00, 0x0C, 0x00, 2, 0},
  /* --- T6: под код + лампы --- */
  {"T6a", "TBL 0D + лампа круиза",             0x00, 0x0D, 0x40, 3, 0},
  {"T6b", "TBL 0E + лампа ограничителя",       0x00, 0x0E, 0x80, 3, 0},
  /* --- T7: SET + под код --- */
  {"T7a", "SET 40 + под код 01",               0x40, 0x01, 0x00, 3, 0},
  {"T7b", "SET 10 + под код 02",               0x10, 0x02, 0x00, 3, 0},
  {"T7c", "SET 45 + под код 03",               0x45, 0x03, 0x00, 3, 0},
  {"T7d", "SET 40 + под код 04",               0x40, 0x04, 0x00, 3, 0},
  /* --- T8a..l: 12 под кодов TBL, чётность инверсная --- */
  {"T8a", "TBL под код 01, инв. чётность",     0x00, 0x01, 0x00, 2, 1},
  {"T8b", "TBL под код 02, инв. чётность",     0x00, 0x02, 0x00, 2, 1},
  {"T8c", "TBL под код 03, инв. чётность",     0x00, 0x03, 0x00, 2, 1},
  {"T8d", "TBL под код 04, инв. чётность",     0x00, 0x04, 0x00, 2, 1},
  {"T8e", "TBL под код 05, инв. чётность",     0x00, 0x05, 0x00, 2, 1},
  {"T8f", "TBL под код 06, инв. чётность",     0x00, 0x06, 0x00, 2, 1},
  {"T8g", "TBL под код 07, инв. чётность",     0x00, 0x07, 0x00, 2, 1},
  {"T8h", "TBL под код 08, инв. чётность",     0x00, 0x08, 0x00, 2, 1},
  {"T8i", "TBL под код 09, инв. чётность",     0x00, 0x09, 0x00, 2, 1},
  {"T8j", "TBL под код 0A, инв. чётность",     0x00, 0x0A, 0x00, 2, 1},
  {"T8k", "TBL под код 0B, инв. чётность",     0x00, 0x0B, 0x00, 2, 1},
  {"T8l", "TBL под код 0C, инв. чётность",     0x00, 0x0C, 0x00, 2, 1},
  /* --- T9: тишина --- */
  {"T9",  "тишина 10 с: проверка тайм-аута",   0x00,  -1, 0x00, 0, 0},
  /* --- T10: HB 04=EF --- */
  {"T10", "HB: 04=EF (зел. мигание CC / оранж SL)", 0x00, -1, 0xEF, 3, 0},
};
static const uint8_t STEP_COUNT = sizeof(STEPS) / sizeof(STEPS[0]);

/* ---------- СОСТОЯНИЕ ---------- */
static WebServer server(80);
static String    logBuf;                 // весь журнал
static uint32_t  logLines = 0;
static const size_t LOG_MAX = 48000;     // усечение сверху

static bool      bgOn = true;            // фон 00 20 84 вкл/выкл
static uint32_t  bgLast = 0;

enum ProgState { PR_IDLE, PR_RUN };
static ProgState progState = PR_IDLE;
static int       curStep = 0;
static int       curRep  = 0;
static uint32_t  phaseStart = 0;
static bool      inSilence = false;

/* RX-диагностика + содержимое кадров (A/B) */
static const uint8_t  MAX_IDS = 60;
static uint32_t  rxTotal = 0;
static uint32_t  rxLast  = 0;
static uint32_t  lastRxId = 0xFFFFFFFF;
static bool      seen35D = false;
static uint32_t  seenIds[MAX_IDS];
static uint8_t   lastDlc[MAX_IDS];
static uint8_t   lastData[MAX_IDS][8];
static uint32_t  lastChangeMs[MAX_IDS];
static uint8_t   seenCnt = 0;

/* троттлинг ошибок TX */
static bool     txErrAnnounced = false;
static uint32_t txErrLast = 0;

/* ---------- БАЙТ 2: ПОД КОД + ЧЁТНОСТЬ ---------- */
static uint8_t byte2For(const Step& s) {
  if (s.b2 < 0) return 0x84;             // фон
  uint8_t v = (uint8_t)s.b2;
  uint8_t hi = (uint8_t)(v & 0xFE);
  uint8_t t = hi; uint8_t par = 0;
  while (t) { par ^= (t & 1); t >>= 1; } // XOR по чётности старших бит
  if (s.inv) par ^= 1;                   // T8-шаги: инверсная чётность
  return hi | par;
}

/* ---------- ОТПРАВКА КАДРА ШАГА ---------- */
static void sendStep(const Step& s) {
  twai_message_t m;
  m.identifier = 0x4A2;
  m.extd = 0; m.rtr = 0; m.data_length_code = 8;
  m.data[0] = s.b0;
  m.data[1] = 0x20;
  m.data[2] = byte2For(s);
  m.data[3] = 0x84;
  m.data[4] = s.b4;
  m.data[5] = 0; m.data[6] = 0; m.data[7] = 0;
  twai_transmit(&m, 0);
}

/* ---------- ФОН ---------- */
static void txTick() {
  if (!bgOn) return;
  if (millis() - bgLast < BG_PERIOD_MS) return;
  bgLast = millis();
  twai_message_t m;
  m.identifier = 0x4A2;
  m.extd = 0; m.rtr = 0; m.data_length_code = 8;
  m.data[0] = 0x00; m.data[1] = 0x20; m.data[2] = 0x84;
  for (uint8_t i = 3; i < 8; i++) m.data[i] = 0x00;
  if (twai_transmit(&m, 0) != ESP_OK) {
    if (!txErrAnnounced) {
      addLog("[TX] шина не отвечает (нет ACK). На столе без машины это норма; в машине - проверь подключение");
      txErrAnnounced = true; txErrLast = millis();
    } else if (millis() - txErrLast >= TX_ERR_EVERY) {
      addLog("[TX] шина всё ещё не отвечает");
      txErrLast = millis();
    }
  } else {
    txErrAnnounced = false;
  }
}

/* ---------- ПРИЁМ: фильтр открыт, считаем всё, пишем содержимое ---------- */
static int seenFind(uint32_t id) {
  for (uint8_t i = 0; i < seenCnt; i++)
    if (seenIds[i] == id) return i;
  return -1;
}

static String dataStr(const uint8_t* d, uint8_t dlc) {
  String s;
  for (uint8_t i = 0; i < dlc && i < 8; i++) {
    if (d[i] < 0x10) s += "0";
    s += String(d[i], HEX);
    if (i + 1 < dlc && i + 1 < 8) s += " ";
  }
  s.toUpperCase();
  return s;
}

static void rxTick() {
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {
    rxTotal++;
    lastRxId = m.identifier;
    if (m.identifier == 0x35D) seen35D = true;

    int idx = seenFind(m.identifier);
    if (idx < 0) {
      /* новый ID: пишем целиком, запоминаем */
      uint8_t slot = (seenCnt < MAX_IDS) ? seenCnt : (MAX_IDS - 1);
      if (seenCnt < MAX_IDS) seenCnt++;
      seenIds[slot] = m.identifier;
      lastDlc[slot] = m.data_length_code;
      for (uint8_t i = 0; i < 8; i++)
        lastData[slot][i] = (i < m.data_length_code) ? m.data[i] : 0;
      lastChangeMs[slot] = millis();
      addLog("[RX] новый ID 0x" + String(m.identifier, HEX) +
             " DLC=" + String(m.data_length_code) +
             ": " + dataStr(m.data, m.data_length_code));
    } else if (m.data_length_code <= 8) {
      bool changed = (m.data_length_code != lastDlc[idx]);
      for (uint8_t i = 0; i < m.data_length_code && !changed; i++)
        if (m.data[i] != lastData[idx][i]) changed = true;
      if (changed && millis() - lastChangeMs[idx] >= CHG_THROTTLE_MS) {
        lastChangeMs[idx] = millis();
        addLog("[RX] 0x" + String(m.identifier, HEX) + ": " +
               dataStr(lastData[idx], lastDlc[idx]) + " -> " +
               dataStr(m.data, m.data_length_code));
        lastDlc[idx] = m.data_length_code;
        for (uint8_t i = 0; i < m.data_length_code; i++)
          lastData[idx][i] = m.data[i];
      }
    }
  }
  if (rxTotal > 0 && millis() - rxLast >= RX_LOG_EVERY) {
    rxLast = millis();
    addLog("[RX] всего " + String(rxTotal) +
           ", посл. ID 0x" + String(lastRxId, HEX) +
           ", 35D " + (seen35D ? "есть" : "нет") +
           ", уник. ID: " + String(seenCnt));
  }
}

/* ---------- ЖУРНАЛ ---------- */
static void addLog(const String& line) {
  String row = "[T+" + String(millis()) + "] " + line;
  Serial.println(row);
  logBuf += row + "\n";
  logLines++;
  if (logBuf.length() > LOG_MAX) {
    int cut = logBuf.indexOf('\n', logBuf.length() - LOG_MAX / 2);
    if (cut > 0) logBuf = logBuf.substring(cut + 1);
  }
}

static String logText() {
  return "=== Granta CAN probe v2.4, журнал ===\n" + logBuf + "\n=== КОНЕЦ ===\n";
}

/* ---------- МАШИНА СОСТОЯНИЙ ПРОГОНА ---------- */
static void nextStep() {
  curStep++; curRep = 0;
  if (curStep >= STEP_COUNT) {
    progState = PR_IDLE;
    addLog("=== ПРОГОН ЗАВЕРШЁН ===");
  }
}

static void progonTick() {
  if (progState != PR_RUN) return;
  const Step& s = STEPS[curStep];

  if (s.repeats == 0) {                  /* T9: тишина */
    if (!inSilence) {
      inSilence = true;
      bgOn = false;
      addLog("--- " + String(s.name) + ": " + s.desc + " (фон глушится) ---");
      phaseStart = millis();
    }
    if (millis() - phaseStart >= T9_SILENCE_MS) {
      inSilence = false;
      bgOn = true;
      addLog("--- T9: конец тишины ---");
      nextStep();
    }
    return;
  }

  if (curRep == 0) {
    addLog("--- " + String(s.name) + ": " + s.desc + " ---");
    sendStep(s);
    curRep = 1;
    phaseStart = millis();
  } else if (curRep < s.repeats && millis() - phaseStart >= CMD_GAP_MS) {
    sendStep(s);
    curRep++;
    phaseStart = millis();
  } else if (curRep >= s.repeats && millis() - phaseStart >= STAGE_GAP_MS) {
    nextStep();
  }
}

/* ---------- СТРАНИЦЫ ---------- */
/* PAGE_TOP/PAGE_UPD - const char[]: склейка через String() один раз
   в setup(), результат в PAGE_MAIN (operator+ на литералах запрещён). */
static const char PAGE_TOP[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Granta CAN probe v2.4</title>
<style>
body{background:#111;color:#0c0;font-family:monospace;margin:12px}
h1{font-size:20px}
.b{display:inline-block;background:#eee;color:#000;border:none;border-radius:8px;
padding:14px 16px;margin:4px;font-size:17px}
pre{background:#000;border:1px solid #333;padding:8px;height:46vh;overflow:auto;white-space:pre-wrap}
</style></head><body>
<h1>Granta CAN probe <span style="color:#3f3">v2.4</span></h1>
<button class="b" onclick="fetch('/run')">Прогнать все тесты</button>
<button class="b" onclick="fetch('/stop')">Стоп</button>
<button class="b" onclick="fetch('/bg')">Фон вкл/выкл</button><br>
<button class="b" onclick="fetch('/clear')">Очистить</button>
<button class="b" onclick="location='/dl'">Скачать лог</button>
<button class="b" onclick="location='/upd'">Прошивка (OTA)</button>
<div id="st"></div><pre id="lg">загрузка...</pre>
<script>
setInterval(async()=>{try{
 let r=await fetch('/api');let j=await r.json();
 document.getElementById('st').innerHTML=j.st;
 document.getElementById('lg').textContent=j.log;
}catch(e){}},1000);
fetch('/api').then(r=>r.text());
</script>
)rawliteral";

static const char PAGE_UPD[] PROGMEM = R"rawliteral(
<h2>Прошивка (OTA)</h2>
<p>Выбери файл .bin (из артефакта CI) и нажми «Залить». Плата перезагрузится сама.</p>
<form id="f"><input type="file" name="file" accept=".bin">
<button class="b" type="submit">Залить</button></form>
<div id="p"></div>
<script>
document.getElementById('f').addEventListener('submit',async(e)=>{
 e.preventDefault();let fd=new FormData(e.target);
 let r=await fetch('/upd',{method:'POST',body:fd});
 document.getElementById('p').textContent=await r.text();
});
</script>
</body></html>
)rawliteral";

static String PAGE_MAIN;                 // собирается в setup()

/* ---------- HTTP-ОБРАБОТЧИКИ ---------- */
static void httpRoot()   { server.send(200, "text/html; charset=utf-8", PAGE_MAIN); }

static void httpApi() {
  String st = "Фон: " + String(bgOn ? "вкл" : "вЫКЛ") +
              ", период " + String(BG_PERIOD_MS) + " мс | журнал: " +
              String(logLines) + " стр. | OTA-разделов: 2<br>" +
              "Прогон: " + (progState == PR_RUN
                ? "идёт, шаг " + String(curStep + 1) + "/" + String(STEP_COUNT) +
                  ": " + STEPS[curStep].name + " — " + STEPS[curStep].desc
                : "простой — тесты запускаются кнопкой") + "<br>" +
              "35D " + (seen35D ? "есть" : "нет") +
              " | RX всего: " + String(rxTotal) +
              " | уник. ID: " + String(seenCnt) + "/" + String(MAX_IDS);
  String esc = logBuf;
  esc.replace("\\", "\\\\");
  esc.replace("\"", "\\\"");
  esc.replace("\r", "");
  esc.replace("\n", "\\n");
  String j = "{\"st\":\"" + st + "\",\"log\":\"" + esc + "\"}";
  server.send(200, "application/json; charset=utf-8", j);
}

static void httpRun()   { progState = PR_RUN; curStep = 0; curRep = 0;
                          addLog("=== ПРОГОН ЗАПУЩЕН (39 шагов) ===");
                          server.send(200, "text/plain; charset=utf-8", "ok"); }

static void httpStop()  { if (progState == PR_RUN) {
                            progState = PR_IDLE; inSilence = false;
                            bgOn = true;
                            addLog("=== ПРОГОН ОСТАНОВЛЕН (Стоп) ===");
                          }
                          server.send(200, "text/plain; charset=utf-8", "ok"); }

static void httpBg()    { bgOn = !bgOn;
                          addLog(String("[ФОН] ") + (bgOn ? "вкл" : "выкл"));
                          server.send(200, "text/plain; charset=utf-8",
                                      bgOn ? "вкл" : "выкл"); }

static void httpClear() { logBuf = ""; logLines = 0;
                          rxTotal = 0; rxLast = 0; lastRxId = 0xFFFFFFFF;
                          seen35D = false; seenCnt = 0;
                          addLog("[ЖУРНАЛ] очищен (счётчики RX сброшены)");
                          server.send(200, "text/plain; charset=utf-8", "ok"); }

static void httpDl() {
  server.sendHeader("Content-Disposition",
                    "attachment; filename=granta_log.txt");
  server.send(200, "text/plain; charset=utf-8", logText());
}

static void httpUpdPage() { server.send(200, "text/html; charset=utf-8",
                                        String(PAGE_TOP) + PAGE_UPD); }

static void httpUpdPost() {
  server.sendHeader("Connection", "close");
  bool ok = (Update.hasError() == false);
  server.send(200, "text/plain; charset=utf-8",
              ok ? "OK, перезагрузка..." : "ОШИБКА прошивки");
  delay(300);
  ESP.restart();
}

static void httpUpdUpload() {
  HTTPUpload& up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    addLog("[OTA] приём файла: " + up.filename);
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      Update.printError(Serial);
      addLog("[OTA] не удалось начать обновление");
    }
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (Update.write(up.buf, up.currentSize) != up.currentSize) {
      Update.printError(Serial);
    }
  } else if (up.status == UPLOAD_FILE_END) {
    if (Update.end(true)) addLog("[OTA] готово, перезагрузка");
    else { Update.printError(Serial); addLog("[OTA] ошибка записи"); }
  }
}

/* ---------- SETUP ---------- */
void setup() {
  Serial.begin(115200);
  delay(300);
  addLog("=== granta_can_probe v2.4, старт. TX=16, RX=17 ===");

  /* TWAI: TX=16, RX=17, 500 kbit/s, фильтр ОТКРЫТ */
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX, TWAI_MODE_NORMAL);
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f;
  f.acceptance_code = 0;
  f.acceptance_mask = 0xFFFFFFFF;   /* все биты "не проверять" = принимаем ВСЁ */
  f.single_filter   = true;
  if (twai_driver_install(&g, &t, &f) == ESP_OK &&
      twai_start() == ESP_OK) {
    addLog("TWAI: OK, 500 kbit/s, фильтр открыт");
  } else {
    addLog("TWAI: ОШИБКА инициализации");
  }

  /* Точка доступа */
  WiFi.mode(WIFI_AP);
  WiFi.softAP("CanGR", "granta1234");
  addLog("AP: CanGR, веб на http://192.168.4.1/");

  PAGE_MAIN = String(PAGE_TOP) + PAGE_UPD;   /* склейка один раз */

  server.on("/",         HTTP_GET,  httpRoot);
  server.on("/api",      HTTP_GET,  httpApi);
  server.on("/run",      HTTP_GET,  httpRun);
  server.on("/stop",     HTTP_GET,  httpStop);
  server.on("/bg",       HTTP_GET,  httpBg);
  server.on("/clear",    HTTP_GET,  httpClear);
  server.on("/dl",       HTTP_GET,  httpDl);
  server.on("/upd",      HTTP_GET,  httpUpdPage);
  server.on("/upd",      HTTP_POST, httpUpdPost, httpUpdUpload);
  server.onNotFound([](){ server.send(404, "text/plain", "нет такого"); });
  server.begin();
  addLog("Веб: OK. Логируется содержимое кадров. Автостарта нет");
}

/* ---------- LOOP ---------- */
void loop() {
  server.handleClient();
  rxTick();
  txTick();
  progonTick();
}
