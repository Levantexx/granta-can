
// ============================================================
// granta_can_probe v2.1 — полный прогон всех тестов 4A2/35D + OTA из v3.5
// ESP32-S3 + SN65HVD230 (RX=16, TX=17), CAN 500 kbit/s
// AP: CanGR / granta2026, веб: http://192.168.4.1/
// Лог: дедупликация 35D по байту 4 + EVENT + HB + LittleFS
// ============================================================
#include <WiFi.h>
#include <WebServer.h>
#include <LittleFS.h>
#include <driver/twai.h>
#include <Update.h>              // OTA из v3.5, один в один
#include "esp_partition.h"      // OTA из v3.5, один в один

// ---------- Настройки ----------
#define CAN_RX_PIN 16
#define CAN_TX_PIN 17
#define ID_4A2 0x4A2
#define ID_35D 0x35D

const char* AP_SSID = "CanGR";
const char* AP_PASS = "granta2026";

// Фоновый нейтральный кадр (шлётся постоянно, если включен)
uint32_t BG_PERIOD_MS = 100;              // период фона — меняется с веба
uint8_t  BG_B0 = 0x00, BG_B1 = 0x20, BG_B2 = 0x84;
bool     backgroundOn = true;

#define CMD_REPEATS 3        // повторов командного кадра
#define CMD_GAP_MS  250      // пауза между повторами
#define STAGE_GAP_MS 5000    // пауза между тестами
#define PERIOD_WATCH_MS 10000 // тест периодики: тишина TX 10 с

// ---------- Лог ----------
#define LOG_LINES 600
String logBuf[LOG_LINES];
uint32_t logHead = 0, logTotal = 0;
File fsFile;

void logln(const String& s) {
  String line = String("[T+") + String(millis(), DEC) + "] " + s;
  logBuf[logHead] = line;
  logHead = (logHead + 1) % LOG_LINES;
  logTotal++;
  Serial.println(line);
}

// Контрольная сумма (модель из логов): б2 = база[б1&3] XOR 0x40 при ненулевом б0
uint8_t cksum(uint8_t b0, uint8_t b1) {
  if (b1 == 0x10) return 0x45;               // тормозной — своя КС
  static const uint8_t base[4] = {0x84, 0xC8, 0x1C, 0x50};
  uint8_t b2 = base[b1 & 3];
  if (b0 != 0x00) b2 ^= 0x40;
  return b2;
}

// ---------- CAN ----------
bool canInit() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t  t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t  f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  return twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK;
}

void canSend(uint8_t b0, uint8_t b1, uint8_t b2) {
  twai_message_t m = {};
  m.identifier = ID_4A2; m.data_length_code = 8;
  m.data[0] = b0; m.data[1] = b1; m.data[2] = b2;
  if (twai_transmit(&m, pdMS_TO_TICKS(50)) == ESP_OK) {
    char t[64];
    snprintf(t, sizeof t, "TX 4A2: %02X %02X %02X 00 00 00 00 00", b0, b1, b2);
    logln(t);
  } else logln("TX 4A2: ОШИБКА передачи");
}

// ---------- 35D: события по байту 4 ----------
uint8_t lastB4 = 0xFF; bool saw35D = false; uint32_t last35dMs = 0;

String decodeB4(uint8_t b4) {
  String s = "";
  if (b4 & 0x01) s += "green ";
  if (b4 & 0x02) s += "blink ";
  if (b4 & 0x40) s += "CC(orange) ";
  if (b4 & 0x80) s += "SL(orange) ";
  s.trim();
  return s.length() ? s : "нет битов";
}

void logEvent(uint8_t from, uint8_t to) {
  char t[96];
  snprintf(t, sizeof t, "EVENT 35D b4: %02X -> %02X (%s)", from, to, decodeB4(to).c_str());
  logln(t);
}

void pollCan() {
  twai_message_t r;
  while (twai_receive(&r, 0) == ESP_OK) {
    if (r.identifier == ID_35D && r.data_length_code >= 5) {
      uint8_t b4 = r.data[4];
      if (!saw35D) { saw35D = true; logEvent(0x00, b4); }
      else if (b4 != lastB4) logEvent(lastB4, b4);
      lastB4 = b4; last35dMs = millis();
    }
  }
}

// ---------- Прогон: таблица тестов ----------
// b2 = -1 → автоподстановка КС; 0xFF в b0 → спецшаг PERIOD
struct Step { const char* name; uint8_t b0, b1; int16_t b2; uint8_t reps; };
const Step RUN[] = {
  {"T0a б0=40 сам: лампа круиза?",      0x40, 0x00, -1, 3},
  {"T0b б0=80 сам: лампа ограничителя?", 0x80, 0x00, -1, 3},
  {"T0c б0=00 сам: сброс ламп?",         0x00, 0x00, -1, 3},
  {"T1 CC 40 21 (вертикаль 1)",          0x40, 0x21, -1, 3},
  {"T2 CC 40 25 (вертикаль 2)",          0x40, 0x25, -1, 3},
  {"T3 CC 40 29 (вертикаль 3)",          0x40, 0x29, -1, 3},
  {"T4 CC 40 2D (вертикаль 4)",          0x40, 0x2D, -1, 3},
  {"T5a CC 40 20 (база лестницы)",       0x40, 0x20, -1, 2},
  {"T5b CC 40 22", 0x40, 0x22, -1, 2},
  {"T5c CC 40 23", 0x40, 0x23, -1, 2},
  {"T5d CC 40 24", 0x40, 0x24, -1, 2},
  {"T5e CC 40 26", 0x40, 0x26, -1, 2},
  {"T5f CC 40 27", 0x40, 0x27, -1, 2},
  {"T5g CC 40 28", 0x40, 0x28, -1, 2},
  {"T5h CC 40 2A", 0x40, 0x2A, -1, 2},
  {"T5i CC 40 2B", 0x40, 0x2B, -1, 2},
  {"T5j CC 40 2C", 0x40, 0x2C, -1, 2},
  {"T5k CC 40 2E", 0x40, 0x2E, -1, 2},
  {"T5l CC 40 2F", 0x40, 0x2F, -1, 2},
  {"T6a КС-тест 40 21 б2=00 (пустая)",   0x40, 0x21, 0x00, 3},
  {"T6b КС-тест 40 21 б2=FF (битая)",    0x40, 0x21, 0xFF, 3},
  {"T7a SL 80 21", 0x80, 0x21, -1, 3},
  {"T7b SL 80 25", 0x80, 0x25, -1, 3},
  {"T7c SL 80 29", 0x80, 0x29, -1, 3},
  {"T7d SL 80 2D", 0x80, 0x2D, -1, 3},
  {"T8a SL 80 20", 0x80, 0x20, -1, 2},
  {"T8b SL 80 22", 0x80, 0x22, -1, 2},
  {"T8c SL 80 23", 0x80, 0x23, -1, 2},
  {"T8d SL 80 24", 0x80, 0x24, -1, 2},
  {"T8e SL 80 26", 0x80, 0x26, -1, 2},
  {"T8f SL 80 27", 0x80, 0x27, -1, 2},
  {"T8g SL 80 28", 0x80, 0x28, -1, 2},
  {"T8h SL 80 2A", 0x80, 0x2A, -1, 2},
  {"T8i SL 80 2B", 0x80, 0x2B, -1, 2},
  {"T8j SL 80 2C", 0x80, 0x2C, -1, 2},
  {"T8k SL 80 2E", 0x80, 0x2E, -1, 2},
  {"T8l SL 80 2F", 0x80, 0x2F, -1, 2},
  {"T9 периодика: тишина TX 10с, следим за распадом состояния", 0xFF, 0, 0, 0},
  {"T10 повтор 40 21 (подтверждение после паузы)", 0x40, 0x21, -1, 3},
};
const int N_STEPS = sizeof(RUN) / sizeof(RUN[0]);

// ---------- Состояние прогона ----------
volatile bool running = false;
int curStep = -1; int curRep = 0;
uint32_t nextAction = 0, periodEnd = 0;
bool bgSaved = true;

void startRun(int from = 0) {
  curStep = from; curRep = 0; running = true; nextAction = millis() + 100;
  logln(String("=== ПРОГОН ЗАПУЩЕН (шаг ") + from + "/" + N_STEPS + ") ===");
}
void stopRun() { running = false; curStep = -1; backgroundOn = true; logln("=== ПРОГОН ОСТАНОВЛЕН ==="); }

void runner() {
  if (!running) return;
  uint32_t now = millis();
  if (now < nextAction) return;

  // спецшаг T9: тишина и наблюдение
  if (RUN[curStep].b0 == 0xFF) {
    if (periodEnd == 0) {
      periodEnd = now + PERIOD_WATCH_MS;
      bgSaved = backgroundOn; backgroundOn = false;
      logln("PERIOD: TX молчит 10с; если b4 вернётся в 00 — ЭБУ требует периодики, если останется — не требует");
      nextAction = periodEnd;
      return;
    }
    char t[96];
    snprintf(t, sizeof t, "PERIOD итог: b4=%02X (%s) через 10с тишины", lastB4, decodeB4(lastB4).c_str());
    logln(t);
    periodEnd = 0; backgroundOn = bgSaved;
    curStep++; curRep = 0;
    if (curStep >= N_STEPS) { logln("=== ПРОГОН ЗАВЕРШЁН ==="); running = false; return; }
    logln(String("--- ") + RUN[curStep].name + " ---");
    nextAction = now + STAGE_GAP_MS;
    return;
  }

  if (curRep == 0) logln(String("--- ") + RUN[curStep].name + " ---");
  canSend(RUN[curStep].b0, RUN[curStep].b1,
          RUN[curStep].b2 >= 0 ? (uint8_t)RUN[curStep].b2 : cksum(RUN[curStep].b0, RUN[curStep].b1));
  curRep++;
  if (curRep >= RUN[curStep].reps) {
    curStep++; curRep = 0;
    if (curStep >= N_STEPS) { logln("=== ПРОГОН ЗАВЕРШЁН ==="); running = false; return; }
    logln(String("--- ") + RUN[curStep].name + " ---");
    nextAction = now + STAGE_GAP_MS;
  } else nextAction = now + CMD_GAP_MS;
}

// ---------- Фон ----------
void background() {
  if (!backgroundOn) return;
  static uint32_t last = 0;
  if (millis() - last >= BG_PERIOD_MS) {
    last = millis();
    canSend(BG_B0, BG_B1, BG_B2);
  }
}

// ---------- HB ----------
void heartbeat() {
  static uint32_t last = 0;
  if (millis() - last >= 10000) {
    last = millis();
    char t[110];
    snprintf(t, sizeof t, "HB: b4=%02X (%s); 35D %lu мс назад; шаг %d/%d",
             lastB4, decodeB4(lastB4).c_str(),
             saw35D ? (millis() - last35dMs) : 0, curStep + 1, N_STEPS);
    logln(t);
  }
}


// ================== OTA: диагностика разделов (копия из v3.5) ==================
// Считаем OTA-разделы в текущей таблице разделов флеша.
int countOtaPartitions() {
  int n = 0;
  esp_partition_iterator_t it =
      esp_partition_find(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, NULL);
  while (it) {
    const esp_partition_t* p = esp_partition_get(it);
    if (p && p->subtype >= ESP_PARTITION_SUBTYPE_APP_OTA_MIN &&
              p->subtype <= ESP_PARTITION_SUBTYPE_APP_OTA_MAX) n++;
    it = esp_partition_next(it);
  }
  esp_partition_iterator_release(it);   // NULL допустим по документации
  return n;
}

const char* otaErrText(int e) {
  switch (e) {
    case UPDATE_ERROR_OK:           return "ошибки нет";
    case UPDATE_ERROR_WRITE:        return "ошибка записи во флеш";
    case UPDATE_ERROR_ERASE:        return "ошибка стирания флеш";
    case UPDATE_ERROR_READ:         return "ошибка чтения";
    case UPDATE_ERROR_SPACE:        return "не хватило места (файл больше OTA-раздела)";
    case UPDATE_ERROR_SIZE:         return "размер файла не подходит";
    case UPDATE_ERROR_STREAM:       return "поток прервался — связь по WiFi оборвалась";
    case UPDATE_ERROR_MD5:          return "контрольная сумма MD5 не сошлась (файл поврежден)";
    case UPDATE_ERROR_MAGIC_BYTE:   return "файл не похож на прошивку ESP32 (проверьте .bin)";
    case UPDATE_ERROR_ACTIVATE:     return "не удалось активировать OTA-раздел";
    case UPDATE_ERROR_NO_PARTITION: return "OTA-раздел не найден: в схеме памяти нет OTA";
    case UPDATE_ERROR_BAD_ARGUMENT: return "неверный аргумент прошивки";
    case UPDATE_ERROR_ABORT:        return "прошивка прервана";
    default:                        return "неизвестная ошибка";
  }
}

// ---------- Веб ----------
WebServer server(80);

const char OTA_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>OTA — Круиз Гранта</title><style>
body{font-family:sans-serif;background:#111;color:#eee;margin:0;padding:16px;max-width:560px;margin:auto}
h1{font-size:1.2em} a{color:#7cf}
.box{background:#1b1b2a;border:2px solid #444;border-radius:10px;padding:14px;margin:12px 0}
.ok{color:#8f8;font-weight:bold} .err{color:#f88;font-weight:bold}
.msg{margin-top:10px;white-space:pre-wrap}
#bar{height:14px;background:#222;border:1px solid #555;border-radius:7px;overflow:hidden;display:none;margin-top:10px}
#bar div{height:100%;background:#2a7;width:0%}
</style></head><body>
<h1>Прошивка по воздуху (OTA)</h1>
<a href="/">&larr; на главную</a>
<div class="box">Схема памяти: <b id="pn">…</b><div class="msg" id="pinfo"></div></div>
<div class="box">
  <input type="file" id="f" accept=".bin" style="width:100%">
  <button style="width:100%;margin-top:10px;padding:14px" onclick="up()">ПРОШИТЬ</button>
  <div id="bar"><div id="barin"></div></div>
  <div class="msg" id="msg"></div>
</div>
<script>
fetch('/otainfo').then(r=>r.json()).then(s=>{
 document.getElementById('pn').textContent = s.otaN>0 ? ('OTA-разделов: '+s.otaN+' — прошивка по воздуху доступна') : 'OTA-разделов: 0 — НЕ РАБОТАЕТ';
 let m=document.getElementById('pinfo');
 if(s.otaN>0){ m.className='msg ok'; m.textContent='OK: место для OTA есть. Выберите .bin файл и нажмите ПРОШИТЬ.'; }
 else { m.className='msg err'; m.textContent='В текущей схеме памяти НЕТ OTA-разделов.\nВ Arduino IDE: Инструменты -> Partition Scheme -> выберите "Default 4MB with spiffs" (или "Huge APP") и перепрошейте плату ПО USB один раз. После этого OTA заработает.'; }
});
async function up(){
 let f=document.getElementById('f').files[0];
 let m=document.getElementById('msg');
 if(!f){ m.className='msg err'; m.textContent='Выберите файл прошивки (.bin)'; return; }
 if(!f.name.toLowerCase().endsWith('.bin')){
   m.className='msg err';
   m.textContent='Файл не .bin: выбран "'+f.name+'". Нужен скомпилированный бинарник:\nв IDE: Скетч -> Экспорт скомпилированного бинарника'; return;
 }
 m.className='msg'; m.textContent='Загрузка…';
 document.getElementById('bar').style.display='block';
 let fd=new FormData(); fd.append('file',f);
 try{
   let r=await fetch('/upload',{method:'POST',body:fd});
   let j=await r.json();
   m.className = j.ok ? 'msg ok' : 'msg err';
   m.textContent = j.msg;
   if(j.ok) m.textContent += '\nПлата перезагружается… через ~10 с откройте главную страницу.';
 }catch(e){ m.className='msg err'; m.textContent='Связь оборвалась: '+e; }
}
</script></body></html>
)rawliteral";

void sendOta() { server.send_P(200, "text/html", OTA_HTML); }

bool     otaDone = false;
char     otaMsg[200] = "";
uint32_t otaRebootAt = 0;

// ---------- Веб ----------
String htmlPage() {
  String p = "<!DOCTYPE html><html><head><meta charset=utf-8><title>Granta CAN probe</title>"
    "<meta name=viewport content='width=device-width,initial-scale=1'></head>"
    "<style>body{font-family:monospace;background:#111;color:#0c0;margin:8px}"
    "button{margin:3px;padding:10px;font-size:15px}pre{white-space:pre-wrap;font-size:12px}</style></head><body>";
  p += "<h3>Granta CAN probe v2.1</h3>";
  p += "<button onclick=\"fetch('/run')\">Прогнать все тесты</button>";
  p += "<button onclick=\"fetch('/stop')\">Стоп</button>";
  p += "<button onclick=\"fetch('/bg')\">Фон вкл/выкл</button>";
  p += "<button onclick=\"fetch('/clr')\">Очистить</button>";
  p += "<a href='/dl'><button>Скачать лог</button></a> "
    "<a href='/ota'><button>Прошивка (OTA)</button></a><br>";
  p += "Фон: <span id=bgst>?</span>, период <span id=bgms>?</span> мс<br>";
  p += "Статус: <span id=st>?</span><pre id=log>загрузка...</pre>";
  p += "<script>let n=0;setInterval(async()=>{"
       "let r=await fetch('/log?since='+n);let j=await r.json();"
       "n=j.total;if(j.lines.length){let e=document.getElementById('log');"
       "e.textContent+=j.lines.join('\\n')+'\\n';}"
       "document.getElementById('st').textContent=j.status;"
       "document.getElementById('bgst').textContent=j.bg?'вкл':'выкл';"
       "document.getElementById('bgms').textContent=j.bgms;},1000);</script>";
  p += "</body></html>";
  return p;
}

void fsSave() {
  static uint32_t lastSave = 0;
  if (millis() - lastSave < 15000) return;
  lastSave = millis();
  if (LittleFS.totalBytes() - LittleFS.usedBytes() < 8000)  // место кончается — начинаем файл заново
    LittleFS.remove("/log.txt");
  uint32_t from = (logTotal > LOG_LINES) ? logTotal - LOG_LINES : 0;
  fsFile = LittleFS.open("/log.txt", FILE_APPEND);
  if (!fsFile) return;
  for (uint32_t i = from; i < logTotal; i++)
    fsFile.println(logBuf[i % LOG_LINES]);
  fsFile.close();
}

void setup() {
  Serial.begin(115200);
  logln("=== granta_can_probe v2.1, старт ===");
  if (!LittleFS.begin(true)) logln("LittleFS: недоступен, лог только в RAM");
  if (!canInit()) { logln("TWAI: ОШИБКА инициализации (проверь RX16/TX17)"); }
  else logln("TWAI: OK, 500 kbit/s");
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  logln(String("AP: ") + AP_SSID + ", веб на http://" + WiFi.softAPIP().toString() + "/");
  Serial.printf("OTA-разделов в схеме памяти: %d\n", countOtaPartitions());

  server.on("/", []() { server.send(200, "text/html", htmlPage()); });
  server.on("/ota", sendOta);
  server.on("/otainfo", HTTP_GET, []() {
    server.send(200, "application/json",
      String("{\"otaN\":") + String(countOtaPartitions()) + "}");
  });
  server.on("/upload", HTTP_POST,
    []() {   // ответ после завершения загрузки
      if (otaDone) {
        server.send(200, "application/json", "{\"ok\":true,\"msg\":\"Прошивка записана и проверена\"}");
        otaRebootAt = millis() + 800;
      } else {
        server.send(500, "application/json", String("{\"ok\":false,\"msg\":\"") + otaMsg + "\"}");
      }
    },
    []() {   // приём данных
      HTTPUpload& up = server.upload();
      if (up.status == UPLOAD_FILE_START) {
        otaDone = false; otaMsg[0] = 0;
        String fn = up.filename;
        if (!fn.endsWith(".bin")) {
          // кавычек внутри сообщения нет — чтобы JSON оставался валидным
          snprintf(otaMsg, sizeof(otaMsg), "ОТКАЗ: файл не .bin — выбран файл «%s». Нужен скомпилированный .bin из Скетч -> Экспорт скомпилированного бинарника.", fn.c_str());
          return;                       // Update не начинаем — тело WebServer потребит сам
        }
        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
          snprintf(otaMsg, sizeof(otaMsg), "ОТКАЗ: %s (код %d)", otaErrText(Update.getError()), Update.getError());
          return;
        }
        Serial.printf("OTA: старт, файл %s\n", fn.c_str());
      } else if (up.status == UPLOAD_FILE_WRITE) {
        if (Update.isRunning() && !otaMsg[0])
          if (Update.write(up.buf, up.currentSize) != up.currentSize)
            snprintf(otaMsg, sizeof(otaMsg), "ОТКАЗ при записи: %s (код %d)", otaErrText(Update.getError()), Update.getError());
      } else if (up.status == UPLOAD_FILE_END) {
        if (Update.isRunning() && !otaMsg[0]) {
          if (Update.end(true)) {
            otaDone = true;
            Serial.println("OTA: успешно, перезагрузка");
          } else {
            snprintf(otaMsg, sizeof(otaMsg), "ОТКАЗ: %s (код %d)", otaErrText(Update.getError()), Update.getError());
          }
        }
      }
    });

  server.on("/run", []() { startRun(); server.send(200, "text/plain", "OK"); });
  server.on("/stop", []() { stopRun(); server.send(200, "text/plain", "OK"); });
  server.on("/bg", []() { backgroundOn = !backgroundOn; server.send(200, "text/plain", backgroundOn ? "BG ON" : "BG OFF"); });
  server.on("/bgms", []() {
    uint32_t ms = server.arg("ms").toInt();
    if (ms >= 20 && ms <= 60000) BG_PERIOD_MS = ms;
    server.send(200, "text/plain", String("BG = ") + BG_PERIOD_MS + " мс");
  });
  server.on("/clr", []() { logHead = 0; logTotal = 0; LittleFS.remove("/log.txt"); server.send(200, "text/plain", "OK"); });
  server.on("/log", []() {
    uint32_t since = server.arg("since").toInt();
    String out = "{\"total\":" + String(logTotal) + ",\"lines\":[";
    uint32_t from = (since > logTotal) ? logTotal : since;
    if (logTotal > LOG_LINES) from = (from < logTotal - LOG_LINES) ? logTotal - LOG_LINES : from;
    bool first = true;
    for (uint32_t i = from; i < logTotal; i++) {
      if (!first) out += ",";
      out += "\"" + logBuf[i % LOG_LINES] + "\"";
      first = false;
    }
    out += "],\"status\":\"" + String(running ? (String("шаг ") + (curStep + 1) + "/" + N_STEPS + ": " + RUN[curStep].name) : String("простой")) +
           "\",\"bg\":" + String(backgroundOn ? "true" : "false") + ",\"bgms\":" + String(BG_PERIOD_MS) + "}";
    server.send(200, "application/json", out);
  });
  server.on("/dl", []() {
    fsFile = LittleFS.open("/log.txt", FILE_READ);
    if (fsFile) { server.streamFile(fsFile, "text/plain"); fsFile.close(); }
    else {
      // отдадим из RAM
      String out = "";
      uint32_t from = (logTotal > LOG_LINES) ? logTotal - LOG_LINES : 0;
      for (uint32_t i = from; i < logTotal; i++) out += logBuf[i % LOG_LINES] + "\n";
      server.send(200, "text/plain", out);
    }
  });
  server.begin();
  logln("Веб: OK. Автостарт прогона через 3 с...");
  delay(3000);
  startRun();   // автопрогон при подаче питания
}

void loop() {
  server.handleClient();

  if (otaRebootAt && millis() > otaRebootAt) { delay(200); ESP.restart(); }
  pollCan();
  runner();
  background();
  heartbeat();
  fsSave();
}
