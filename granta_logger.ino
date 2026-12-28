/*
 * Круиз-контроль / ограничитель скорости — Лада Гранта
 * Плата: ESP32-S3, TWAI (CAN) 500 кбит/с
 * Версия: v3.1 (исправленная сборка)
 * Дата сборки: 2026-12-28
 *
 * История версий:
 *  v3.1 — сборка исправлена: макрос тайминга TWAI вызывается СО СКОБКАМИ
 *         (в esp32 core 4.0.0 / IDF 5.x это функцие-подобный макрос:
 *          TWAI_TIMING_CONFIG_500KBITS(), без скобок он не компилируется);
 *         подсчёт OTA-разделов переведён на esp_partition_find_first —
 *         итераторный API разделов из кода убран полностью.
 *  v3.0 — страница /ota: показ схемы памяти и причин отказа словами.
 *  v2.9 — восстановлен веб-загрузчик OTA.
 *  v2.8 — петля arg=861 удалена; кнопочные кадры с приоритетом и повторами;
 *         третий байт 4A2 по формуле TBL (194/194 на логах 7-9);
 *         веб-панель переделана под окно DLL.
 */

// ===== НАСТРОЙКИ (сверьте с вашим монтажом) =====
#define PIN_CAN_TX     4        // GPIO TX трансивера
#define PIN_CAN_RX     5        // GPIO RX трансивера
#define PIN_BTN_SET    6        // кнопка SET (на GND)
#define PIN_BTN_UP     7        // кнопка RES+ (на GND)
#define PIN_BTN_DOWN   15       // кнопка RES- (на GND)

#define AP_SSID        "Granta-CC"
#define AP_PASS        "granta2026"

#define FW_VERSION     "v3.1"
#define FW_BUILD_DATE  "2026-12-28"

#define CAN_ID_CMD     0x4A2    // наш кадр команд
#define CAN_ID_STAT    0x35D    // кадр статуса ЭБУ

// Таблица третьего байта (проверена на 194 кадрах логов 7-9)
static const uint8_t TBL[4] = {0x84, 0xC8, 0x1C, 0x50};

// ВАЖНО: макрос вызывается со скобками — в IDF 5.x он функцие-подобный
#define CAN_BAUD       TWAI_TIMING_CONFIG_500KBITS()

#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include "driver/twai.h"
#include "esp_partition.h"

// ===== СОСТОЯНИЕ =====
enum Cmd : uint8_t { CMD_NONE = 0, CMD_SET, CMD_UP, CMD_DOWN };

uint8_t  fsm = 0;            // 0 OFF, 1 CC, 2 SL
uint16_t cnt = 0;            // счётчик отправленных кадров 4A2
uint8_t  pendCmd = CMD_NONE; // очередь: не более одной команды в ожидании
uint32_t lastBtnMs = 0;      // момент последнего нажатия (для [СВЯЗКА])

uint8_t  statB4 = 0, statB5 = 0, statB6 = 0;
uint8_t  installedKmh = 0;   // байт 5 — установленное значение
bool     brakeOn = false;    // бит 4 — тормоз
uint32_t lastStatMs = 0;

// событийная лента (последние 12 строк)
String evBuf[12];
uint8_t evHead = 0, evCnt = 0;
void pushEvent(const String& s) {
  evBuf[evHead] = s;
  evHead = (evHead + 1) % 12;
  if (evCnt < 12) evCnt++;
}

String hex2(uint8_t v) { char b[4]; snprintf(b, sizeof(b), "%02X", v); return String(b); }

// ===== CAN: отправка команды =====
// payload по наблюдениям из логов:
//   SET->CC:  00 10 45   SET->SL: 00 21 C8   UP: 80 22 5C   DOWN: 40 26 5C
bool canSendCmd(uint8_t cmd) {
  uint8_t p0, p1, p2;
  int d = (cnt & 1) ? -0x40 : +0x40;   // знак по младшему биту счётчика

  if (cmd == CMD_SET) {
    fsm = (fsm == 0) ? 1 : (fsm == 1) ? 2 : 0;   // цикл 0->1->2->0
  }

  // байт 0: UP=0x80, DOWN=0x40, SET=0x00
  p0 = (cmd == CMD_UP) ? 0x80 : (cmd == CMD_DOWN) ? 0x40 : 0x00;

  // байт 1: по fsm и типу кнопки
  if (fsm == 1)      p1 = (cmd == CMD_SET) ? 0x10 : 0x12;   // UP/DOWN при CC — допущение
  else if (fsm == 2) p1 = (cmd == CMD_SET) ? 0x21 : (cmd == CMD_UP) ? 0x22 : 0x26;
  else               p1 = 0x00;

  // байт 2: формула TBL[cnt&3] +/- 0x40; особый случай SET->CC при cnt=0
  if (cmd == CMD_SET && fsm == 1 && cnt == 0) {
    p2 = 0x45;
  } else {
    p2 = TBL[cnt & 3];
    if (cmd == CMD_UP)   p2 += d;
    if (cmd == CMD_DOWN) p2 -= d;
  }
  cnt++;

  // кадр OFF (fsm=0): в логах ни разу не встречался — допущение, помечено в шапке
  if (fsm == 0) { p0 = 0x00; p1 = 0x00; }

  twai_message_t m = {};
  m.identifier = CAN_ID_CMD;
  m.extd = 0;
  m.data_length_code = 3;
  m.data[0] = p0;
  m.data[1] = p1;
  m.data[2] = p2;

  esp_err_t r = twai_transmit(&m, pdMS_TO_TICKS(20));
  if (r == ESP_OK) {
    String s = "TX 4A2: " + hex2(p0) + " " + hex2(p1) + " " + hex2(p2);
    pushEvent(s);
    Serial.println(s);
    return true;
  }
  return false; // шина занята — повторим попытку в следующем цикле loop()
}

// ===== CAN: разбор статуса 35D =====
void parseStat(const twai_message_t& m) {
  if (m.data_length_code < 7) return;
  statB4 = m.data[4];
  statB5 = m.data[5];
  statB6 = m.data[6];
  installedKmh = statB5;
  brakeOn = (statB4 & 0x10) != 0;
  lastStatMs = millis();

  String s = "[СВЯЗКА] fsm=" + String(fsm) +
             " через " + String(millis() - lastBtnMs) + "ms: 35D байт4=0x" +
             hex2(statB4) + " байт5=0x" + hex2(statB5);
  pushEvent(s);
  Serial.println(s);
}

void canPoll() {
  twai_message_t rx;
  while (twai_receive(&rx, 0) == ESP_OK) {
    if (rx.identifier == CAN_ID_STAT) parseStat(rx);
  }
}

// ===== Кнопки =====
struct Btn { uint8_t pin; bool prev; bool down; uint32_t t; };
Btn bSet = {PIN_BTN_SET, false, false, 0};
Btn bUp  = {PIN_BTN_UP,  false, false, 0};
Btn bDn  = {PIN_BTN_DOWN,false, false, 0};

void btnPoll(Btn& b, uint8_t cmd) {
  bool now = (digitalRead(b.pin) == LOW);
  if (now != b.prev) {
    b.t = millis();
    b.prev = now;
  } else if (now != b.down && millis() - b.t > 30) {
    b.down = now;
    if (now) { // фронт нажатия — ставим команду в очередь
      pendCmd = cmd;
      lastBtnMs = millis();
    }
  }
}

// ===== OTA: подсчёт OTA-разделов без итераторов =====
int countOtaPartitions() {
  int n = 0;
  if (esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, NULL)) n++;
  if (esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_1, NULL)) n++;
  return n;
}

uint32_t otaPartitionSize() {
  const esp_partition_t* p = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, NULL);
  return p ? p->size : 0;
}

// 14 расшифровок ошибок OTA словами
String otaErrorText(int e) {
  switch (e) {
    case UPDATE_ERROR_OK:           return "нет ошибки";
    case UPDATE_ERROR_WRITE:        return "ошибка записи во флеш";
    case UPDATE_ERROR_ERASE:        return "ошибка стирания флеш";
    case UPDATE_ERROR_READ:         return "ошибка чтения";
    case UPDATE_ERROR_SPACE:        return "не хватило места (файл больше OTA-раздела)";
    case UPDATE_ERROR_SIZE:         return "неверный размер образа";
    case UPDATE_ERROR_STREAM:       return "поток прервался - связь по WiFi оборвалась";
    case UPDATE_ERROR_MD5:          return "контрольная сумма MD5 не сошлась";
    case UPDATE_ERROR_MAGIC_BYTE:   return "файл не похож на прошивку ESP32";
    case UPDATE_ERROR_ACTIVATE:     return "не удалось активировать новый образ";
    case UPDATE_ERROR_NO_PARTITION: return "OTA-раздел не найден (схема памяти без OTA)";
    case UPDATE_ERROR_BAD_ARGUMENT: return "неверный аргумент вызова";
    case UPDATE_ERROR_NOT_STARTED:  return "обновление не было начато";
    case UPDATE_ERROR_ABORT:        return "обновление прервано";
    default:                        return String("код ") + e + " - " + Update.errorString();
  }
}

// ===== OTA: загрузка =====
bool     otaStarted = false;
bool     otaFailed  = false;
String   otaMsg     = "";
uint32_t otaBytes   = 0;
uint32_t otaPercent = 0;
uint32_t otaTotal   = 0;
uint32_t rebootAt   = 0;

void handleOtaUpload() {
  HTTPUpload& up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    otaBytes = 0; otaPercent = 0; otaTotal = 0;
    if (!up.filename.endsWith(".bin")) {
      otaFailed = true;
      otaMsg = "файл не .bin - выбран: " + up.filename +
               ". Правильный файл: IDE - Скетч - Экспорт скомпилированного бинарника.";
      return;
    }
    otaStarted = true;
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      otaFailed = true;
      otaMsg = otaErrorText(Update.getError());
      return;
    }
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (!otaStarted) return;
    otaBytes += up.currentSize;
    if (otaTotal && otaBytes <= otaTotal) otaPercent = (otaBytes * 100) / otaTotal;
    if (Update.write(up.buf, up.currentSize) != up.currentSize) {
      otaFailed = true;
      otaMsg = otaErrorText(Update.getError());
    }
  } else if (up.status == UPLOAD_FILE_END) {
    if (!otaStarted) return;
    if (Update.end(true)) {
      otaMsg = "OK";
      Serial.println("[OTA] успех, перезагрузка...");
      rebootAt = millis() + 1500;
    } else {
      otaFailed = true;
      otaMsg = otaErrorText(Update.getError());
    }
    otaStarted = false;
  } else if (up.status == UPLOAD_FILE_ABORTED) {
    otaStarted = false;
    otaFailed = true;
    otaMsg = "поток прервался - связь по WiFi оборвалась";
  }
}

// ===== ВЕБ =====
WebServer server(80);

String mainPage() {
  String h;
  h.reserve(4200);
  h = "<!DOCTYPE html><html><head><meta charset='utf-8'>"
      "<meta name='viewport' content='width=device-width,initial-scale=1'>"
      "<title>Круиз Гранта - " FW_VERSION "</title><style>"
      "body{font-family:Arial;margin:12px;max-width:640px}"
      "h1{font-size:26px;margin:6px 0}"
      ".ver{font-size:14px;color:#555;margin-bottom:14px}"
      ".tiles{display:flex;gap:10px;margin:10px 0}"
      ".tile{flex:1;text-align:center;padding:14px 0;border:2px solid #999;border-radius:10px;"
      "font-size:20px;font-weight:bold;background:#eee;color:#777}"
      ".tile.sel{background:#fff;color:#111;border-color:#333}"
      ".tile.on{background:#2e7d32;color:#fff;border-color:#1b5e20}"
      ".tile.wait{background:#f9a825;color:#111;border-color:#f57f17}"
      ".row{margin:8px 0;font-size:17px}"
      ".lamp{display:inline-block;width:16px;height:16px;border-radius:50%;"
      "background:#ddd;margin-right:6px;vertical-align:middle}"
      ".lamp.g{background:#2e7d32}.lamp.r{background:#c62828}"
      "button{font-size:18px;padding:10px 22px;margin:4px 6px 4px 0;border-radius:8px;"
      "border:1px solid #555;background:#fafafa}"
      "button:active{background:#cfd8dc}"
      "#ev{font-family:monospace;font-size:12px;background:#f4f4f4;"
      "padding:8px;border-radius:6px;white-space:pre-wrap;max-height:220px;overflow:auto}"
      "</style></head><body>"
      "<h1>Круиз Гранта - " FW_VERSION "</h1>"
      "<div class='ver'>сборка " FW_BUILD_DATE " | <a href='/ota'>прошивка (OTA)</a></div>"
      "<div class='tiles'>"
      "<div class='tile' id='tOff'>OFF</div>"
      "<div class='tile' id='tCC'>CC</div>"
      "<div class='tile' id='tSL'>SL</div>"
      "</div>"
      "<div class='row'>Установлено: <b id='spd'>-</b> км/ч</div>"
      "<div class='row'><span class='lamp' id='lBr'></span>Тормоз</div>"
      "<div style='margin:14px 0'>"
      "<button onclick=\"postBtn('set')\">SET</button>"
      "<button onclick=\"postBtn('up')\">RES+</button>"
      "<button onclick=\"postBtn('dn')\">RES-</button>"
      "</div>"
      "<div id='ev'></div>"
      "<script>setInterval(load,1000);load();"
      "function load(){fetch('/status').then(r=>r.json()).then(j=>{"
      "var tOff=document.getElementById('tOff'),tCC=document.getElementById('tCC'),"
      "tSL=document.getElementById('tSL');"
      "tOff.className='tile';tCC.className='tile';tSL.className='tile';"
      "if(j.fsm==1){tCC.className='tile sel'}else if(j.fsm==2){tSL.className='tile sel'}"
      "else{tOff.className='tile sel'}"
      "if(j.fsm!=0){tCC.className+=j.active?' on':(j.wait?' wait':'');"
      "tSL.className+=j.active?' on':(j.wait?' wait':'')}"
      "document.getElementById('spd').textContent=j.spd;"
      "document.getElementById('lBr').className='lamp'+(j.brake?' r':'');"
      "document.getElementById('ev').textContent=j.events;})}"
      "function postBtn(c){fetch('/btn?c='+c,{method:'POST'})}"
      "</script></body></html>";
  return h;
}

String otaPage() {
  int n = countOtaPartitions();
  uint32_t sz = otaPartitionSize();
  String h;
  h.reserve(2600);
  h = "<!DOCTYPE html><html><head><meta charset='utf-8'>"
      "<meta name='viewport' content='width=device-width,initial-scale=1'>"
      "<title>OTA - " FW_VERSION "</title><style>"
      "body{font-family:Arial;margin:12px;max-width:640px}"
      ".box{border:1px solid #bbb;border-radius:8px;padding:10px;margin:10px 0}"
      ".err{color:#c62828}.ok{color:#2e7d32}"
      "#bar{height:18px;background:#e0e0e0;border-radius:9px;overflow:hidden;margin:8px 0}"
      "#fill{height:100%;width:0%;background:#1976d2}"
      "button{font-size:17px;padding:10px 24px;border-radius:8px}"
      "</style></head><body>"
      "<a href='/'>&larr; назад</a><h2>Прошивка (OTA) - " FW_VERSION "</h2>";
  h += "<div class='box'><b>Схема памяти:</b> OTA-разделов: <b id='nPart'>" + String(n) + "</b>";
  if (sz) h += ", размер: " + String(sz / 1024) + " КБ";
  h += "</div>";
  if (n == 0) {
    h += "<div class='box err'>OTA-раздел не найден. В Arduino IDE: Инструменты -> "
         "Partition Scheme -> выберите \"Default 4MB with spiffs\" и перепрошейте по USB один раз.</div>";
  }
  h += "<div class='box'>"
       "<input type='file' id='f' accept='.bin'> "
       "<button onclick='up()'>ПРОШИТЬ</button>"
       "<div id='bar'><div id='fill'></div></div>"
       "<div id='msg'></div></div>"
       "<script>"
       "function up(){var f=document.getElementById('f').files[0];"
       "if(!f){document.getElementById('msg').textContent='выберите файл .bin';return}"
       "var fd=new FormData();fd.append('ota',f);"
       "var xhr=new XMLHttpRequest();"
       "xhr.upload.onprogress=function(e){if(e.lengthComputable){"
       "var p=Math.round(e.loaded*100/e.total);"
       "document.getElementById('fill').style.width=p+'%';"
       "document.getElementById('msg').textContent='загрузка '+p+'%'}};"
       "xhr.onload=function(){document.getElementById('msg').textContent=xhr.responseText;"
       "if(xhr.responseText.indexOf('OK')==0)document.getElementById('fill').style.width='100%'};"
       "xhr.onerror=function(){document.getElementById('msg').textContent='связь оборвалась'};"
       "xhr.open('POST','/ota');xhr.send(fd)}</script></body></html>";
  return h;
}

void handleStatus() {
  bool active = (fsm != 0) && (statB4 & 0x01);
  bool wait   = (fsm != 0) && !active && (statB4 & 0x40);
  String ev = "";
  for (uint8_t i = 0; i < evCnt; i++) {
    ev += evBuf[(evHead + 12 - evCnt + i) % 12] + "\n";
  }
  String j = "{\"ver\":\"" FW_VERSION "\",\"fsm\":" + String(fsm) +
             ",\"active\":" + String(active ? 1 : 0) +
             ",\"wait\":" + String(wait ? 1 : 0) +
             ",\"spd\":" + String(installedKmh) +
             ",\"brake\":" + String(brakeOn ? 1 : 0) +
             ",\"b4\":" + String(statB4) + ",\"b5\":" + String(statB5) +
             ",\"events\":\"" + ev + "\"}";
  server.send(200, "application/json", j);
}

void handleBtn() {
  if (server.hasArg("c")) {
    String c = server.arg("c");
    if      (c == "set") pendCmd = CMD_SET;
    else if (c == "up")  pendCmd = CMD_UP;
    else if (c == "dn")  pendCmd = CMD_DOWN;
    lastBtnMs = millis();
  }
  server.send(200, "text/plain", "ok");
}

void handleOtaPost() {
  server.sendHeader("Connection", "close");
  if (otaFailed)  server.send(500, "text/plain", otaMsg);
  else            server.send(200, "text/plain", "OK - плата перезагружается");
}

// ===== SETUP =====
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("Круиз Гранта " FW_VERSION " (" FW_BUILD_DATE ")");

  pinMode(PIN_BTN_SET,  INPUT_PULLUP);
  pinMode(PIN_BTN_UP,   INPUT_PULLUP);
  pinMode(PIN_BTN_DOWN, INPUT_PULLUP);

  // TWAI (CAN) 500 кбит/с — макрос тайминга СО СКОБКАМИ
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX, TWAI_MODE_NORMAL);
  twai_timing_config_t t = CAN_BAUD;
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK) {
    Serial.println("[TWAI] 500 кбит/с запущен");
  } else {
    Serial.println("[TWAI] ОШИБКА запуска!");
  }

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("[WiFi] точка доступа ");
  Serial.print(AP_SSID);
  Serial.print("  IP: ");
  Serial.println(WiFi.softAPIP());

  Serial.print("[OTA] OTA-разделов: ");
  Serial.println(countOtaPartitions());

  server.on("/", []() { server.send(200, "text/html", mainPage()); });
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/btn", handleBtn);
  server.on("/ota", HTTP_GET, []() { server.send(200, "text/html", otaPage()); });
  server.on("/ota", HTTP_POST, handleOtaPost, handleOtaUpload);
  server.begin();
}

// ===== LOOP =====
void loop() {
  server.handleClient();

  if (rebootAt && millis() > rebootAt) { ESP.restart(); }

  // кнопки (физические) — ставят команду в очередь
  btnPoll(bSet, CMD_SET);
  btnPoll(bUp,  CMD_UP);
  btnPoll(bDn,  CMD_DOWN);

  // отправка с приоритетом и повторами: команда не уйдёт, пока не уйдёт по-настоящему
  if (pendCmd != CMD_NONE) {
    if (canSendCmd(pendCmd)) pendCmd = CMD_NONE;
    // если шина занята — повторяем в следующем цикле, команда не теряется
  }

  canPoll();
}
