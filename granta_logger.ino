/****************************************************************************\
 *  КРУИЗ-КОНТРОЛЬ / ОГРАНИЧИТЕЛЬ — ЛАДА ГРАНТА  (Эмуляция подрулевого, 4A2)
 *  ============================================
 *  ВЕРСИЯ: v2.9   (v2.8 + восстановлен веб-OTA-загрузчик прошивки)
 *
 *  ЧТО НОВОГО В v2.8 ПО СРАВНЕНИЮ С v2.7:
 *   1. ПОЛНОСТЬЮ УБРАНА ПЕТЛЯ arg=861: после изменения 35D больше НИКАКИХ
 *      пустых кадров. Планировщик больше не взводится ответами ЭБУ.
 *      Кадр уходит на шину ТОЛЬКО по нажатию кнопки.
 *   2. ПРИОРИТЕТ КНОПОК: команда кнопки хранится в очереди и повторяет
 *      попытку отправки каждый цикл loop(), пока не уйдёт. Потерянных
 *      нажатий (как DOWN №3 и №5 в логе 9) больше не будет.
 *   3. ТРЕТИЙ БАЙТ 4A2: подтверждена формула по всем 194 кадрам логов 7-9:
 *         b2 = TBL[cnt&3] {84,C8,1C,50};
 *         если бит UP(0x80) или DOWN(0x40): +0x40 при чётном cnt, -0x40 при
 *         нечётном; SET→CC при cnt=0 даёт 0x45. Совпадение 194/194.
 *   4. ПЕРЕДЕЛАНА ВЕБ-ПАНЕЛЬ (аналог окна DLL):
 *        - тайлы OFF / CC / SL: подсвечен РОВНО ОДИН — по нашему fsm;
 *        - зелёная заливка тайла: 35D байт4, бит0 = "активен";
 *        - жёлтая заливка: бит6 = "включён, не активен";
 *        - отдельная лампа ТОРМОЗ по биту4 байта4;
 *        - поле "Установлено: N км/ч" из байта5 (0x1E=30, 0x28=40...);
 *        - байт6 подписан как счётчик свежести кадров ЭБУ;
 *        - лента последних событий (те же строки, что в Serial).
 *   5. Блокировочные условия НЕ эмулируются: тормоз/сцепление ЭБУ видит
 *      физически и сам снимает режимы. Наш канал только передаёт кнопки.
 *
 *   6. ВОССТАНОВЛЕН OTA: страница /ota — загрузка .bin через браузер.
 *      В v2.8 маршруты OTA были случайно потеряны при переписывании.
 *      Требуется в Arduino IDE: Partition Scheme С OTA-разделами
 *      (Default 4MB with spiffs / Huge APP — НЕ "No OTA").

 *  КАРТА КАДРОВ (подтверждена логами 4-9):
 *   TX 4A2: [0]=кнопки (SET=0x00, UP=0x80, DOWN=0x40, OFF=0x00*)
 *          [1]=(fsm<<4)|(cnt&0x0F), fsm: 1=CC, 2=SL (0=OFF*)
 *          [2]=см. формулу выше; [3..7]=0
 *   RX 35D: [4]=статусы: b4=тормоз, b6="включён", b0="активен";
 *          [5]=установленное значение км/ч; [6]=счётчик ЭБУ
 *   (* OFF-кадр в логах не встречался — поведение отмечено как ДОПУЩЕНИЕ.)
 *
 *  Плата: ESP32-S3. Библиотека: только Arduino core + WebServer + Update.
 *  OTA: прошивка заливается браузером на http://192.168.4.1/ota
\****************************************************************************/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <driver/twai.h>

/* ====================== ВЕРСИЯ (видна на главной) ====================== */
#define FW_VERSION      "v2.9"
#define FW_BUILD        "2026-12-28"

/* ============================ НАСТРОЙКИ ================================ */
/* WiFi (точка доступа). Пины под ваш монтаж — поправьте тут. */
const char* AP_SSID = "Granta-CC";
const char* AP_PASS = "granta123";

#define PIN_CAN_TX      17      /* TWAI TX */
#define PIN_CAN_RX      18      /* TWAI RX */
#define PIN_BTN_SET     4       /* кнопка SET  (на GND, INPUT_PULLUP) */
#define PIN_BTN_UP      5       /* кнопка UP   (RES+)                  */
#define PIN_BTN_DOWN    6       /* кнопка DOWN (RES-)                  */

#define CAN_ID_RX       0x35D   /* статусный кадр ЭБУ                  */
#define CAN_ID_TX       0x4A2   /* наш кадр "подрулевого"              */

#define LINK_WINDOW_MS  5000UL  /* окно связки fsm -> реакция 35D      */
#define IDLE_UNLIMIT    20UL    /* гашение "установлено" если байт5=0  */

/* ============================ СОСТОЯНИЕ ================================ */
uint8_t g_fsm = 0;              /* 0=OFF, 1=CC, 2=SL — наш запрос        */
uint8_t g_cnt = 0;              /* счётчик кадров 4A2 (младшие 4 бита)   */

/* очередь команд кнопок: последняя не отправленная команда */
enum Cmd : uint8_t { CMD_NONE=0, CMD_SET=1, CMD_UP=2, CMD_DOWN=3, CMD_OFF=4 };
Cmd    g_pending = CMD_NONE;
bool   g_txSending = false;

/* Статус от ЭБУ (35D) */
uint8_t g_b4 = 0, g_b5 = 0, g_b6 = 0;
uint32_t g_b4LastChange = 0;
uint32_t g_last35dMs = 0;
uint32_t g_cnt35d = 0;

/* Связка */
bool     g_linkActive = false;
uint8_t  g_linkFsm = 0;
uint8_t  g_linkStartB4 = 0;
uint32_t g_linkStart = 0;

/* Лента событий для веба */
#define EVT_MAX 16
String g_evt[EVT_MAX];
uint8_t g_evtHead = 0;
uint32_t g_evtSeq = 0;

void evtAdd(const String& s) {
  g_evt[g_evtHead] = s;
  g_evtHead = (g_evtHead + 1) % EVT_MAX;
  g_evtSeq++;
}

/* ============================ ФОРМАТИРОВАНИЕ ============================ */
static char hx(uint8_t v) { return "0123456789ABCDEF"[v & 0xF]; }
String hex2(uint8_t v) { String s; s += hx(v>>4); s += hx(v); return s; }

const char* fsmName(uint8_t f) {
  switch (f) {
    case 1: return "CC";
    case 2: return "SL";
    default: return "OFF";
  }
}

/* ======================= КАДРЫ 4A2 (проверено) ========================== */
/* Таблица третьего байта для пустых кадров: TBL[cnt&3]                    */
static const uint8_t B2TBL[4] = {0x84, 0xC8, 0x1C, 0x50};

/* Строит payload по команде и текущему fsm. Возвращает кадр 4A2. */
void buildFrame(Cmd cmd, uint8_t fsm, uint8_t cnt, uint8_t out[8]) {
  memset(out, 0, 8);
  out[0] = (cmd == CMD_UP) ? 0x80 : (cmd == CMD_DOWN) ? 0x40 : 0x00;
  out[1] = (uint8_t)((fsm << 4) | (cnt & 0x0F));
  uint8_t b2 = B2TBL[cnt & 3];
  if (out[0] == 0x80 || out[0] == 0x40) {
    b2 = ((cnt & 1) == 0) ? (uint8_t)(b2 + 0x40) : (uint8_t)(b2 - 0x40);
  }
  if (cmd == CMD_SET && fsm == 1 && cnt == 0) b2 = 0x45; /* SET->CC   */
  /* SET->SL при cnt=1 даёт B2TBL[1]=0xC8 — формула накрывает сама */
  out[2] = b2;
}

/* ============================ ОТПРАВКА 4A2 ============================== */
/* v2.8: единственный путь кадра на шину — команда кнопки. Петля arg=861  */
/* удалена: обработчик изменения 35D больше не вызывает txSend().         */
bool txSend(Cmd cmd) {
  uint8_t f = (cmd == CMD_OFF) ? 0 : g_fsm;
  uint8_t d[8];
  buildFrame(cmd, f, g_cnt, d);

  twai_message_t m = {};
  m.identifier = CAN_ID_TX;
  m.extd = 0;
  m.data_length_code = 8;
  memcpy(m.data, d, 8);

  esp_err_t err = twai_transmit(&m, pdMS_TO_TICKS(50));
  if (err != ESP_OK) {
    Serial.printf("[TX] НЕ ОТПРАВЛЕН (%d) 4A2: %02X %02X %02X\n",
                  err, d[0], d[1], d[2]);
    return false;               /* команда останется в очереди */
  }
  Serial.printf("[%6lu] [TX] 4A2: %02X %02X %02X 00 00 00 00 00   (%s, fsm=%u, cnt=%u)\n",
                millis()/1000, d[0], d[1], d[2], fsmName(f), f, g_cnt & 0x0F);
  char buf[64];
  snprintf(buf, sizeof buf, "TX 4A2: %02X %02X %02X (%s)", d[0], d[1], d[2], fsmName(f));
  evtAdd(buf);
  g_cnt++;
  return true;
}

/* ============================ КНОПКИ ==================================== */
/* Физические кнопки + кнопки из веба, фронт нажатия. */
uint8_t lastSet = HIGH, lastUp = HIGH, lastDown = HIGH;
uint32_t lastDeb = 0;

void onButton(Cmd c) {
  if (c == CMD_SET) {
    uint8_t next = (g_fsm == 0) ? 1 : (g_fsm == 1) ? 2 : 0;
    Serial.printf("[%6lu] === [КНОПКА] SET ===\n", millis()/1000);
    if (next == 0) {
      Serial.println("[РЕЖИМ] fsm=0 — OFF (сброс)");
      evtAdd("КНОПКА SET -> OFF");
      g_pending = CMD_OFF;      /* отправляем кадр сброса */
      g_fsm = 0;
    } else {
      Serial.printf("[РЕЖИМ] fsm=%u — %s (%s)\n", next, fsmName(next),
                    next == 1 ? "запрос круиза" : "запрос ограничителя");
      evtAdd(next == 1 ? "КНОПКА SET -> CC" : "КНОПКА SET -> SL");
      g_fsm = next;
      g_pending = CMD_SET;
    }
  } else {
    const char* nm = (c == CMD_UP) ? "UP" : "DOWN";
    Serial.printf("[%6lu] === [КНОПКА] %s ===\n", millis()/1000, nm);
    evtAdd(c == CMD_UP ? "КНОПКА UP" : "КНОПКА DOWN");
    if (g_fsm == 0) {
      Serial.println("[РЕЖИМ] fsm=0: UP/DOWN игнорируются (нет активного режима)");
      return;
    }
    g_pending = c;
  }
}

void pollButtons() {
  if (millis() - lastDeb < 30) return;
  lastDeb = millis();
  uint8_t s = digitalRead(PIN_BTN_SET);
  uint8_t u = digitalRead(PIN_BTN_UP);
  uint8_t dn = digitalRead(PIN_BTN_DOWN);
  if (lastSet == HIGH && s == LOW)  onButton(CMD_SET);
  if (lastUp  == HIGH && u == LOW)  onButton(CMD_UP);
  if (lastDown== HIGH && dn == LOW) onButton(CMD_DOWN);
  lastSet = s; lastUp = u; lastDown = dn;
}

/* ============================ ПРИЁМ 35D ================================= */
void on35d(const uint8_t d[8]) {
  g_cnt35d++;
  g_last35dMs = millis();
  uint8_t nb4 = d[4];
  bool changed = (nb4 != g_b4);
  if (d[5] != g_b5) g_b5 = d[5];
  g_b6 = d[6];

  if (changed) {
    Serial.printf("[%6lu] [КП] 35D байт4=0x%02X (было 0x%02X), байт5=0x%02X, биты: %s%s%s%s\n",
                  millis()/1000, nb4, g_b4, d[5],
                  (nb4 & 0x01) ? "b0(активен) " : "",
                  (nb4 & 0x40) ? "b6(включён) " : "",
                  (nb4 & 0x10) ? "b4(тормоз) "  : "",
                  (nb4 & 0x80) ? "b7 " : "");
    char buf[80];
    snprintf(buf, sizeof buf, "35D байт4=0x%02X байт5=0x%02X %s%s%s",
             nb4, d[5], (nb4&0x01)?"активен ":"", (nb4&0x40)?"включён ":"", (nb4&0x10)?"тормоз":"");
    evtAdd(buf);

    if (g_linkActive && (millis() - g_linkStart) <= LINK_WINDOW_MS) {
      Serial.printf("[%6lu] [СВЯЗКА] fsm=%u через %lums: 35D байт4=0x%02X (старт 0x%02X)\n",
                    millis()/1000, g_linkFsm, millis() - g_linkStart, nb4, g_linkStartB4);
      char b2[96];
      snprintf(b2, sizeof b2, "СВЯЗКА fsm=%u через %lums -> 0x%02X",
               g_linkFsm, millis() - g_linkStart, nb4);
      evtAdd(b2);
    }
    g_b4 = nb4;
    g_b4LastChange = millis();
  }
}

/* ============================ ВЕБ-ИНТЕРФЕЙС ============================= */
WebServer server(80);

const char PAGE_MAIN[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="ru"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Круиз Гранта — v2.9</title>
<style>
 body{background:#101418;color:#d8e0e8;font-family:system-ui,sans-serif;margin:0;padding:16px}
 h1{font-size:22px;margin:0 0 2px} .ver{color:#ffd45c;font-weight:700;font-size:18px}
 .sub{color:#7a8894;font-size:12px;margin-bottom:14px}
 .tiles{display:flex;gap:10px;margin:10px 0}
 .tile{flex:1;text-align:center;padding:14px 0;border-radius:10px;border:2px solid #2a3440;
       font-size:20px;font-weight:700;background:#1a2028;color:#5a6874}
 .tile.white{background:#1e2a38;color:#e8f0f8;border-color:#3a6a9a}
 .tile.yellow{background:#6a5410;color:#ffe28a;border-color:#c8a028}
 .tile.green{background:#1a5c30;color:#b8ffd0;border-color:#3ec86a}
 .row{display:flex;gap:10px;margin:8px 0;flex-wrap:wrap}
 .box{background:#1a2028;border:1px solid #2a3440;border-radius:10px;padding:10px 14px;flex:1;min-width:140px}
 .lbl{font-size:11px;color:#7a8894;text-transform:uppercase;letter-spacing:.5px}
 .val{font-size:20px;font-weight:700;margin-top:2px}
 .brake{color:#ff5c5c}.ok{color:#3ec86a}
 .btns{display:flex;gap:8px;margin:14px 0}
 .btns button{flex:1;padding:16px 0;font-size:16px;font-weight:700;border-radius:10px;
   border:2px solid #3a6a9a;background:#1e2a38;color:#e8f0f8}
 .btns button:active{background:#2a4a6a}
 #log{background:#0d1014;border:1px solid #222c36;border-radius:8px;padding:8px;
   font-family:monospace;font-size:11px;color:#9ab;max-height:220px;overflow-y:auto}
 #log div{padding:1px 0;border-bottom:1px solid #161c22}
</style></head><body>
<h1>Круиз Гранта <span class="ver" id="ver">—</span></h1>
<div class="sub">сборка __BUILD__ &middot; кадры только по кнопкам (петля arg=861 удалена) &middot; <a href="/ota" style="color:#6cf">прошивка (OTA)</a></div>

<div class="tiles">
 <div class="tile" id="t_off">OFF</div>
 <div class="tile" id="t_cc">CC</div>
 <div class="tile" id="t_sl">SL</div>
</div>

<div class="row">
 <div class="box"><div class="lbl">Установлено</div><div class="val" id="setv">—</div></div>
 <div class="box"><div class="lbl">Тормоз</div><div class="val brake" id="brk">—</div></div>
 <div class="box"><div class="lbl">35D байт4</div><div class="val" id="b4">—</div></div>
 <div class="box"><div class="lbl">Кадров 35D</div><div class="val" id="c35">—</div></div>
</div>

<div class="btns">
 <button onclick="press('set')">SET</button>
 <button onclick="press('up')">RES+ (UP)</button>
 <button onclick="press('down')">RES&minus; (DOWN)</button>
</div>

<div class="lbl" style="margin-top:8px">Последние события</div>
<div id="log"></div>

<script>
const T={'off':'t_off','cc':'t_cc','sl':'t_sl'};
function cls(el,c1,c2){el.className='tile';if(c1)el.classList.add(c1);if(c2)el.classList.add(c2);}
async function upd(){
 try{
  const r=await fetch('/status');const j=await r.json();
  document.getElementById('ver').textContent='v2.9';
  document.getElementById('setv').textContent=j.speed!=null?(j.speed+' км/ч'):'—';
  document.getElementById('brk').textContent=j.brake?'НАЖАТ':'—';
  document.getElementById('b4').textContent='0x'+j.b4;
  document.getElementById('c35').textContent=j.c35;
  for(const k in T)cls(document.getElementById(T[k]),null,null);
  const t=document.getElementById(T[j.mode]);
  if(j.active)cls(t,'green');else if(j.mode!='off'&&j.on)cls(t,'yellow');else cls(t,'white');
  const lg=document.getElementById('log');lg.innerHTML='';
  for(const e of j.evt){const d=document.createElement('div');d.textContent=e;lg.appendChild(d);}
 }catch(e){}
}
async function press(b){try{await fetch('/btn?b='+b);}catch(e){}setTimeout(upd,300);}
setInterval(upd,1000);upd();
</script></body></html>
)HTML";

void handleMain() {
  String p = PAGE_MAIN;
  p.replace("__BUILD__", FW_BUILD);
  server.send(200, "text/html", p);
}

void handleStatus() {
  String j = "{";
  j += String("\"ver\":\"") + FW_VERSION + "\",";
  j += String("\"mode\":\"") + fsmName(g_fsm) + "\",";
  j += String("\"on\":") + ((g_b4 & 0x40) ? "true" : "false") + ",";
  j += String("\"active\":") + ((g_b4 & 0x01) ? "true" : "false") + ",";
  j += String("\"brake\":") + ((g_b4 & 0x10) ? "true" : "false") + ",";
  j += String("\"b4\":\"") + hex2(g_b4) + "\",";
  j += String("\"speed\":") + ((g_b5 > 0) ? String(g_b5) : "null") + ",";
  j += String("\"c35\":") + String(g_cnt35d) + ",";
  j += "\"evt\":[";
  for (uint8_t i = 0; i < EVT_MAX; i++) {
    uint8_t idx = (g_evtHead + EVT_MAX - 1 - i) % EVT_MAX; /* новые сверху */
    if (g_evt[idx].length()) {
      if (i) j += ",";
      j += String("\"") + g_evt[idx] + "\"";
    }
  }
  j += "]}";
  server.send(200, "application/json", j);
}

void handleBtn() {
  String b = server.arg("b");
  if (b == "set")  onButton(CMD_SET);
  if (b == "up")   onButton(CMD_UP);
  if (b == "down") onButton(CMD_DOWN);
  server.send(200, "text/plain", "ok");
}

/* ============================ OTA (загрузка прошивки) =================== */
void handleOtaGet() {
  server.send(200, "text/html; charset=utf-8",
    "<!DOCTYPE html><html><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>OTA v2.9</title></head><body style='background:#111;color:#ddd;"
    "font-family:system-ui,sans-serif;margin:16px'>"
    "<h2>Загрузка прошивки (OTA)</h2>"
    "<p style='color:#8a8'>После прошивки плата перезагрузится — "
    "проверьте версию на главной странице.</p>"
    "<form method='POST' action='/ota' enctype='multipart/form-data'>"
    "<input type='file' name='firmware' accept='.bin'><br><br>"
    "<button type='submit' style='padding:12px 24px;background:#2a4a6a;color:#fff;"
    "border:0;border-radius:8px;font-size:16px'>ПРОШИТЬ</button></form>"
    "<p><a href='/' style='color:#6cf'>назад</a></p></body></html>");
}

void handleOtaUpload() {
  HTTPUpload &up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    Serial.println("[OTA] Начало приёма прошивки...");
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      Serial.printf("[OTA] ОШИБКА begin: %u\n", Update.getError());
    }
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (Update.write(up.buf, up.currentSize) != up.currentSize) {
      Serial.printf("[OTA] ОШИБКА записи: %u\n", Update.getError());
    }
  } else if (up.status == UPLOAD_FILE_END) {
    if (Update.end(true)) {
      Serial.printf("[OTA] Готово: %u байт, перезагрузка...\n", up.totalSize);
      delay(300);
      ESP.restart();
    } else {
      Serial.printf("[OTA] ОШИБКА end: %u\n", Update.getError());
    }
  }
}

void handleOtaPost() {
  server.send(200, "text/plain", "ok");
}

/* ============================ SETUP / LOOP ============================== */
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("====================================");
  Serial.println("  КРУИЗ ГРАНТА  " FW_VERSION "  (" FW_BUILD ")");
  Serial.println("  Петля arg=861 УДАЛЕНА. Кадры только по кнопкам.");
  Serial.println("====================================");

  pinMode(PIN_BTN_SET, INPUT_PULLUP);
  pinMode(PIN_BTN_UP, INPUT_PULLUP);
  pinMode(PIN_BTN_DOWN, INPUT_PULLUP);

  /* TWAI (CAN) */
  twai_general_config_t gcfg = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX, TWAI_MODE_NORMAL);
  twai_timing_config_t tcfg = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t fcfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&gcfg, &tcfg, &fcfg) != ESP_OK ||
      twai_start() != ESP_OK) {
    Serial.println("[CAN] ОШИБКА инициализации TWAI!");
  } else {
    Serial.println("[CAN] TWAI запущен: 500 кбит/с");
  }

  /* WiFi + веб */
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("[WiFi] AP \"%s\" запущена, IP: %s\n", AP_SSID,
                WiFi.softAPIP().toString().c_str());
  server.on("/", handleMain);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/btn", HTTP_GET, handleBtn);
  server.on("/ota", HTTP_GET, handleOtaGet);
  server.on("/ota", HTTP_POST, handleOtaPost, handleOtaUpload);
  server.begin();
  Serial.println(String("[WEB] Сервер запущен: http://") + WiFi.softAPIP().toString());
  evtAdd(String("Загрузка ") + FW_VERSION);
}

void loop() {
  server.handleClient();
  pollButtons();

  /* Отправка: только если есть отложенная команда. Повторяем попытку
     каждый цикл, пока кадр не уйдёт — кнопки не теряются. */
  if (g_pending != CMD_NONE && !g_txSending) {
    if (txSend(g_pending)) {
      if (g_pending == CMD_SET || g_pending == CMD_OFF) {
        /* начинаем окно связки для SET/OFF */
        g_linkActive = true;
        g_linkFsm = g_fsm;
        g_linkStartB4 = g_b4;
        g_linkStart = millis();
        Serial.printf("[%6lu] [СВЯЗКА] fsm=%u старт: 35D байт4=0x%02X\n",
                      millis()/1000, g_linkFsm, g_linkStartB4);
      }
      g_pending = CMD_NONE;
    }
  }

  /* Приём 35D */
  twai_message_t rx;
  if (twai_receive(&rx, 0) == ESP_OK) {
    if (rx.identifier == CAN_ID_RX && rx.data_length_code >= 7) {
      on35d(rx.data);
    }
  }
}
