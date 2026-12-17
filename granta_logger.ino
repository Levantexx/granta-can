// ============================================================
// CAN-логгер Лада Гранта (М74CAN): ESP32-S3 + Wi-Fi + TWAI 500 кбит/с
//
// ВЕРСИЯ 29 - живой монитор реакции ЭБУ + кадр по CRC-контракту:
//   * секция "ЖИВОЙ МОНИТОР" на главной странице: обороты, скорость,
//     тормоз, зажигание, лампы 35D, состояние кнопки круиза и ЛЕНТА
//     ИЗМЕНЕНИЙ байта4 0x35D - обновление 500 мс, реакция видна сразу;
//   * ЗАДЕРЖКА РЕАКЦИИ ЭБУ в мс: от посылки 4A2 до смены байта4 35D;
//   * расшифровка изменившихся битов по карте v24 прямо на странице;
//   * /test?action=crc: кадр 4A2 DLC 4 по контракту pflash_034:
//     {d0=режим<<4, d1=счётчик<<4, d2=0xFF^CRC8(poly 0x1D), d3=0};
//   * весь остальной код (лог, триггер, RealDash, OTA, терминал) не тронут.
//
// ВЕРСИЯ 28 - сборка прошивки в GitHub Actions (Arduino IDE больше не нужна):
//   правка скетча на GitHub -> Actions собирает .bin -> заливка через /ota.
//   Файл скетча переименован в granta_logger.ino, build.yml приведён к нему.
//
// ВЕРСИЯ 27 - v26 + веб-обновление прошивки:
//   * страница /ota: кнопка заливки .bin прямо из браузера (Update.h).
//     Файл .bin берётся из сборки Arduino IDE или из Artifacts GitHub
//     Actions. Заливается по Wi-Fi, плата сама перезагружается.
//     Кнопка "Обновление прошивки" - внизу главной страницы.
//   * ArduinoOTA (порт 3232) оставлен как резервный канал заливки
//     из Arduino IDE по сети.
//   Нужна Partition Scheme с двумя app-разделами (Default 4MB with spiffs - ок).
//
// ВЕРСИЯ 26 - v25.2 + правки:
//   * сканер круиза удалён полностью: панель, /scanstart /scanstop,
//     команды scan/scanstop/scanint/scandwell/scangap, авто-старт при "Старт",
//     реакции сканера в 35D, /scan.cfg. Лампы 35D и реакция на кнопки
//     круиза (ccWaiting) НЕ тронуты.
//   * лента событий объединена с логом: события пишутся в /log.txt строками
//     EV;мс;;;;;;;;;текст (один CSV с кадрами). При "Старт" в файл сначала
//     дописываются последние 12 строк ленты из памяти. Скачивание - ОДНОЙ
//     кнопкой (/raw, log.csv). /evsave, /events.txt и строка "Лента: N байт"
//     в статусе убраны; "Очистить ленту" осталось (чистит ленту в памяти).
// ВЕРСИЯ 24.3 - v24.2 + батч-лаборатория удалена полностью
//
//   * v24.3: батч-лаборатория удалена (панель на странице, команды
//     cc batch / ccbatch, переменные, вызовы в триге). Триг и стеки
//     не тронуты.
//   * v24.2: МИНИМАЛЬНЫЙ СТЕК - третья ступень fullstack: в файл пишутся
//     только 35D/4A2/C80 (TX 4A2/C80 и так пишутся), поток в файл падает
//     в сотни раз - хватит на минуты. Цикл: белый -> полный -> минимальный.
//   * v24.1: 1) hold: убрана строка holdDlc = 0, затиравшая dlc -
//     hold не стартовал никогда; 2) триг-буфер сбрасывается при новом
//     "Старт" (старые кадры не попадают в новый лог); 3) окно трига
//     +3с -> +8с и посылки пачек/скана держат окно открытым; 4) подписи
//     ламп в статусе и на странице приведены к карте v24 (0x40 жёлтая,
//     0x80 SL); 5) терминальные send/hold блокируются при скане/пачках;
//     убраны битые комментарии /*...*/ на странице.
//
//   * v24 КРИТИЧНО: лампы байта 4 кадра 35D были сдвинуты на бит.
//     Правильная карта (чекпоинт 29.11 + XML v4): 0x01 зелёная (удержание),
//     0x02 флаг мигания оранжевой, 0x40 жёлтая CC, 0x80 оранжевая SL.
//     В v23 стояло наоборот - в заезде зелёная показалась бы как "ЛИМИТ".
//   * v24 ТРИГГЕРНАЯ ЗАПИСЬ: в /log.txt пишутся ТОЛЬКО окна -1,5/+3 с
//     вокруг событий (реакция ЭБУ, кнопки круиза, посылки, тормоз).
//     Между окнами файл не растёт - полный стек на ходу больше не нужен.
//     Выключатель: кнопка "Триггер" на странице, команда trigger в терминале.
//     Наши TX тоже попадают в окно. При "Стоп" открытое окно доливается.
//     Полный стек остаётся как раньше, но в триг-режиме не используется.
//
//   * v23: буфер приёма TWAI расширен до 128 кадров (лечит потери
//     1F9/160 под полным стеком); в RealDash 3200 "едет" = скорость
//     > 1 км/ч или флаг 0x280.
//   * Полный стек: в лог пишутся ВСЕ кадры шины, а не только белый
//     список (35D 498 4A2 551 6E2 292 280). Нужно для поиска кадров
//     педали сцепления и любых новых сигналов. Выключил - снова белый
//     список. Режим виден в статусе и в ленте.
//   * v21: "Очистить ленту" чистит и очередь записи; лампы на странице
//     подписаны с hex-кодами (МИГ 0x40, ЗЕЛЁНАЯ 0x80, ...).
//   * v20: перед посылкой кнопки круиза (страница и терминал cc) в ленту
//     печатается текущее состояние байта4 0x35D.
//   * Логи больше не теряют кадры: приём кладёт кадры в RAM-буфер, SPIFFS
//     пишет из буфера в loop (метка времени - момент ПРИЁМА, не записи).
//   * В файл идут только ID из белого списка (35D 498 4A2 551 6E2 292 280)
//     и все наши TX. Быстрые кадры шины - только в терминал.
//   * Ротация лога - только на пустом буфере (лечит склеенные/обрезанные строки).
//   * "Старт" стирает старый /log.txt - файл всегда начинается начисто.
//     Повторный "Старт" во время записи лог не трогает.
//
//   * Быстрые кнопки: 01 (CC?), 02 (SL?), 04 (OK?) и остальные биты
//     байта 1 кадра 4A2 - каждая шлёт ОДИН кадр 4A2 00 XX.
//   * Ручная посылка: любой ID / dlc / байты прямо со страницы.
//   * Режим CAN переключается сам: при первом нажатии - txmode,
//     через 20 с после последней посылки - обратно в rxmode.
//   * Реакции ЭБУ печатаются в ленту и пишутся в /log.txt (EV;...).
//
// ИСТОРИЯ:
//   v29 - версия в интерфейсе и шапке - 28; сборка через GitHub Actions.
//   v27 - веб-обновление прошивки: страница /ota с кнопкой заливки .bin,
//     кнопка "Обновление прошивки" внизу главной страницы.
//   v26 - сканер круиза удалён; лента событий пишется в /log.txt (EV;...),
//     скачивание одним файлом /raw; /events.txt и /evsave убраны.
//   v24 - лампы d4 исправлены по закрытой карте; триггерная запись.
//   v23 - батч-лаборатория (пачки 4A2), буфер TWAI 128, RealDash
//     "едет" по живой скорости; v22 - полный стек (все ID в лог),
//     лампы с hex-кодами, "Очистить ленту" чистит и очередь записи.
//   v18 - hold больше не ломается (dlc не обнулялся); кнопки панели
//   шлют пачку кадров 500 мс (повтор каждые 100 мс), как рычажок.
//   v17 - ротация /events.txt и /log.txt (SPIFFS не переполняется);
//   автовозврат в rx не прерывает скан; HTML-скачивание убрано - только
//   CSV; при старте чистятся разросшиеся файлы, при <100 кБ свободно -
//   SPIFFS форматируется начисто (лечит фрагментацию).
//   v15 - фикс /events (читает /events.txt целиком, а не 12
//   строк из памяти).
//   v14 - лента дублируется в SPIFFS /events.txt; кнопки
//     "Скачать ленту" (/evsave).
//   v13 - диагностика SPIFFS и записи (сообщения об ошибках).
//   v12 - фикс кнопки "Старт скана" (шлёт все поля формы).
//
//   1) Веб-страница http://192.168.4.1 :
//      - статус (запись, обороты, скорость, тормоз, круиз, CAN)
//      - ПАНЕЛЬ КРУИЗА: быстрые кнопки 01..80 + ручная посылка
//      - запись: Старт / Стоп / Очистить лог / Скачать (CSV) +
//        лента событий (последние 12 строк, обновление 2 с)
//      - Тестовый прогон 4A2: ПОСЫЛКА / ЛЕСТНИЦА 8 битов / СТОП
//      - Режим CAN: txmode / rxmode
//      - Обновление прошивки: кнопка внизу -> страница /ota
//
//   2) Скачивание (ОДНА кнопка):
//      /raw      - CSV-файл: кадры + события (EV;...) одним файлом
//      Кадры, отправленные нами, помечены TX.
//
//   3) Вычитание ТОРМОЗА (бит 0x10 байта 4 кадра 0x35D):
//      - тормоз не даёт ложных побед: реакция сравнивается БЕЗ бита;
//      - нажатие/отпускание тормоза печатается в ленту событий;
//      - тормоз виден в статусе и в RealDash.
//
//   4) Ручная инъекция (терминал или веб-панель):
//      txmode / rxmode / send <ID> <dlc> [байты] /
//      hold <ID> <dlc> [байты] [мс] / sendstop
//      Защита: занятые ID шлются только со словом force.
//      Диагностические 7E0-7E7 - никогда.
//      КНОПКИ ПАНЕЛИ работают и на ходу - это их смысл.
//
//   5) Терминал 192.168.4.1:23 (Serial Wi-Fi Terminal):
//      quiet / verbose / start / stop / pause / resume / status /
//      clear / txmode / rxmode / send / hold / sendstop /
//      cc <XX> / help
//      По умолчанию ТИХИЙ: сводка раз в 2 с. Реакции ЭБУ печатаются
//      всегда, даже в тихом режиме.
//
//   6) RealDash 192.168.4.1:35000:
//      - сырые кадры шины как есть (13 байт: ID BE, dlc, 8 данных, порт);
//      - синтезированный кадр 0xC80 (3200): d0-1 обороты (BE, *0.125),
//        d2-3 скорость (BE, *0.01), d4 т-ОЖ (+40), d5 флаги круиза
//        (b0 green, b1 blink, b2 orange, b3 limiter),
//        d6 тормоз(b0)/зажигание(b1)/едет(b2).
//        XML v3/v4 остаётся совместимым.
//
//   7) Лог: CSV в SPIFFS /log.txt; события - строками EV;...; свои кадры - TX.
// ============================================================

#include <WiFi.h>
#include <WebServer.h>
#include <SPIFFS.h>
#include <driver/twai.h>
#include <ArduinoOTA.h>
#include <Update.h>

const char* AP_SSID = "CANGR";
const char* AP_PASS = "granta2026";
const char* OTA_PASS = "granta2026";   // пароль для OTA-заливки

#define CAN_TX_PIN GPIO_NUM_16
#define CAN_RX_PIN GPIO_NUM_17

// ------------------- состояние -------------------
bool logging = false;
bool fullStack = false;           // v22: полный стек - писать ВСЕ кадры
bool minStack = false;            // v24.2: минимальный стек - только 35D/4A2/C80
bool streamPaused = false;
bool quietMode = true;
File logFile;
unsigned long logBytes = 0;

WebServer server(80);
WiFiServer telnet(23);
WiFiClient telnetClient;
WiFiServer realdashSrv(35000);
WiFiClient rdClient;
unsigned long lastRdSend = 0;
unsigned long lastSummary = 0;
String cmdBuf = "";
unsigned long framesTotal = 0;
unsigned long txCount = 0;
unsigned long lastFlush = 0;
unsigned long logWriteErr = 0;   // ошибок записи в SPIFFS
bool spiffsOk = false;           // смонтирован ли SPIFFS
unsigned long evFileBytes = 0;   // размер файла ленты в SPIFFS

// --- разобранные значения ---
volatile float rpm = 0;            // 0x180 байты 0-1 BE *0.125
volatile float speedKmh = 0;       // 0x1F9 байты 2-3 BE *0.01
volatile int coolantTemp = -40;    // 0x551 байт 1 - 40
volatile bool engineOn = false;    // 0x160 байт 4 бит 0x10
volatile bool carMoving = false;   // 0x280 байт 4 != 0

// --- круиз (0x35D, байт 4) ---
volatile bool cruiseGreen = false;  // 0x01 зелёная - активное удержание (v24)
volatile bool cruiseBlink = false;  // 0x02 флаг мигания оранжевой (v24)
volatile bool cruiseLamp  = false;  // 0x40 жёлтая CC (v24)
volatile bool limiterLamp = false;  // 0x80 оранжевая SL (v24)
volatile bool brakeOn = false;      // 0x10 ТОРМОЗ
bool seen35D = false;
uint8_t last35Db4 = 0;
bool seen35Db4 = false;

// --- передача кадров ---
bool txMode = false;
bool manualAuto = false;           // мы в tx по вине веб-кнопок
unsigned long lastManualSend = 0;
uint32_t holdId = 0;
uint8_t holdData[8];
uint8_t holdDlc = 0;
unsigned long holdInterval = 100;
bool holdActive = false;
unsigned long lastHoldSend = 0;

// --- реакция на кнопки круиза (подсветка на странице) ---
uint8_t ccLastByte = 0;      // какой байт1 послали последним
bool ccWaiting = false;      // ждём реакцию ЭБУ
unsigned long ccWaitUntil = 0;
bool ccReaction = false;     // реакция зафиксирована
uint8_t ccMask = 0;          // маска изменившихся битов байта4 35D
unsigned long ccReactTime = 0;

// --- v29: живой монитор реакции ЭБУ ---
unsigned long ccSendTime = 0;   // момент последней посылки 4A2
unsigned long ccReactMs = 0;    // задержка реакции ЭБУ, мс
uint8_t crcCnt = 0;             // v29: счётчик CRC-кадра 0..15
struct HistEntry {
  unsigned long ms;             // момент смены байта4 35D
  uint8_t prev;                 // байт4 ДО (без бита тормоза)
  uint8_t now;                  // байт4 ПОСЛЕ (без бита тормоза)
};
#define HIST_MAX 12
HistEntry hist35D[HIST_MAX];
int histCount = 0, histPos = 0;

// --- v20: текущее состояние байта4 0x35D - печать перед посылкой кнопки ---
String ccStateNow() {
  if (!seen35Db4) return "35D ещё не приходил";
  return "35D байт4 = " + hex8(last35Db4);
}

// --- защита занятых ID ---
#define SEEN_MAX 64
uint32_t seenIds[SEEN_MAX];
unsigned long seenTime[SEEN_MAX];
int seenCount = 0;
const unsigned long SEEN_WINDOW_MS = 3000;

// --- лимиты файлов SPIFFS (ротация) ---
const unsigned long LOG_FILE_MAX = 900UL * 1024;  // лог: больше - заново

// --- лента событий ---
#define EV_MAX 12
String events[EV_MAX];
int evCount = 0;
int evPos = 0;

// --- v19: кольцевой буфер лога ---
struct LogEntry {
  uint32_t ms;
  uint32_t id;
  uint8_t  dlc;
  uint8_t  data[8];
  bool     tx;
};
#define LOG_BUF_MAX 256
LogEntry logBuf[LOG_BUF_MAX];
volatile int logBufHead = 0;     // сюда пишет приём
volatile int logBufTail = 0;     // отсюда пишет файл
volatile int logBufDropped = 0;  // потеряно при переполнении буфера

// --- v19: белый список ID для ФАЙЛА (быстрые ID - только в терминал) ---
const uint32_t LOG_WHITELIST[] = { 0x35D, 0x498, 0x4A2, 0x551, 0x6E2, 0x292, 0x280 };
bool logWanted(uint32_t id) {
  for (unsigned i = 0; i < sizeof(LOG_WHITELIST) / sizeof(LOG_WHITELIST[0]); i++)
    if (LOG_WHITELIST[i] == id) return true;
  return false;
}

// v24.2: минимальный стек - в файл пишутся только ключевые кадры.
// 4A2 и C80 - наши TX (попадают в лог через logTxFrame и без фильтра),
// этот фильтр фактически режет RX-поток до одной ламповой 35D.
const uint32_t MIN_WHITELIST[] = { 0x35D, 0x4A2, 0xC80 };
bool minWanted(uint32_t id) {
  for (unsigned i = 0; i < sizeof(MIN_WHITELIST) / sizeof(MIN_WHITELIST[0]); i++)
    if (MIN_WHITELIST[i] == id) return true;
  return false;
}

// v24.2: цикл режима стека одной кнопкой/командой:
// белый список -> ПОЛНЫЙ СТЕК -> МИНИМАЛЬНЫЙ СТЕК -> белый список
void cycleStackMode() {
  if (minStack) {
    minStack = false;
    pushEvent("Лог: белый список ID");
  } else if (fullStack) {
    fullStack = false; minStack = true;
    pushEvent("Лог: МИНИМАЛЬНЫЙ СТЕК (только 35D/4A2/C80)");
  } else {
    fullStack = true;
    pushEvent("Лог: ПОЛНЫЙ СТЕК (все ID)");
  }
}

bool logBufPush(uint32_t id, uint8_t dlc, const uint8_t *data, bool tx) {
  if (!logging) return true;
  int next = (logBufHead + 1) % LOG_BUF_MAX;
  if (next == logBufTail) { logBufDropped++; return false; }  // буфер полон
  LogEntry *e = &logBuf[logBufHead];
  e->ms = millis();           // метка ВРЕМЕНИ ПРИЁМА - вот что важно
  e->id = id;
  e->dlc = dlc;
  for (uint8_t i = 0; i < 8; i++) e->data[i] = (i < dlc) ? data[i] : 0;
  e->tx = tx;
  logBufHead = next;
  return true;
}

// выгрузка буфера в SPIFFS: без String, одна write() на строку
void drainLogBuffer() {
  if (!logFile) return;
  int written = 0;
  while (logBufTail != logBufHead && written < (fullStack ? 128 : 64)) {
    LogEntry *e = &logBuf[logBufTail];
    char line[80];
    char *p = line;
    p += snprintf(p, sizeof(line), "%lu;0x%lX;%u", (unsigned long)e->ms,
                  (unsigned long)e->id, (unsigned)e->dlc);
    for (uint8_t i = 0; i < 8; i++) {
      if (i < e->dlc) p += snprintf(p, sizeof(line) - (p - line), ";%02X", e->data[i]);
      else            p += snprintf(p, sizeof(line) - (p - line), ";--");
    }
    p += snprintf(p, sizeof(line) - (p - line), ";%s\n", e->tx ? "TX" : "RX");
    size_t n = (size_t)(p - line);
    if (logFile.write((const uint8_t *)line, n) != n) logWriteErr++;
    logBytes += n;
    logBufTail = (logBufTail + 1) % LOG_BUF_MAX;
    written++;
  }
  if (logBufDropped) {
    Serial.println("!!! Буфер лога переполнялся, потеряно кадров: " + String(logBufDropped));
    logBufDropped = 0;
  }
}

// --- v24: триггерная запись - в файл идут только окна вокруг событий ---
bool trigMode = false;                    // вкл/выкл триггерного режима
#define TRIG_BUF_MAX 4000                 // не хватает памяти - уменьши до 2000
const unsigned long TRIG_PRE_MS  = 1500;  // история ДО события
const unsigned long TRIG_POST_MS = 8000;  // запись ПОСЛЕ события (v24.1: 8с - влезает проба скана 8с и хвост мигания)
struct TrigEntry {
  uint32_t ms;
  uint32_t id;
  uint8_t  dlc;
  uint8_t  data[8];
  bool     tx;
};
TrigEntry trigBuf[TRIG_BUF_MAX];
volatile int trigHead = 0, trigTail = 0;
volatile int trigDropped = 0;
unsigned long trigOpenUntil = 0;          // окно открыто до этого времени

void triggerRecord() {
  if (trigMode && logging) trigOpenUntil = millis() + TRIG_POST_MS;
}

bool trigBufPush(uint32_t id, uint8_t dlc, const uint8_t *data, bool tx) {
  if (!logging || !trigMode) return true;
  int next = (trigHead + 1) % TRIG_BUF_MAX;
  if (next == trigTail) { trigDropped++; return false; }
  TrigEntry *e = &trigBuf[trigHead];
  e->ms = millis();
  e->id = id;
  e->dlc = dlc;
  for (uint8_t i = 0; i < 8; i++) e->data[i] = (i < dlc) ? data[i] : 0;
  e->tx = tx;
  trigHead = next;
  return true;
}

// v24: в файл пишутся только окна вокруг событий; между окнами буфер
// хранит последние ~1,5 с потока, старое выкидывается без записи
void drainTrigBuffer(bool force) {
  if (!logging || !logFile || !trigMode) return;
  unsigned long now = millis();
  if (force || now < trigOpenUntil) {
    int written = 0;
    while (trigTail != trigHead && written < 400) {
      TrigEntry *e = &trigBuf[trigTail];
      char line[80];
      char *p = line;
      p += snprintf(p, sizeof(line), "%lu;0x%lX;%u", (unsigned long)e->ms,
                    (unsigned long)e->id, (unsigned)e->dlc);
      for (uint8_t i = 0; i < 8; i++) {
        if (i < e->dlc) p += snprintf(p, sizeof(line) - (p - line), ";%02X", e->data[i]);
        else            p += snprintf(p, sizeof(line) - (p - line), ";--");
      }
      p += snprintf(p, sizeof(line) - (p - line), ";%s\n", e->tx ? "TX" : "RX");
      size_t n = (size_t)(p - line);
      if (logFile.write((const uint8_t *)line, n) != n) logWriteErr++;
      logBytes += n;
      trigTail = (trigTail + 1) % TRIG_BUF_MAX;
      written++;
    }
  } else {
    // окно закрыто: храним только последние TRIG_PRE_MS потока
    while (trigTail != trigHead && trigBuf[trigTail].ms < now - TRIG_PRE_MS)
      trigTail = (trigTail + 1) % TRIG_BUF_MAX;
  }
  if (trigDropped) {
    Serial.println("!!! Триг-буфер переполнялся, потеряно кадров: " + String(trigDropped));
    trigDropped = 0;
  }
}

// --- v26: очередь ленты -> EV-строки в /log.txt (pushEvent не блокирует CAN) ---
#define EVQ_MAX 16
String evQueue[EVQ_MAX];
int evQHead = 0, evQTail = 0;
int evQDropped = 0;

void drainEventQueue() {
  while (evQTail != evQHead) {
    String line = evQueue[evQTail];
    evQTail = (evQTail + 1) % EVQ_MAX;
    if (logging && logFile) {   // события пишутся только в идущий лог
      String out = line + "\n";
      size_t n = out.length();
      if (logFile.write((const uint8_t *)out.c_str(), n) != n) logWriteErr++;
      logBytes += n;
    }
  }
  if (evQDropped) {
    Serial.println("Лента: очередь переполнялась, потеряно строк: " + String(evQDropped));
    evQDropped = 0;
  }
}

// ============================================================
// Вспомогательное
// ============================================================
void telnetSay(const String &msg) {
  if (telnetClient && telnetClient.connected()) telnetClient.println(msg);
}

void pushEvent(const String &msg) {
  // v24: события открывают окно триггерной записи
  if (msg.startsWith("!!") || msg.startsWith("Тормоз:") ||
      msg.startsWith("Кнопка круиза:") || msg.startsWith("Послано:"))
    triggerRecord();
  String line = String(millis()) + " мс: " + msg;
  events[evPos] = line;
  evPos = (evPos + 1) % EV_MAX;
  if (evCount < EV_MAX) evCount++;
  telnetSay(msg);   // терминал - сразу, файл - через очередь
  // v26: в очередь кладём готовую EV-строку для /log.txt
  String fmsg = msg;
  fmsg.replace(';', ':');   // ";" в тексте сломала бы колонки CSV
  int next = (evQHead + 1) % EVQ_MAX;
  if (next == evQTail) { evQDropped++; return; }
  evQueue[evQHead] = "EV;" + String(millis()) + ";;;;;;;;;" + fmsg;
  evQHead = next;
}

String hex8(uint8_t v) {
  String s = String(v, HEX);
  if (s.length() < 2) s = "0" + s;
  s.toUpperCase();
  return s;
}

String hexId(uint32_t v) {
  String s = String(v, HEX);
  s.toUpperCase();
  return "0x" + s;
}

int parseHexBytes(String s, uint8_t *out, int maxN) {
  int n = 0;
  s.trim();
  while (s.length() && n < maxN) {
    int sp = s.indexOf(' ');
    String tok = (sp < 0) ? s : s.substring(0, sp);
    tok.trim();
    if (tok.length()) {
      tok.replace("0x", "");
      tok.replace("0X", "");
      out[n++] = (uint8_t)strtoul(tok.c_str(), 0, 16);
    }
    if (sp < 0) break;
    s = s.substring(sp + 1);
  }
  return n;
}

uint32_t parseHexId(String s) {
  s.trim();
  s.replace("0x", "");
  s.replace("0X", "");
  return (uint32_t)strtoul(s.c_str(), 0, 16);
}

String getEventsText() {
  String s;
  int start = (evPos - evCount + EV_MAX) % EV_MAX;
  for (int i = 0; i < evCount; i++) {
    s += events[(start + i) % EV_MAX];
    s += "\n";
  }
  return s;
}

// ============================================================
// CAN
// ============================================================
void twaiInit(bool listenOnly) {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      CAN_TX_PIN, CAN_RX_PIN,
      listenOnly ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL);
  g.rx_queue_len = 128;   // v23: буфер приёма - лечим потери 1F9/160
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  twai_driver_install(&g, &t, &f);
  twai_start();
}

void setCanMode(bool listenOnly) {
  if (listenOnly && !txMode) return;    // уже в приёме
  if (!listenOnly && txMode) return;    // уже в передаче
  twai_stop();
  twai_driver_uninstall();
  twaiInit(listenOnly);
  txMode = !listenOnly;
  if (!txMode) {
    holdActive = false;
  }
}

void registerSeen(uint32_t id) {
  for (int i = 0; i < seenCount; i++) {
    if (seenIds[i] == id) { seenTime[i] = millis(); return; }
  }
  if (seenCount < SEEN_MAX) {
    seenIds[seenCount] = id;
    seenTime[seenCount] = millis();
    seenCount++;
  } else {
    int oldest = 0;
    for (int i = 1; i < SEEN_MAX; i++)
      if (seenTime[i] < seenTime[oldest]) oldest = i;
    seenIds[oldest] = id;
    seenTime[oldest] = millis();
  }
}

bool idBusyOnBus(uint32_t id) {
  unsigned long now = millis();
  for (int i = 0; i < seenCount; i++) {
    if (seenIds[i] == id && (now - seenTime[i]) < SEEN_WINDOW_MS) return true;
  }
  return false;
}

bool isDiagnosticId(uint32_t id) { return (id >= 0x7E0 && id <= 0x7E7); }

void logTxFrame(uint32_t id, uint8_t dlc, const uint8_t *data) {
  // v24: в триг-режиме наши TX попадают в окно вокруг события
  if (logging && trigMode) trigBufPush(id, dlc, data, true);
  else logBufPush(id, dlc, data, true);
}

bool doSendFrame(uint32_t id, uint8_t dlc, const uint8_t *data) {
  if (!txMode) return false;
  if (dlc > 8) dlc = 8;
  twai_message_t msg;
  msg.identifier = id;
  msg.extd = 0;
  msg.rtr = 0;
  msg.data_length_code = dlc;
  for (uint8_t i = 0; i < dlc; i++) msg.data[i] = data[i];
  bool ok = twai_transmit(&msg, pdMS_TO_TICKS(50)) == ESP_OK;
  if (ok) {
    txCount++;
    logTxFrame(id, dlc, data);
    // v29: момент посылки 4A2 - для расчёта задержки реакции ЭБУ
    if (id == 0x4A2) { ccSendTime = millis(); ccReactMs = 0; }
  }
  return ok;
}

// ============================================================
// Лог
// ============================================================
void startLogging() {
  if (!spiffsOk) {
    pushEvent("!!! ЗАПИСЬ НЕВОЗМОЖНА: SPIFFS не смонтирован "
              "(проверьте Partition Scheme в Arduino IDE)");
    return;
  }
  if (logging) { pushEvent("Запись уже идёт - файл не тронут"); return; }
  long freeKB = (long)((SPIFFS.totalBytes() - SPIFFS.usedBytes()) / 1024);
  if (freeKB < 50)
    pushEvent("!!! SPIFFS почти полон (свободно " + String(freeKB) +
              " кБ) - нажмите Очистить лог");
  // v19: старый лог стирается - файл всегда начинается начисто
  drainLogBuffer();
  if (logFile) logFile.close();
  SPIFFS.remove("/log.txt");
  File h = SPIFFS.open("/log.txt", FILE_WRITE);
  if (!h) {
    pushEvent("!!! ОШИБКА: не удалось создать /log.txt (свободно " +
              String(freeKB) + " кБ)");
    return;
  }
  h.println("ms;id;dlc;d0;d1;d2;d3;d4;d5;d6;d7;src");
  h.close();
  logFile = SPIFFS.open("/log.txt", FILE_APPEND);
  if (!logFile) {
    pushEvent("!!! ЗАПИСЬ НЕВОЗМОЖНА: /log.txt не открывается");
    return;
  }
  logWriteErr = 0;
  logBytes = 0;
  logBufHead = 0; logBufTail = 0; logBufDropped = 0;
  // v26: контекст пробы - последние строки ленты из памяти в начало файла
  for (int i = 0; i < evCount; i++) {
    int idx = (evPos - evCount + i + EV_MAX) % EV_MAX;   // от старых к новым
    String t = events[idx];            // "N мс: текст"
    String out;
    int sp = t.indexOf(" мс: ");
    if (sp >= 0) {
      String ms  = t.substring(0, sp);
      String txt = t.substring(sp + 5);
      txt.replace(';', ':');
      out = "EV;" + ms + ";;;;;;;;;" + txt + "\n";
    } else {
      String txt = t;
      txt.replace(';', ':');
      out = "EV;0;;;;;;;;;" + txt + "\n";
    }
    size_t n = out.length();
    if (logFile.write((const uint8_t *)out.c_str(), n) != n) logWriteErr++;
    logBytes += n;
  }
  trigHead = 0; trigTail = 0; trigDropped = 0; trigOpenUntil = 0; // v24.1
  logging = true;
  pushEvent(String("Запись: лог начат с чистого файла, свободно ") + String(freeKB) +
            " кБ, " +
            (fullStack ? "ПОЛНЫЙ СТЕК (все ID)" : (minStack ? "МИНИМАЛЬНЫЙ СТЕК (35D/4A2/C80)" : "белый список")));
}

void stopLogging() {
  if (!logging) return;
  drainLogBuffer();
  if (trigMode) drainTrigBuffer(true);   // v24: долить открытое окно в файл
  drainEventQueue();                     // v26: долить очередь ленты в файл
  pushEvent("Запись остановлена: в логе " + String(logBytes) +
            " байт" + (logWriteErr ? (" (ошибок записи " + String(logWriteErr) + ")") : ""));
  drainEventQueue();                     // v26: и само событие "остановлена" - в файл
  logging = false;
  if (logFile) logFile.close();
}

void clearLog() {
  if (!spiffsOk) { pushEvent("SPIFFS не смонтирован - нечего чистить"); return; }
  if (logging) stopLogging();
  SPIFFS.remove("/log.txt");
  logBytes = 0;
  pushEvent("Лог очищен");
}


// ============================================================
// Разбор кадров
// ============================================================
void processFrame(twai_message_t *m) {
  framesTotal++;
  registerSeen(m->identifier);
  uint8_t dlc = m->data_length_code;

  // пересылка сырых кадров в RealDash
  if (rdClient && rdClient.connected()) {
    uint8_t pkt[13];
    pkt[0] = (uint8_t)(m->identifier >> 8);
    pkt[1] = (uint8_t)(m->identifier & 0xFF);
    pkt[2] = dlc;
    for (uint8_t i = 0; i < 8; i++) pkt[3 + i] = (i < dlc) ? m->data[i] : 0;
    pkt[11] = 0;
    pkt[12] = 0;
    rdClient.write(pkt, 13);
  }

  // декодирование
  if (m->identifier == 0x180 && dlc >= 2)
    rpm = ((m->data[0] << 8) | m->data[1]) * 0.125;
  if (m->identifier == 0x1F9 && dlc >= 4)
    speedKmh = ((m->data[2] << 8) | m->data[3]) * 0.01;
  if (m->identifier == 0x551 && dlc >= 2)
    coolantTemp = (int)m->data[1] - 40;
  if (m->identifier == 0x160 && dlc >= 5)
    engineOn = (m->data[4] & 0x10) != 0;
  if (m->identifier == 0x280 && dlc >= 5)
    carMoving = (m->data[4] != 0);

  if (m->identifier == 0x35D && dlc >= 5) {
    uint8_t b4 = m->data[4];
    bool nb = (b4 & 0x10) != 0;
    if (seen35Db4 && nb != brakeOn)
      pushEvent(nb ? "Тормоз: НАЖАТ" : "Тормоз: ОТПУЩЕН");
    brakeOn = nb;
    // v24: карта байта 4 закрыта чекпоинтом + XML v4:
    // 0x01 зелёная (удержание), 0x02 флаг мигания, 0x40 жёлтая CC, 0x80 оранжевая SL
    cruiseGreen = (b4 & 0x01) != 0;   // зелёная - удержание
    cruiseBlink = (b4 & 0x02) != 0;   // флаг мигания оранжевой
    cruiseLamp  = (b4 & 0x40) != 0;   // жёлтая CC
    limiterLamp = (b4 & 0x80) != 0;   // оранжевая SL

    // реакция на кнопку круиза: сравнение с ПРЕДЫДУЩИМ байтом4 (без тормоза)
    if (ccWaiting) {
      uint8_t prevB = last35Db4 & (uint8_t)~0x10;
      uint8_t nowB = b4 & (uint8_t)~0x10;
      if (prevB != nowB) {
        ccWaiting = false;
        ccReaction = true;
        ccMask = nowB ^ prevB;
        ccReactTime = millis();
        // v29: задержка реакции ЭБУ - от посылки 4A2 до смены байта4
        if (ccSendTime && millis() >= ccSendTime) ccReactMs = millis() - ccSendTime;
        String bits = "";
        for (int k = 7; k >= 0; k--)
          if (ccMask & (1 << k)) bits += "b" + String(k) + " ";
        pushEvent("!! ЭБУ ОТРЕАГИРОВАЛ на 4A2 00 " + hex8(ccLastByte) +
                  ": байт4 0x" + hex8(prevB) + " -> 0x" + hex8(nowB) +
                  " биты: " + bits);
      }
    }
    // v29: лента изменений байта4 35D (без тормозного бита 0x10)
    uint8_t smB = b4 & (uint8_t)~0x10;
    if (seen35Db4 && smB != (last35Db4 & (uint8_t)~0x10)) {
      hist35D[histPos].ms = millis();
      hist35D[histPos].prev = last35Db4 & (uint8_t)~0x10;
      hist35D[histPos].now = smB;
      histPos = (histPos + 1) % HIST_MAX;
      if (histCount < HIST_MAX) histCount++;
    }
    last35Db4 = b4;
    seen35D = true;
    seen35Db4 = true;
  }

  // v24: в триг-режиме ВСЕ кадры идут в триг-буфер (в файл - только окна
  // вокруг событий); иначе - полный стек пишет ВСЕ, иначе белый список
  if (logging && trigMode)
    trigBufPush(m->identifier, dlc, m->data, false);
  else if (logging && (fullStack || (minStack && minWanted(m->identifier)) || logWanted(m->identifier)))
    logBufPush(m->identifier, dlc, m->data, false);

  // подробный режим в терминал
  if (!quietMode && !streamPaused && telnetClient && telnetClient.connected()) {
    String line = hexId(m->identifier) + " dlc=" + String(dlc) + ":";
    for (uint8_t i = 0; i < dlc; i++) line += " " + hex8(m->data[i]);
    telnetSay(line);
  }
}

// ============================================================
// RealDash: синтез кадра 0xC80
// ============================================================
void sendRdSynth() {
  uint8_t pkt[13];
  pkt[0] = 0x0C;
  pkt[1] = 0x80;
  pkt[2] = 8;
  uint16_t rv = (uint16_t)(rpm * 8.0);
  if (rpm * 8.0 > 65535) rv = 65535;
  uint16_t sv = (uint16_t)(speedKmh * 100.0);
  if (speedKmh * 100.0 > 65535) sv = 65535;
  pkt[3] = (uint8_t)(rv >> 8);
  pkt[4] = (uint8_t)(rv & 0xFF);
  pkt[5] = (uint8_t)(sv >> 8);
  pkt[6] = (uint8_t)(sv & 0xFF);
  int t = coolantTemp + 40;
  if (t < 0) t = 0;
  if (t > 255) t = 255;
  pkt[7] = (uint8_t)t;
  pkt[8] = (uint8_t)((cruiseGreen ? 0x01 : 0) | (cruiseBlink ? 0x02 : 0) |
                     (cruiseLamp ? 0x04 : 0) | (limiterLamp ? 0x08 : 0));
  // v23: "едет" = скорость из 1F9 > 1 км/ч или флаг 0x280
  bool rdMoving = carMoving || speedKmh > 1.0;
  pkt[9] = (uint8_t)((brakeOn ? 0x01 : 0) | (engineOn ? 0x02 : 0) | (rdMoving ? 0x04 : 0));
  pkt[10] = 0;
  pkt[11] = 0;
  pkt[12] = 0;
  rdClient.write(pkt, 13);
}

// ============================================================
// Веб-страница
// ============================================================
String getStatusText() {
  String s;
  s += "Запись: ";
  s += logging ? "идёт" : "остановлена";
  s += ", лог " + String(logBytes) + " байт";
  s += fullStack ? " | ПОЛНЫЙ СТЕК (все ID)"
         : (minStack ? " | МИНИ-СТЕК (35D/4A2/C80)" : " | белый список");
  if (logWriteErr) s += " (ошибок записи " + String(logWriteErr) + ")";
  s += "\n";
  if (trigMode) {
    s += "ТРИГГЕР: вкл (окно -" + String(TRIG_PRE_MS) + "/+" + String(TRIG_POST_MS) + " мс)";
    s += " | буфер " + String((trigHead - trigTail + TRIG_BUF_MAX) % TRIG_BUF_MAX) +
         "/" + String(TRIG_BUF_MAX);
    if (trigDropped) s += " | потеряно " + String(trigDropped);
    s += (millis() < trigOpenUntil) ? " | окно ОТКРЫТО\n" : " | окно закрыто\n";
  }
  s += "Буфер лога: " + String((logBufHead - logBufTail + LOG_BUF_MAX) % LOG_BUF_MAX) +
       "/" + String(LOG_BUF_MAX) + "\n";
  s += "Обороты: " + String(rpm, 0) + " | Скорость: " + String(speedKmh, 1) +
       " км/ч | т-ОЖ: " + String(coolantTemp) + "\n";
  s += "Тормоз: ";
  s += brakeOn ? "НАЖАТ" : "нет";
  s += " | Зажигание: ";
  s += engineOn ? "вкл" : "выкл";
  s += "\n";
  s += "Круиз 35D: ";
  s += cruiseGreen ? "зелёная " : "";
  s += cruiseBlink ? "миг " : "";
  s += cruiseLamp ? "жёлтая " : "";
  s += limiterLamp ? "SL " : "";
  s += "\n";
  s += "CAN: ";
  s += txMode ? "ПЕРЕДАЧА (tx)" : "приём (rx)";
  s += " | кадров: " + String(framesTotal) + " (своих TX: " + String(txCount) + ")\n";
  if (txMode && manualAuto) {
    unsigned long left = (millis() - lastManualSend < 20000)
                             ? (20000 - (millis() - lastManualSend)) / 1000 + 1
                             : 0;
    s += "Автовозврат в rx через " + String(left) + " с\n";
  }
  long freeKB = spiffsOk ? (long)((SPIFFS.totalBytes() - SPIFFS.usedBytes()) / 1024) : -1;
  s += "Свободно: " + (freeKB < 0 ? String("n/a") : String(freeKB) + " кБ");
  return s;
}

void handleRoot() {
  String p = R"rawliteral(<!DOCTYPE html>
  <html>
  <head>
  <meta charset='utf-8'>
  <meta name='viewport' content='width=device-width,initial-scale=1'>
  <title>Гранта CAN v29</title>
  <style>
  body{font-family:sans-serif;margin:10px;background:#14141a;color:#ddd}
  h2{color:#8cf;margin:6px 0}h3{color:#8cf;margin:16px 0 6px}
  button,.btn{display:inline-block;margin:3px;padding:8px 14px;font-size:15px;
  border:0;border-radius:6px;background:#2a6;color:#fff;text-decoration:none}
  .b2{background:#555}.b3{background:#a62}
  button.sent{outline:3px solid #fd0}
  #st,#ev{white-space:pre-wrap;background:#1c1c1c;padding:8px;border-radius:6px}
  #ev{max-height:260px;overflow-y:auto;font-size:13px}
  input{background:#222;color:#eee;border:1px solid #555;padding:6px;margin:2px;width:90px}
  .note{font-size:12px;color:#999}
  .lamp{display:inline-block;margin:2px;padding:4px 10px;border-radius:5px;
  background:#333;color:#777;font-size:13px}
  .lamp.on{color:#fff}
  #l_green.on{background:#2a2}#l_blink.on{background:#a80}#l_orange.on{background:#a63}
  #l_limit.on{background:#b33}#l_brake.on{background:#d00}
  #l_wait{background:#773;display:none}
  #l_react{background:#dd0;color:#000;display:none;font-weight:bold}
  #livebox{background:#1c1c24;border:1px solid #345;border-radius:8px;
  padding:8px;margin:6px 0}
  .lval{font-weight:bold;color:#ff0}
  .mono{font-family:monospace}
  #lv_banner{margin:6px 0;padding:6px;border-radius:6px;display:none;
  font-weight:bold;font-size:14px}
  #lv_banner.react{background:#0a4;color:#fff;display:block}
  #lv_banner.wait{background:#763;color:#ffd;display:block}
  #lv_hist{font-size:12px;font-family:monospace;max-height:150px;
  overflow-y:auto;background:#111;border-radius:6px;padding:4px}
  #lv_hist div{padding:1px 4px;border-bottom:1px solid #222;color:#9cf}
  </style>
  </head>
  <body>
  <h2>Гранта CAN v29 - круиз</h2>


<div>
<span class='lamp' id='l_green'>ЗЕЛЁНАЯ 0x01</span>
<span class='lamp' id='l_blink'>МИГ 0x02</span>
<span class='lamp' id='l_orange'>ЖЁЛТАЯ 0x40</span>
<span class='lamp' id='l_limit'>SL 0x80</span>
<span class='lamp' id='l_brake'>ТОРМОЗ 0x10</span>
<span class='lamp' id='l_wait'>жду реакцию...</span>
<span class='lamp' id='l_react'>ЭБУ РЕАГИРУЕТ</span>
</div>

<h3>ЖИВОЙ МОНИТОР ЭБУ (v29)</h3>
<div id='livebox'>
<div><span class='lval' id='lv_rpm'>--</span> об/мин &nbsp;
<span class='lval' id='lv_spd'>--</span> км/ч &nbsp;
зажигание: <span class='lval' id='lv_eng'>--</span> &nbsp;
тормоз: <span class='lval' id='lv_brk'>--</span></div>
<div style='margin-top:4px'>35D байт4: <span class='mono lval' id='lv_b4'>--</span>
&nbsp; CAN: <span class='lval' id='lv_tx'>rx</span>
&nbsp; последняя кнопка: <span class='mono' id='lv_last'>--</span>
&nbsp; задержка реакции: <span class='lval' id='lv_lat'>--</span></div>
<div id='lv_banner'></div>
<div id='lv_hist'></div>
</div>

<h3>Панель круиза</h3>

<div>
<button onclick="cc(this,'01')">CC ON</button>
<button onclick="cc(this,'02')">SL ON</button>
<button onclick="cc(this,'04')">04 СБРОС</button>
<button class='b2' onclick="cc(this,'08')">08 СЕТ?</button>
<button class='b2' onclick="cc(this,'10')">10 СЕТ?</button>
<button class='b2' onclick="cc(this,'20')">20 СЕТ?</button>
<button class='b2' onclick="cc(this,'40')">40 гас</button>
<button class='b2' onclick="cc(this,'80')">80 гас</button>
</div>

<h3>Запись</h3>
<div>
<a class='btn' href='/start'>Старт</a>
<a class='btn b2' href='/stop'>Стоп</a>
<a class='btn b2' href='/fullstack'>Полный стек</a>
<a class='btn b2' href='/trig'>Триггер</a>
<a class='btn b3' href='/clear'>Очистить</a>
<a class='btn b2' href='/raw'>Скачать (кадры + лента)</a>
</div>
<div id='ev'></div>
<a class='btn b3' href='/evclear'>Очистить ленту</a>

<h3>Тестовый прогон 4A2</h3>
<form action='/test' method='get'>
Байт: <select name='byte'>
<option value='0'>d0</option><option value='1'>d1</option>
<option value='2' selected>d2</option><option value='3'>d3</option>
<option value='4'>d4</option><option value='5'>d5</option>
<option value='6'>d6</option><option value='7'>d7</option>
</select>
значение (hex): <input name='val' value='01' size='3' maxlength='2'>
<br>
<label><input type='checkbox' name='on' checked>сначала 00 01</label>
<br>
<label><input type='checkbox' name='rst' checked>в конце 00 04</label>
<br>
<button name='action' value='single'>ПОСЫЛКА</button>
<button name='action' value='ladder' class='b2'>ЛЕСТНИЦА 8 битов</button>
<button name='action' value='stop' class='b3'>СТОП</button>
</form>
<div class='note'>ОДНА посылка: 00 01 -> посылка -> 00 04 (паузы 5 с).
ЛЕСТНИЦА: перебирает 01 02 04 08 10 20 40 80 в выбранном байте.
Реакцию смотреть по байту 4 кадра 35D (лампы в статусе) и в ленте.</div>

<h3>Кадр 4A2 по CRC-контракту (DLC 4)</h3>
<form action='/test' method='get'>
d0 (режим): <select name='val'>
<option value='00'>00 - круиз выкл</option>
<option value='10'>10 - режим 1</option>
<option value='20' selected>20 - режим 2</option>
</select>
<button name='action' value='crc'>ПОСЫЛКА CRC-КАДРА</button>
</form>
<div class='note'>Формат: {d0=режим&lt;&lt;4, d1=счётчик&lt;&lt;4,
d2=0xFF^CRC8(poly 0x1D), d3=0}. Каждая посылка инкрементирует счётчик
0..15 - ЭБУ проверяет его на смену. Реакция - в живом мониторе и в ленте.</div>







<h3>Ручная посылка</h3>
<div>ID <input id='mi' value='4A2'> dlc <input id='md' value='8' size='2'>
байты <input id='mb' value='00 01 00 00 00 00 00 00' style='width:230px'>
<button onclick='sm()'>Послать</button>
<span class='note'> пример: 4A2 8 00 08 00 00 00 00 00 00</span></div>


<h3>Режим CAN</h3>
<div><a class='btn' href='/canmode?mode=tx'>txmode</a>
<a class='btn' href='/canmode?mode=rx'>rxmode</a></div>


<h3>Прошивка</h3>
<div><a class='btn' href='/ota'>Обновление прошивки</a>
<span class='note'> заливка .bin прямо с телефона/ноутбука по Wi-Fi</span></div>


<div id='st'></div>





















<script>
function cc(el,b){
 el.classList.add('sent');
 setTimeout(function(){el.classList.remove('sent')},5000);
 fetch('/cc?b='+b);
}
function sm(){var u='/sendm?id='+document.getElementById('mi').value+
'&dlc='+document.getElementById('md').value+'&d='+
encodeURIComponent(document.getElementById('mb').value);
fetch(u);}
function ccupd(){
fetch('/ccstate').then(r=>r.json()).then(j=>{
 document.getElementById('l_green').className='lamp'+(j.green?' on':'');
 document.getElementById('l_blink').className='lamp'+(j.blink?' on':'');
 document.getElementById('l_orange').className='lamp'+(j.orange?' on':'');
 document.getElementById('l_limit').className='lamp'+(j.limit?' on':'');
 document.getElementById('l_brake').className='lamp'+(j.brake?' on':'');
 document.getElementById('l_wait').style.display=j.wait?'inline-block':'none';
 var re=document.getElementById('l_react');
 re.style.display=j.react?'inline-block':'none';
 if(j.react)re.textContent='ЭБУ РЕАГИРУЕТ: маска '+j.mask;
});
}
function upd(){
fetch('/st').then(r=>r.text()).then(t=>{document.getElementById('st').textContent=t});
fetch('/evdata').then(r=>r.text()).then(t=>{document.getElementById('ev').textContent=t});
}
function bitnames(m){
 var r=[];var map={0:'ЗЕЛ',1:'МИГ',6:'ЖЁЛТ',7:'SL'};
 for(var k=7;k>=0;k--){if(m&(1<<k))r.push('b'+k+((k in map)?'('+map[k]+')':''));}
 return r.join(',')||'-';}
function liveupd(){
fetch('/live').then(r=>r.json()).then(j=>{
 document.getElementById('lv_rpm').textContent=j.rpm;
 document.getElementById('lv_spd').textContent=j.spd;
 document.getElementById('lv_eng').textContent=j.eng?'вкл':'выкл';
 document.getElementById('lv_brk').textContent=j.brake?'НАЖАТ':'нет';
 document.getElementById('lv_b4').textContent=j.seen?('0x'+j.b4):'--';
 document.getElementById('lv_tx').textContent=j.tx?'TX':'rx';
 document.getElementById('lv_last').textContent='00 '+j.last;
 document.getElementById('lv_lat').textContent=j.react?(j.lat+' мс'):'--';
 var bn=document.getElementById('lv_banner');
 if(j.react){bn.className='react';
  bn.textContent='ЭБУ ОТРЕАГИРОВАЛ на 4A2 00 '+j.last+': маска 0x'+j.mask+
  ' ['+bitnames(parseInt(j.mask,16))+'] задержка '+j.lat+' мс';}
 else if(j.wait){bn.className='wait';
  bn.textContent='ЖДУ РЕАКЦИЮ на 4A2 00 '+j.last+' ...';}
 else {bn.className='';}
 var h=document.getElementById('lv_hist');
 if(!j.hist.length){h.innerHTML='<div>изменений байта4 35D пока нет</div>';}
 else{var s='';
  for(var i=j.hist.length-1;i>=0;i--){var e=j.hist[i];
   s+='<div>'+e.ms+' мс: 0x'+e.p+' -> 0x'+e.n+
   ' ['+bitnames(parseInt(e.n,16)^parseInt(e.p,16))+']</div>';}
  h.innerHTML=s;}
});}
setInterval(upd,2000);setInterval(ccupd,700);setInterval(liveupd,500);
upd();ccupd();liveupd();
</script></body></html>)rawliteral";
  server.send(200, "text/html", p);
  }


// ============================================================
// v27: ОБНОВЛЕНИЕ ПРОШИВКИ (страница /ota)
// Заливается .bin, собранный в Arduino IDE или в GitHub Actions.
// Точка доступа CANGR закрыта паролем - посторонние сюда не попадут.
// ============================================================
bool otaRunning = false;

void otaUploadHandler() {
  HTTPUpload &up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    otaRunning = true;
    pushEvent("OTA: начало загрузки " + String(up.filename.c_str()));
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      pushEvent("!!! OTA: не удалось начать (мало места в разделе?)");
    }
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (Update.write(up.buf, up.currentSize) != up.currentSize)
      pushEvent("!!! OTA: ошибка записи прошивки");
  } else if (up.status == UPLOAD_FILE_END) {
    otaRunning = false;
    if (Update.end(true))
      pushEvent("OTA: прошивка принята, перезагружаюсь");
    else
      pushEvent("!!! OTA: ошибка завершения, код " + String(Update.getError()));
  }
}

void handleOtaUpload() {
  server.sendHeader("Connection", "close");
  bool ok = !Update.hasError();
  server.send(200, "text/plain; charset=utf-8",
              ok ? "OK - прошивка принята, плата перезагружается" : "ОШИБКА ЗАЛИВКИ");
  if (ok) { delay(800); ESP.restart(); }
}

void handleOtaPage() {
  String p = R"rawliteral(<!DOCTYPE html>
  <html>
  <head>
  <meta charset='utf-8'>
  <meta name='viewport' content='width=device-width,initial-scale=1'>
  <title>Обновление прошивки</title>
  <style>
  body{font-family:sans-serif;margin:10px;background:#14141a;color:#ddd}
  h2{color:#8cf;margin:6px 0}
  button{display:inline-block;margin:8px 0;padding:10px 18px;font-size:16px;
  border:0;border-radius:6px;background:#2a6;color:#fff}
  input{color:#eee}
  .note{font-size:13px;color:#999;margin-top:10px}
  </style>
  </head>
  <body>
  <h2>Обновление прошивки (OTA)</h2>
  <form action='/ota' method='post' enctype='multipart/form-data'
        onsubmit="document.getElementById('msg').style.display='block';
        this.querySelector('button').disabled=true">
  <input type='file' name='bin' accept='.bin'><br>
  <button>Загрузить прошивку</button>
  </form>
  <div id='msg' class='note' style='display:none'>
  Идёт заливка - не выключайте питание и не уходите со страницы.
  После завершения плата перезагрузится сама (10-20 секунд).</div>
  <div class='note'>Файл .bin берётся из сборки Arduino IDE или
  из Artifacts на GitHub. Перезагрузка в конце - нормальное поведение.</div>
  <p><a href='/' style='color:#8cf'>&lt;- на главную</a></p>
  </body></html>)rawliteral";
  server.send(200, "text/html", p);
}

// ============================================================
// v25.2: ТЕСТОВЫЙ ПРОГОН 4A2
// Панель на странице: выбираете байт d0..d7 и значение (hex) -
// скетч сам прогоняет цепочку [00 01] -> посылка -> [00 04].
// ЛЕСТНИЦА перебирает все 8 битов выбранного байта с паузой 5 с
// (протокол заезда). Всё неблокирующее, приём 35D не прерывается.
// ============================================================
struct TestCfg {
  uint8_t  byteIdx   = 2;    // d0..d7 (по умолчанию d2 - главный кандидат)
  uint8_t  value     = 0x01; // hex-значение байта
  bool     withOn    = true; // контрольная 00 01 перед посылкой
  bool     withReset = true; // 00 04 после посылки
};
TestCfg tcfg;

const uint32_t PAUSE_ON_MS     = 8000; // пауза после контрольной 00 01
const uint32_t PAUSE_TEST_MS   = 8000; // после одиночной посылки
const uint32_t PAUSE_LADDER_MS = 5000; // между битами лестницы
const uint32_t PAUSE_RESET_MS  = 3000; // после 00 04

const uint8_t BITS8[8] = {0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80};
enum { T_IDLE = 0, T_WAIT_ON, T_WAIT_TEST, T_WAIT_RESET };
uint8_t  tPhase  = T_IDLE;
uint32_t tMark   = 0;
bool     tLadder = false;
uint8_t  tBitIdx = 0;

void testSendFrame(uint8_t idx, uint8_t val) {
  if (idx == 1) {
    val &= 0x07;
    if (val == 3 || val == 7) {
      pushEvent("ТЕСТ: d1=0x" + hex8(val) + " - ЭБУ игнорирует (маска 07), не шлю");
      return;
    }
  }
  if (idBusyOnBus(0x4A2)) {
    pushEvent("ТЕСТ: 4A2 занят на шине - посылка пропущена");
    return;
  }
  if (!txMode) {
    setCanMode(false);
    manualAuto = true;
    pushEvent("Автопереход в tx (тест)");
  }
  lastManualSend = millis();
  uint8_t f[8] = {0};
  f[idx] = val;
  bool ok = doSendFrame(0x4A2, 8, f);
  pushEvent(String("ТЕСТ: 4A2 d") + String(idx) + "=0x" + hex8(val) +
            (ok ? " - послано, жду реакцию (байт4 35D)" : " - !!! кадр не ушёл"));
}

void testStart(bool ladder) {
  if (tPhase != T_IDLE) { pushEvent("ТЕСТ: прогон уже идёт"); return; }
  tLadder = ladder;
  tBitIdx = 0;
  if (tcfg.withOn) {
    if (!txMode) { setCanMode(false); manualAuto = true; }
    lastManualSend = millis();
    uint8_t f[8] = {0};
    f[1] = 0x01;
    doSendFrame(0x4A2, 8, f);
    pushEvent("ТЕСТ: контрольная 00 01 (круиз ON)");
    tPhase = T_WAIT_ON;
    tMark = millis();
  } else {
    testSendFrame(tcfg.byteIdx, tLadder ? BITS8[0] : tcfg.value);
    tPhase = T_WAIT_TEST;
    tMark = millis();
  }
}

void testStop() {
  tPhase = T_IDLE;
  pushEvent("ТЕСТ: прогон остановлен");
}

void testTick() {
  if (tPhase == T_IDLE) return;
  uint32_t pause = (tPhase == T_WAIT_ON)   ? PAUSE_ON_MS
                 : (tPhase == T_WAIT_TEST) ? (tLadder ? PAUSE_LADDER_MS : PAUSE_TEST_MS)
                                           : PAUSE_RESET_MS;
  if (millis() - tMark < pause) return;
  switch (tPhase) {
    case T_WAIT_ON:
      testSendFrame(tcfg.byteIdx, tLadder ? BITS8[0] : tcfg.value);
      tPhase = T_WAIT_TEST;
      tMark = millis();
      break;
    case T_WAIT_TEST:
      if (tLadder && tBitIdx < 7) {
        tBitIdx++;
        testSendFrame(tcfg.byteIdx, BITS8[tBitIdx]);
        tMark = millis();
      } else if (tcfg.withReset) {
        if (!txMode) { setCanMode(false); manualAuto = true; }
        lastManualSend = millis();
        uint8_t f[8] = {0};
        f[1] = 0x04;
        doSendFrame(0x4A2, 8, f);
        pushEvent("ТЕСТ: сброс 00 04");
        tPhase = T_WAIT_RESET;
        tMark = millis();
      } else {
        tPhase = T_IDLE;
      }
      break;
    case T_WAIT_RESET:
      tPhase = T_IDLE;
      pushEvent("ТЕСТ: прогон завершён");
      break;
  }
}

// --- v29: CRC8 poly 0x1D, init 0xFF (контракт кадра 4A2 из pflash_034) ---
uint8_t crc8_1d(const uint8_t *d, int n) {
  uint8_t crc = 0xFF;
  for (int i = 0; i < n; i++) {
    crc ^= d[i];
    for (int b = 0; b < 8; b++)
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x1D) : (uint8_t)(crc << 1);
  }
  return crc;
}

// v29: одиночный кадр 4A2 DLC 4: {d0=режим<<4, d1=счётчик<<4, d2=CRC, d3=0}
void crcSendFrame(uint8_t d0mode) {
  if (idBusyOnBus(0x4A2)) {
    pushEvent("CRC-кадр: 4A2 занят на шине - пропущено");
    return;
  }
  if (!txMode) {
    setCanMode(false);
    manualAuto = true;
    pushEvent("Автопереход в tx (CRC-кадр)");
  }
  lastManualSend = millis();
  uint8_t d1 = (uint8_t)((crcCnt << 4) & 0xF0);
  uint8_t src[2] = { d0mode, d1 };
  uint8_t d2 = (uint8_t)(0xFF ^ crc8_1d(src, 2));
  uint8_t f[4] = { d0mode, d1, d2, 0x00 };
  bool ok = doSendFrame(0x4A2, 4, f);
  pushEvent(String("CRC-кадр: 4A2 DLC4 ") + hex8(d0mode) + " " + hex8(d1) +
            " " + hex8(d2) + " 00, счётчик " + String(crcCnt) +
            (ok ? " - послано" : " - !!! кадр не ушёл"));
  crcCnt = (crcCnt + 1) & 0x0F;
}

// веб-обработчик: /test?byte=2&val=01&action=single|ladder|stop|crc&on&rst
void handleTest() {
  if (server.hasArg("byte"))
    tcfg.byteIdx = (uint8_t)constrain(server.arg("byte").toInt(), 0, 7);
  if (server.hasArg("val"))
    tcfg.value = (uint8_t)strtol(server.arg("val").c_str(), nullptr, 16);
  tcfg.withOn    = server.hasArg("on");
  tcfg.withReset = server.hasArg("rst");
  String act = server.arg("action");
  if      (act == "single") testStart(false);
  else if (act == "ladder") testStart(true);
  else if (act == "crc")    crcSendFrame(tcfg.value);
  else if (act == "stop")   testStop();
  server.sendHeader("Location", "/");
  server.send(303);
}

// ============================================================
// Веб-обработчики
// ============================================================
void handleStatus() { server.send(200, "text/plain; charset=utf-8", getStatusText()); }

void handleEventsData() { server.send(200, "text/plain; charset=utf-8", getEventsText()); }

// состояние ламп и реакции ЭБУ для страницы (JSON)
void handleCcState() {
  if (ccReaction && millis() - ccReactTime > 10000) ccReaction = false;
  String j = "{\"green\":";
  j += cruiseGreen ? "1" : "0";
  j += ",\"blink\":";
  j += cruiseBlink ? "1" : "0";
  j += ",\"orange\":";
  j += cruiseLamp ? "1" : "0";
  j += ",\"limit\":";
  j += limiterLamp ? "1" : "0";
  j += ",\"brake\":";
  j += brakeOn ? "1" : "0";
  j += ",\"wait\":";
  j += ccWaiting ? "1" : "0";
  j += ",\"react\":";
  j += ccReaction ? "1" : "0";
  j += ",\"mask\":\"" + hex8(ccMask) + "\"}";
  server.send(200, "application/json", j);
}

// v29: живой монитор - всё состояние шины и реакции ЭБУ одним JSON
void handleLive() {
  if (ccReaction && millis() - ccReactTime > 10000) ccReaction = false;
  String j = "{\"rpm\":" + String(rpm, 0);
  j += ",\"spd\":" + String(speedKmh, 1);
  j += ",\"eng\":" + String(engineOn ? 1 : 0);
  j += ",\"brake\":" + String(brakeOn ? 1 : 0);
  j += ",\"green\":" + String(cruiseGreen ? 1 : 0);
  j += ",\"blink\":" + String(cruiseBlink ? 1 : 0);
  j += ",\"lamp\":" + String(cruiseLamp ? 1 : 0);
  j += ",\"lim\":" + String(limiterLamp ? 1 : 0);
  j += ",\"seen\":" + String(seen35Db4 ? 1 : 0);
  j += ",\"b4\":\"" + hex8(last35Db4) + "\"";
  j += ",\"wait\":" + String(ccWaiting ? 1 : 0);
  j += ",\"react\":" + String(ccReaction ? 1 : 0);
  j += ",\"mask\":\"" + hex8(ccMask) + "\"";
  j += ",\"last\":\"" + hex8(ccLastByte) + "\"";
  j += ",\"lat\":" + String(ccReactMs);
  j += ",\"tx\":" + String(txMode ? 1 : 0);
  j += ",\"hist\":[";
  int start = (histPos - histCount + HIST_MAX) % HIST_MAX;
  for (int i = 0; i < histCount; i++) {
    HistEntry *e = &hist35D[(start + i) % HIST_MAX];
    if (i) j += ",";
    j += "{\"ms\":" + String((unsigned long)e->ms) +
         ",\"p\":\"" + hex8(e->prev) +
         "",\"n\":\"" + 
      hex8(e->now) + 
      "\"
      }";
  }
  j += "]}";
  server.send(200, "application/json", j);
}

// v24: переключатель триггерной записи
void handleTrigMode() {
  trigMode = !trigMode;
  pushEvent(String("Триггерная запись: ") +
            (trigMode ? "ВКЛ (в файл - только окна вокруг событий)" : "ВЫКЛ"));
  server.sendHeader("Location", "/");
  server.send(303);
}

// v26: "Старт" только включает запись и передачу (сканер удалён)
void handleStart() {
  startLogging();
  if (!txMode) {
    setCanMode(false);
    manualAuto = true;
    pushEvent("Автопереход в режим передачи (Старт)");
  }
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleStop() { stopLogging(); server.sendHeader("Location", "/"); server.send(303); }

void handleClearLog() { clearLog(); server.sendHeader("Location", "/"); server.send(303); }

void handleFullStack() {
  cycleStackMode();   // v24.2: цикл белый/полный/минимальный
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleEvClear() {
  evCount = 0;
  evPos = 0;
  evQHead = 0; evQTail = 0; evQDropped = 0;   // v26: чистим ленту в памяти и очередь
  pushEvent("Лента очищена");
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleCanMode() {
  String mode = server.arg("mode");
  if (mode == "tx") {
    setCanMode(false);
    manualAuto = true;
    lastManualSend = millis();
    pushEvent("Режим CAN: передача (со страницы)");
  } else {
    manualAuto = false;
    setCanMode(true);
    pushEvent("Режим CAN: приём (со страницы)");
  }
  server.sendHeader("Location", "/");
  server.send(303);
}

// быстрые кнопки круиза: /cc?b=01
void handleCc() {
  String b = server.arg("b");
  String force = server.arg("force");
  server.send(200, "text/plain; charset=utf-8", "принято, смотрите ленту");
  if (b.length() != 2) { pushEvent("Кнопка: нужен параметр b (2 hex-символа)"); return; }
  for (int i = 0; i < 2; i++) {
    char c = b[i];
    if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f'))) {
      pushEvent("Кнопка: параметр b не hex");
      return;
    }
  }
  uint8_t byteVal = (uint8_t)strtoul(b.c_str(), 0, 16);
  if (idBusyOnBus(0x4A2) && force != "1") {
    pushEvent("4A2 занят на шине - добавьте force или подождите 3 с");
    return;
  }
  if (!txMode) {
    setCanMode(false);
    manualAuto = true;
    pushEvent("Автопереход в режим передачи (для кнопок круиза)");
  }
  lastManualSend = millis();
  uint8_t data[8] = {0x00, byteVal, 0, 0, 0, 0, 0, 0};
  pushEvent("Состояние перед посылкой: " + ccStateNow());
  bool ok = doSendFrame(0x4A2, 8, data);
  ccLastByte = byteVal;
  ccWaiting = true;
  ccWaitUntil = millis() + 5000;
  ccReaction = false;
  pushEvent(ok ? "Кнопка круиза: послан кадр 4A2 00 " + hex8(byteVal)
               : "!!! Кнопка: кадр не ушёл (шина занята?)");
}

// ручная посылка со страницы: /sendm?id=4A2&dlc=2&d=00 08&force=1
void handleSendManual() {
  server.send(200, "text/plain; charset=utf-8", "принято, смотрите ленту");
  uint32_t id = parseHexId(server.arg("id"));
  if (id == 0) { pushEvent("Посылка: неверный ID"); return; }
  if (isDiagnosticId(id)) {
    pushEvent("Диагностические ID 7E0-7E7 не трогаем никогда");
    return;
  }
  uint8_t dlc = (uint8_t)strtoul(server.arg("dlc").c_str(), 0, 10);
  if (dlc == 0 || dlc > 8) { pushEvent("Посылка: dlc должен быть 1..8"); return; }
  uint8_t data[8];
  int n = parseHexBytes(server.arg("d"), data, 8);
  if (n != (int)dlc) {
    pushEvent("Посылка: байтов " + String(n) + ", а dlc=" + String(dlc));
    return;
  }
  if (idBusyOnBus(id) && server.arg("force") != "1") {
    pushEvent(hexId(id) + " занят на шине - повторите с force");
    return;
  }
  if (!txMode) {
    setCanMode(false);
    manualAuto = true;
    pushEvent("Автопереход в режим передачи (ручная посылка)");
  }
  lastManualSend = millis();
  String bstr = "";
  for (uint8_t i = 0; i < dlc; i++) bstr += hex8(data[i]) + " ";
  bool ok = doSendFrame(id, dlc, data);
  pushEvent(ok ? "Послано: " + hexId(id) + " dlc=" + String(dlc) + " " + bstr
               : "!!! Кадр не ушёл (шина занята?)");
}


void handleRaw() {
  if (!spiffsOk || !SPIFFS.exists("/log.txt")) {
    server.send(404, "text/plain; charset=utf-8", "Лог пуст: записи ещё не было");
    return;
  }
  File f = SPIFFS.open("/log.txt", "r");
  server.sendHeader("Content-Disposition", "attachment; filename=log.csv");
  server.streamFile(f, "text/csv");
  f.close();
}




// ============================================================
// Терминал
// ============================================================
void cmdSend(String args[12], int argc) {
  if (argc < 3) { telnetSay("формат: send <ID> <dlc> [байты] [force]"); return; }
  if (isDiagnosticId(parseHexId(args[1]))) {
    telnetSay("Диагностические ID 7E0-7E7 не трогаем никогда");
    return;
  }
  uint32_t id = parseHexId(args[1]);
  uint8_t dlc = (uint8_t)strtoul(args[2].c_str(), 0, 10);
  if (dlc == 0 || dlc > 8) { telnetSay("dlc должен быть 1..8"); return; }
  uint8_t data[8] = {0};
  int n = 0;
  bool force = false;
  for (int i = 3; i < argc; i++) {
    if (args[i] == "force") { force = true; continue; }
    if (n < 8) data[n++] = (uint8_t)strtoul(args[i].c_str(), 0, 16);
  }
  if (n != (int)dlc) { telnetSay("байтов " + String(n) + ", а dlc=" + String(dlc)); return; }
  if (idBusyOnBus(id) && !force) {
    telnetSay("ID занят на шине - повторите со словом force");
    return;
  }
  String bstr = "";
  for (uint8_t i = 0; i < dlc; i++) bstr += hex8(data[i]) + " ";
  bool ok = doSendFrame(id, dlc, data);
  telnetSay(ok ? "Послано: " + hexId(id) + " dlc=" + String(dlc) + " " + bstr
               : "!!! Кадр не ушёл (шина занята?)");
}

void processCommand(String cmd) {
  cmd.trim();
  if (!cmd.length()) return;
  String args[12];
  int argc = 0;
  int start = 0;
  while (argc < 12) {
    int sp = cmd.indexOf(' ', start);
    String tok = (sp < 0) ? cmd.substring(start) : cmd.substring(start, sp);
    tok.trim();
    if (tok.length()) args[argc++] = tok;
    if (sp < 0) break;
    start = sp + 1;
  }
  if (!argc) return;
  String c = args[0];
  c.toLowerCase();

  if (c == "help") {
    telnetSay("Команды v29:");
    telnetSay(" quiet | verbose | status | clear");
    telnetSay(" start | stop | pause | resume   - запись лога");
    telnetSay(" txmode | rxmode                 - режим CAN");
    telnetSay(" send <ID> <dlc> [байты] [force]");
    telnetSay(" hold <ID> <dlc> [байты] [мс] | sendstop");
    telnetSay(" cc <XX> - один кадр 4A2 00 XX (как кнопки на странице)");
    telnetSay(" fullstack - цикл: белый список / полный стек / минимальный стек (35D/4A2/C80)");
    telnetSay(" trigger - триггерная запись: в файл только окна -1,5/+3 с вокруг событий");
  } else if (c == "quiet") {
    quietMode = true; telnetSay("Тихий режим: сводка раз в 2 с");
  } else if (c == "verbose") {
    quietMode = false; telnetSay("Подробный режим: все кадры в терминал");
  } else if (c == "start") {
    startLogging();
  } else if (c == "stop") {
    stopLogging();
  } else if (c == "pause") {
    streamPaused = true; telnetSay("Пауза вывода");
  } else if (c == "resume") {
    streamPaused = false; telnetSay("Вывод продолжен");
  } else if (c == "status") {
    telnetSay(getStatusText());
  } else if (c == "clear") {
    clearLog();
  } else if (c == "fullstack") {
    cycleStackMode();   // v24.2: цикл белый/полный/минимальный
  } else if (c == "trigger") {
    trigMode = !trigMode;
    pushEvent(String("Триггерная запись: ") +
              (trigMode ? "ВКЛ (в файл - только окна вокруг событий)" : "ВЫКЛ"));
  } else if (c == "txmode") {
    setCanMode(false); manualAuto = false; lastManualSend = millis();
    telnetSay("Режим CAN: передача");
  } else if (c == "rxmode") {
    manualAuto = false; setCanMode(true);
    telnetSay("Режим CAN: приём");
  } else if (c == "send") {
    cmdSend(args, argc);
  } else if (c == "hold") {
    if (argc < 3) { telnetSay("формат: hold <ID> <dlc> [байты] [мс]"); return; }
    if (isDiagnosticId(parseHexId(args[1]))) {
      telnetSay("Диагностические ID 7E0-7E7 не трогаем никогда");
      return;
    }
    holdId = parseHexId(args[1]);
    holdDlc = (uint8_t)strtoul(args[2].c_str(), 0, 10);
    if (holdDlc == 0 || holdDlc > 8) { telnetSay("dlc должен быть 1..8"); return; }
    holdInterval = 100;
    if (argc > 3) {
      if (argc > 4) {
        unsigned long iv = strtoul(args[argc - 1].c_str(), 0, 10);
        if (iv >= 20) holdInterval = iv;
      }
      uint8_t data[8];
      int n = 0;
      int last = argc;
      unsigned long iv = strtoul(args[argc - 1].c_str(), 0, 10);
      if (argc > 4 && iv >= 20) { holdInterval = iv; last = argc - 1; }
      for (int i = 3; i < last && n < 8; i++)
        data[n++] = (uint8_t)strtoul(args[i].c_str(), 0, 16);
      if (n != (int)holdDlc) { telnetSay("байтов не хватает для dlc"); return; }
      for (uint8_t i = 0; i < holdDlc; i++) holdData[i] = data[i];
    }
    if (idBusyOnBus(holdId)) { telnetSay("ID занят на шине - hold отменён"); return; }
    if (!txMode) { telnetSay("сначала txmode"); return; }
    holdActive = true;
    lastHoldSend = 0;
    String bstr = "";
    for (uint8_t i = 0; i < holdDlc; i++) bstr += hex8(holdData[i]) + " ";
    telnetSay("hold включён: " + hexId(holdId) + " dlc=" + String(holdDlc) +
              " " + bstr + " каждые " + String(holdInterval) + " мс");
  } else if (c == "sendstop") {
    holdActive = false;
    telnetSay("hold остановлен");
  } else if (c == "cc") {
    if (argc < 2) { telnetSay("формат: cc <XX>"); return; }
    if (!txMode) { setCanMode(false); manualAuto = true; pushEvent("Автопереход в tx (cc)"); }
    lastManualSend = millis();
    uint8_t data[8] = {0x00, (uint8_t)strtoul(args[1].c_str(), 0, 16), 0, 0, 0, 0, 0, 0};
    telnetSay("Состояние: " + ccStateNow());
    bool ok = doSendFrame(0x4A2, 8, data);
    ccLastByte = data[1];
    ccWaiting = true;
    ccWaitUntil = millis() + 5000;
    ccReaction = false;
    telnetSay(ok ? "Послано: 4A2 00 " + hex8(data[1])
                 : "!!! Кадр не ушёл");
  } else {
    telnetSay("Не знаю команду: " + cmd + " (help - список)");
  }
}

void telnetPoll() {
  if (telnet.hasClient()) {
    if (telnetClient) telnetClient.stop();
    telnetClient = telnet.available();
    telnetSay("Подключено. help - список команд. По умолчанию тихий режим.");
  }
  while (telnetClient && telnetClient.available()) {
    char ch = telnetClient.read();
    if (ch == '\n' || ch == '\r') {
      if (cmdBuf.length()) { processCommand(cmdBuf); cmdBuf = ""; }
    } else {
      cmdBuf += ch;
      if (cmdBuf.length() > 120) cmdBuf = "";
    }
  }
}

// ============================================================
// Setup / Loop
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("=== CAN-логгер Гранта v29 (OTA + веб-аплоад) ===");

  spiffsOk = SPIFFS.begin(true);
  if (spiffsOk) {
    long tot = (long)(SPIFFS.totalBytes() / 1024);
    long used = (long)(SPIFFS.usedBytes() / 1024);
    Serial.printf("SPIFFS: OK, всего %ld кБ, занято %ld кБ\n", tot, used);
    long freeB = (long)(SPIFFS.totalBytes() - SPIFFS.usedBytes());
    if (freeB < 100L * 1024) {
      // фрагментация/переполнение прошлых версий - лечится только форматом
      Serial.println("SPIFFS почти полон - форматирую начисто");
      SPIFFS.format();
      used = (long)(SPIFFS.usedBytes() / 1024);
      Serial.printf("SPIFFS: после формата занято %ld кБ\n", used);
    }
    SPIFFS.remove("/scan.cfg");   // v26: конфиг сканера больше не нужен
    SPIFFS.remove("/events.txt"); // v26: старый файл ленты больше не нужен
    if (SPIFFS.exists("/log.txt")) {
      File f = SPIFFS.open("/log.txt", "r");
      unsigned long sz = f.size();
      f.close();
      if (sz > LOG_FILE_MAX) {  // разросся - удалить
        SPIFFS.remove("/log.txt");
        Serial.println("log.txt разросся - удалён");
      }
    }
  } else {
    Serial.println("!!! SPIFFS НЕ СМОНТИРОВАН - проверьте Partition Scheme в Arduino IDE");
  }
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP: ");
  Serial.print(AP_SSID);
  Serial.print("  IP: ");
  Serial.println(WiFi.softAPIP());

  // --- v25.2: OTA - прошивка по воздуху (Arduino IDE, порт 3232) ---
  ArduinoOTA.setHostname("granta-can");
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([]() { Serial.println("[OTA] Начало обновления прошивки"); });
  ArduinoOTA.onEnd([]()   { Serial.println("\n[OTA] Обновление завершено, перезагрузка"); });
  ArduinoOTA.onProgress([](unsigned int p, unsigned int t) {
    Serial.printf("[OTA] Прогресс: %u%%\r", (t ? p * 100 / t : 0));
  });
  ArduinoOTA.onError([](ota_error_t e) {
    Serial.printf("\n[OTA] Ошибка [%u]: %s\n", e,
      e == OTA_AUTH_ERROR ? "не тот пароль" :
      e == OTA_BEGIN_ERROR ? "старт не удался (нет раздела OTA?)" :
      e == OTA_CONNECT_ERROR ? "соединение потеряно" :
      e == OTA_RECEIVE_ERROR ? "сбой приёма" : "сбой завершения");
  });
  ArduinoOTA.begin();
  Serial.println("[OTA] Служба запущена: подключитесь к CANGR, IP 192.168.4.1");

  twaiInit(true);   // стартуем только в приёме

  telnet.begin();
  realdashSrv.begin();

  server.on("/", handleRoot);
  server.on("/st", handleStatus);
  server.on("/evdata", handleEventsData);
  server.on("/ccstate", handleCcState);
  server.on("/live", handleLive);
  server.on("/start", handleStart);
  server.on("/stop", handleStop);
  server.on("/clear", handleClearLog);
  server.on("/raw", handleRaw);
  server.on("/evclear", handleEvClear);
  server.on("/fullstack", handleFullStack);
  server.on("/trig", handleTrigMode);
  server.on("/canmode", handleCanMode);
  server.on("/cc", handleCc);
  server.on("/sendm", handleSendManual);
  server.on("/test", handleTest);
  // v27: веб-обновление прошивки
  server.on("/ota", HTTP_GET, handleOtaPage);
  server.on("/ota", HTTP_POST, handleOtaUpload, otaUploadHandler);
  server.onNotFound([]() { server.send(404, "text/plain; charset=utf-8", "нет такой страницы"); });
  server.begin();

  pushEvent(spiffsOk ? "Модуль загружен: v29 (OTA + веб-аплоад), SPIFFS: OK"
                     : "Модуль загружен: v29 (OTA + веб-аплоад), !!! SPIFFS НЕ СМОНТИРОВАН");
}

void loop() {
  ArduinoOTA.handle();   // v25.2: OTA-сервер
  server.handleClient();
  telnetPoll();

  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) processFrame(&m);
  drainLogBuffer();
  drainEventQueue();
  drainTrigBuffer(false);       // v24: слив триг-буфера (окна в файл)

  // hold
  if (holdActive && txMode && millis() - lastHoldSend >= holdInterval) {
    lastHoldSend = millis();
    doSendFrame(holdId, holdDlc, holdData);
  }

  if (ccWaiting && millis() > ccWaitUntil) ccWaiting = false;

  testTick();           // v25.2: конечный автомат тестового прогона

  // автовозврат в приём после 20 с тишины кнопок
  if (manualAuto && txMode && millis() - lastManualSend > 20000) {
    manualAuto = false;
    setCanMode(true);
    pushEvent("Автовозврат в режим приёма (rx)");
  }

  if (logging && logFile && millis() - lastFlush > 1000) {
    lastFlush = millis();
    drainLogBuffer();                 // сначала сливаем буфер
    if (logBufTail == logBufHead) {   // ротация ТОЛЬКО на пустом буфере
      logFile.flush();                // в ядре esp32 2.0.17 flush() возвращает void
      if (logFile.size() > LOG_FILE_MAX) {
        logFile.close();
        SPIFFS.remove("/log.txt");
        File h = SPIFFS.open("/log.txt", FILE_WRITE);
        if (h) {
          h.println("ms;id;dlc;d0;d1;d2;d3;d4;d5;d6;d7;src");
          h.close();
        }
        logFile = SPIFFS.open("/log.txt", FILE_APPEND);
        logBytes = 0;
        pushEvent("Лог разросся - файл начат заново (ротация)");
      }
    }
  }

  // RealDash
  if (realdashSrv.hasClient()) {
    if (rdClient) rdClient.stop();
    rdClient = realdashSrv.available();
    pushEvent("RealDash подключился");
  }
  if (rdClient && rdClient.connected() && millis() - lastRdSend >= 100) {
    lastRdSend = millis();
    sendRdSynth();
  }

  // тихая сводка в терминал
  if (quietMode && !streamPaused && telnetClient && telnetClient.connected() &&
      millis() - lastSummary > 2000) {
    lastSummary = millis();
    String s = "об " + String(rpm, 0) + " | ск " + String(speedKmh, 0) +
               " км/ч | тормоз " + (brakeOn ? "ДА" : "нет") +
               " | кадров " + String(framesTotal);
    telnetSay(s);
  }
}
