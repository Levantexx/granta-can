#include <WiFi.h>
#include <WebServer.h>
#include <LittleFS.h>
#include "driver/twai.h"
#include <Update.h>              // OTA один в один
#include "esp_partition.h"      // OTA один в один

// =====================================================================
// ========================== CAN v16 — на базе v15 =========================
// НОВОЕ v16 (нумерация сквозная):
//  П53. АВТОСТАРТ ЛОГА ПО ПИТАНИЮ: log.txt открывается в setup(), запись
//      идёт сразу после подачи питания. Кнопки «Старт лога»/«Стоп лога»
//      остались на странице как ручная пере-контроль (стоп — можно
//      поставить паузу, старт — продолжить).
//      ЖЕЛЕЗОБЕТОН п.5 («автозапусков нет») изменён по требованию
//      пользователя в v16.
//  П54. ОЧИСТИТЬ: чистит и веб-журнал (кольцевой буфер), и log.txt —
//      и СРАЗУ ПРОДОЛЖАЕТ запись (раньше очистка останавливала лог).
//  П55. СКАЧАТЬ НА ХОДУ: перед отдачей log.txt буфер файла сбрасывается
//      на диск (flush) — скачанный файл содержит всё до последней строки,
//      останавливать запись перед скачиванием не нужно.
//  П56. БЛОК-1: кнопки RES+/RES− С УДЕРЖАНИЕМ (по образцу Блока-3, П10):
//      пока кнопка держится на странице, код кнопки уходит КАЖДЫЙ кадр
//      маяка; отпустили — кадр возвращается к базовому б1 = 0x20.
//      СТАРЫЕ кнопки RES+/RES−/CANCEL/?1 не тронуты — одиночные импульсы.
// НОВОЕ v15 (нумерация сквозная):
//  П52. ВЕБ-СТРАНИЦА НЕ ЗАВИСАЕТ: кольцевой буфер экранного журнала
//      2000 -> 300 строк (полный журнал как писался в log.txt на LittleFS,
//      так и пишется — скачивается целиком). Ответ /logtail собирается
//      одной аллокацией (reserve) — без фрагментации кучи. Причина зависания:
//      2000 String в RAM + каждая секунда пересборка ответа из всех строк.
//  НОВОЕ v12 (нумерация сквозная):
//  П34. СКОРОСТЬ: раскладка 0x180 приведена к XML RealDash v4:
//      б0-б1 = обороты (BE, x0.125), б2-б3 = скорость (BE). Раньше
//      журнал читал б0-б1 как скорость — стоя на месте писал
//      «73 км/ч» = 912 об/мин холостого хода (лог 6).
//  П35. RX 551 УДАЛЁН из журнала: б2 — не путь, а бегущий счётчик
//      (растёт на стоящей машине; лог 6 и лог 8).
//  П36. ЖУРНАЛ: logWrite сбрасывает буфер файла на диск раз в 2 с —
//      защита от разрывов и склееных строк (лог 6: провал 37 с).
//  П37. 35D: биты 6-7 б4 — бегущий ответ приборки на активность
//      Блока-2 (лог 8: ходят 00-40-80 сами, кнопки не трогались).
//      Исключены из детектора изменений и сканера — больше не шум.
//      Бит 0x10 = тормоз (подтверждено логом 7).
//  П38. Блок-2: маяк (периодика d[0]=0) помечается в журнале раз
//      в 10 с — раньше TX Блока-2 были полностью невидимы (лог 7/8).
//  П39. Оставлен: просадка скорости при экстренном торможении —
//      смотреть после калибровки скорости (П40).
//  П40. Масштаб скорости живого кадра 0x180 не x0.01 км/ч (лог 7:
//      журнал дал «до 200» при реальных «до 40»). Формулу поставим
//      после выезда с «все кадры» — теперь там полный дамп RX 180 —
//      и точек по спидометру: стоя / 20 / 40.
// НОВОЕ v7 (нумерация сквозная: v7, v8, v9...):
//  П11. РЕЖИМ ВСЕХ КАДРОВ: в разделе Журнал галочка «все кадры 4A2 и 35D».
//      ВКЛ  — пишется КАЖДЫЙ кадр: все TX 4A2 (Блок-1/2/3, включая маяк
//             без команд) и КАЖДЫЙ входящий 35D — полными байтами.
//      ВЫКЛ — как раньше: только события и изменения байтов.
//      Состояние галочки отдаёт /status (поле alllog) — переживает F5.
//  П12. Радио «активен» синхронизировано с платой: /status возвращает
//      активный блок (blk), страница ставит радио по СОСТОЯНИЮ ПЛАТЫ
//      при каждом обновлении. Клик, не дошедший до платы, больше не врёт.
//  П13. Дубль «ОТПУЩЕНА» устранён: страница игнорирует повторный
//      pointerup по уже отпущенной кнопке; плата дополнительно отбрасывает
//      отпускание, у которого не было нажатия.
//  П14. Блок-3 НЕ активен: нажатие только пишется в журнал, в очередь
//      событий НЕ ставится и маску не трогает; отпускание без нажатия
//      игнорируется молча.
//  П15. «undefined» в АРХИВЕ устранён: /status отдаёт stArcA и stArcO
//      (раньше этих полей в JSON не было — страница писала undefined).
//  П16. Блок статуса перенесён ВНИЗ страницы (перед кнопкой OTA).
// НОВОЕ v8 (нумерация сквозная):
//  П17. Serial-лог ПОЛНОСТЬЮ удалён (Serial.begin, эхо logWrite, печати OTA).
//      Единственный канал наблюдения — веб-журнал на 192.168.4.1 и log.txt.
//  П18. Короткое имя «CAN v8» на странице (заголовок и шапка статуса).
//  П19. Ошибки старта (LittleFS, CAN-модуль) показываются на странице в
//      шапке статуса: «СТАРТ: <текст>». Плата запоминает их и отдаёт в /status.
// НОВОЕ v9 (нумерация сквозная):
//  П20. ГЛАВНЫЙ ФИКС: radio «активен» теперь РЕАЛЬНО включает блок.
//      selectBlock() раньше только запоминала activeBlk и глушила ВСЕ гейты
//      (bgOn/eng_gate/pn_gate оставались false) — отсюда «НЕ активен, кадр
//      не уйдёт» при выбранном на странице блоке. Теперь гейт выбранного
//      блока включается: Блок-1 -> bgOn=true, Блок-2 -> eng_gate=true,
//      Блок-3 -> pn_gate=true.
//  П21. Повторный выбор того же блока больше не игнорируется (раньше
//      if(n==activeBlk) return; гасил повторное включение).
//  П22. Сообщения кнопок Блоков-1/2 приведены к одной форме: когда блок
//      не активен, это видно прямо в строке журнала.
//  П23. Индикатор заполнения log.txt: в шапке статуса «заполнено X%» и
//      оценка оставшегося времени в режиме «все кадры» (~500 байт/с).

// НОВОЕ v10 (нумерация сквозная):
//  П24. БЛОК-4: одиночные кадры 4A2. Кнопки 0x01/0x02/0x08/0x10/0x20/0x40/0x80
//      шлют РОВНО ОДИН кадр: б0 = значение, б1..б7 = 00, БЕЗ контрольной
//      суммы, БЕЗ маяка (по образцу первого перебора ламп). Гейт ставит
//      только radio «активен» на Блоке-4; при активном Блоке-4 остальные
//      блоки заглушены (маяк молчит, на 4A2 идут только клики Блока-4).
//  П25. Из раздела «Лампы 35D» убрана строка-расшифровка масок б4.
//  П26. Кнопки Блока-2 переименованы: CC и SL (без слов КРУИЗ/ОГРАНИЧИТЕЛЬ).
//  П27. Из Блока-3 убрана подсказка «нажал = вставка 01 …» и из сканера
//      строка «(б6 = счётчик, пунктир)» (рамка-пунктир на б6 осталась).
//
// НОВОЕ v13 (нумерация сквозная):
//  П41. СКОРОСТЬ убрана из журнала и со страницы. Лог 9: на стоящей
//      машине с завёденным мотором б2-б3 живого 0x180 дают 127-129,
//      дёргаются +/-1 каждые ~0.5 с — это НЕ скорость (похоже на
//      напряжение бортсети x0.1 В: 12.7-12.9 В). Скорость вернём после
//      калибровки по дампу «все кадры» (точки по спидометру).
//      Синтетика 3200 для RealDash не страдает: у неё своя раскладка,
//      для неё XML верен.
//  П42. «Перебор 40/80/00» при Блоке-2 — это рукопожатие приборки на
//      запросы Блока-2 (подтверждено логами 8 и 9). На шине оно
//      останется — это ответ приборки, убрать нельзя. История пункта:
//  П43. ОТКАТ П42 по требованию пользователя: лампы CC/SL СНОВА читаются
//      с битов 6-7 б4 (0x40/0x80), как в v12. Страница ведёт себя как в v12.
//      В режиме «все кадры» полные байты 35D видны как были.
//
// НОВОЕ v11 (нумерация сквозная):
//  П28. БЛОК-2 переименован в «БЛОК-2 — MMS DLL»: из легенды убраны
//      «движок v5.0» и «приоритет 1»; имя блока в журнале —
//      «Блок-2 (MMS DLL)».
//  П29. Упоминание «v5» убрано с веб-страницы: строка статуса
//      «Режим v5: …» теперь «Блок-2 (MMS DLL): …».
//  П30. БЛОК-3 переименован в «БЛОК-3. Приборка — ЭБУ» (легенда без
//      «панель 4A2, дамп-модель, приоритет 2»); имя в журнале —
//      «Блок-3 (Приборка — ЭБУ)».
//  П31. БЛОК-1 переименован в «БЛОК-1 — фон v4.0» (из легенды убрано
//      «в движении — только 0x00»).
//  П32. Порядок блоков на странице: 1 -> 2 -> 3 -> 4 (было
//      2 -> 3 -> 1 -> 4). Лампы 35D остаются над блоками.
//
// НОВОЕ v6.3 (копилка правок, остальное не тронуто):
//  П10. Блок-3 приведён к дамп-модели кнопок ($3346 маска / $3347 события):
//      нажатие    -> событие нибл 01, вставка в ближайший слот маяка
//                    (задержка 0..период — НОРМА), б0 = маска нажатых;
//      удержание  -> маска держится в б0, нибл 01 каждый кадр НЕ дублируется
//                    (в покое младший нибл б1 = 0);
//      отпускание -> событие нибл 02, ОТДЕЛЬНАЯ вставка, б0 к кадру уже 0.
//      Счётчик (старший нибл б1) тикает каждый кадр, никогда не сбрасывается.
//      selectBlock перенесён ниже, к панельному коду (компиляция без ошибок).
//  П1. Лампы 35D — ОДИН блок по DBC (вариант Б, подтверждён выездом):
//      КРУИЗ 0x40, ОГРАНИЧИТЕЛЬ 0x80, ТОРМОЗ 0x10, флаг мигания 0x02,
//      ЗЕЛЁНАЯ 0x01. Вариант А (0x11/0x22/0x44/0x88) и старая раскладка
//      v5.4 убраны с верха страницы — в АРХИВ в самом низу.
//  П2. Сканер 35D («реакция ЭБУ»): строка-гипотеза про счётчик б6 удалена
//      (гипотеза подтверждена); остались: ожидание, счётчики, изменения
//      вне б6, байты кадра (б6 пунктиром).
//  П3. ВЫБОР АКТИВНОГО БЛОКА — radio-кнопки: на каждом блоке своя радио
//      «активен» + «никто» под статусом. Активен только один блок,
//      остальные глушатся автоматически (bgOn/eng_gate/pn_gate=0).
//      Кнопки ФОН ВКЛ/ВЫКЛ, ОТПРАВЛЯТЬ 4A2, ПАНЕЛЬ ВЫКЛ удалены.
//  П4. Блок-3 — 6 кнопок 0x10/0x20/0x08/0x04/0x40/0x80. Поведение по дамп-
//      модели перенесено в П10 (v6.3): события 01/02 вставками, без дублей.
//  П5. ЛОГ НАЖАТИЙ: каждая кнопка ЛЮБОГО блока пишет в лог строку с именем
//      блока ([Блок-1]/[Блок-2]/[Блок-3]); туда же события выбора блока.
//  П6. Скачивание лога — Blob-файл log.txt одной кнопкой, без перехода.
//  П7. SER_CP1251 — флаг кодировки Serial-монитора (УДАЛЁН в v8 вместе с Serial).
//  П8. Страница компактная: мелкие кнопки, порядок: версия -> лампы ->
//      Блок-2 -> Блок-3 -> Блок-1 -> реакция ЭБУ -> журнал -> маяк ->
//      АРХИВ -> OTA. Подпись «Импульсы уходят только через Блок-1» удалена.
//  П9. ЖЕЛЕЗОБЕТОН v6.1 не тронут: пины, Wi-Fi, OTA, KS (автозапуски —
//      изменено в v16, см. П53).
//
//  ЖЕЛЕЗОБЕТОН — НЕ МЕНЯТЬ НИ В ОДНОЙ ВЕРСИИ:
//   1) Пины:  CAN_TX_PIN 16,  CAN_RX_PIN 17
//   2) Wi-Fi: SSID CanGR, пароль granta2026
//   3) OTA-блок ниже — дословно из v2.1, включая тексты ошибок
//   4) Схема разделов IDE: 8M with spiffs (3MB APP/1.5MB SPIFFS)
//   5) Автозапуск лога по питанию (П53, изменено в v16 по требованию
//      пользователя; тесты по-прежнему стартуют только кнопками панели)
// =====================================================================

// ------------------------- ПИНЫ -------------------------------

#define CAN_TX_PIN 16
#define CAN_RX_PIN 17


// ------------------------- WI-FI  ------------------------------
const char* AP_SSID = "CanGR";
const char* AP_PASS = "granta2026";


// ------------------------- CAN ---------------------------------------
const uint32_t ID_TX     = 0x4A2;  // наш кадр управления
const uint32_t ID_STATUS = 0x35D;  // статус ЭБУ (б4 лампы/тормоз, б6 счётчик)
// П35: 551 из журнала убран — б2 не путь, а бегущий счётчик (лог 6)
const uint32_t ID_PATH   = 0x551;  // зарезервирован, в журнал НЕ пишется
// П34: раскладка по XML RealDash v4 (кадр 3200):
//   б0-б1 = обороты,  BE, x0.125 об/мин
//   б2-б3 = скорость, BE (масштаб живого кадра уточняется — П40)
const uint32_t ID_SPEED  = 0x180;

// Режимы фона (б0 кадра 4A2)
#define BG_OFF 0x00
#define BG_CC  0x40   // круиз
#define BG_LIM 0x80   // ограничитель

// База б1 и коды кнопок (v2.4.15): без нажатий б1=0x20
#define BTN_BASE   0x20
#define BTN_RESUP  0x61  // RES+
#define BTN_RESDN  0x62  // RES-
#define BTN_CANCEL 0x64  // CANCEL
#define BTN_Q1     0x68  // ?1

// ------------------------- СЕРВЕР ------------------------------------
WebServer server(80);

String hex8(uint8_t v);
String timeStr();

// ------------------------- ЛОГ ---------------------------------------
// П52 (v15): 2000 строк в RAM + сборка ответа /logtail из них каждую
// секунду выедали кучу — страница зависала и уходила «оффлайн» (лог 12).
// На экране держим 300 строк; ПОЛНЫЙ журнал по-прежнему пишется в log.txt
// на LittleFS и скачивается целиком — на экране дублировать его не нужно.
#define RING_LINES 300
String ring[RING_LINES];
int ringHead = 0, ringCount = 0;
bool logging = false;           // П53 (v16): поднимается АВТОМАТИЧЕСКИ в setup()
bool logAllFrames = false;      // П11 (v7): галочка «все кадры 4A2 и 35D»
File logFile;
bool fsFull = false;
String bootErr = "";            // П19 (v8): ошибки старта видны на странице

void ringPush(const String& s) {
  ring[ringHead] = s;
  ringHead = (ringHead + 1) % RING_LINES;
  if (ringCount < RING_LINES) ringCount++;
}

String timeStr() {
  uint32_t s = millis() / 1000;
  char b[16];
  snprintf(b, sizeof(b), "%02u:%02u:%02u",
           (unsigned)(s / 3600), (unsigned)((s / 60) % 60), (unsigned)(s % 60));
  return String(b);
}

void logWrite(const String& line) {
  String full = "[" + timeStr() + "] " + line;
  ringPush(full);
  if (logging && logFile) {
    logFile.println(full);
    // П36: разрывы и склееные строки в логе 6 — незасинхронизированный
    // буфер. Сбрасываем буфер на диск раз в 2 с.
    static uint32_t lastFlushMs = 0;
    if (millis() - lastFlushMs > 2000) { logFile.flush(); lastFlushMs = millis(); }
    static uint8_t n = 0;
    if (++n >= 50) {              // место проверяем раз в ~50 строк
      n = 0;
      if (LittleFS.usedBytes() > LittleFS.totalBytes() - 65536) {
        // место кончилось: НЕ стираем файл, прекращаем дописывать
        fsFull = true;
        logFile.close();
        logging = false;
        ringPush("[" + timeStr() + "] ЛОГ: место в LittleFS кончилось, запись остановлена");
      }
    }
  }
}

// ------------------------- СОСТОЯНИЕ ---------------------------------
int8_t   activeBlk = 0;         // П3 (v6.2): активный блок по radio: 0=никто,1,2,3
uint8_t  bgMode   = BG_OFF;     // текущий фон
bool     bgOn      = false;     // П1 (v6): гейт Блока-1 на старте ВЫКЛЮЧЕН. Раньше был true
uint8_t  pulseOne = 0;          // одиночный импульс на ближайший кадр
uint8_t  b1Held   = 0;          // П56 (v16): код кнопки Блока-1, удерживаемой сейчас
                                // (0 = никто не держит; ставит /p?st=1)
uint8_t  last35D[8] = {0,0,0,0,0,0,0,0};
bool     have35D  = false;
uint32_t last35Dms = 0;
bool     brakePressed = false;
bool     lampCC = false, lampSL = false;
bool     lampCC_grn = false, lampSL_grn = false;   // ДОБАВКА v5.4 (П9): зелёные лампы
bool     lampBlink = false;                        // ДОБАВКА v5.4 (П9): мигание оранжевых
bool     hs35D = false;                            // ДОБАВКА v5.4 (П9): маркер приёма 4A2

// ----- ДОБАВКА v6 (П3): вариант А — лампы по брифу v10 (маски б4) -----
bool vA_cc=false, vA_cc_bl=false;      // КРУИЗ:        0x11 (б0 горит, б4 мигает)
bool vA_sl=false, vA_sl_bl=false;      // ОГРАНИЧИТЕЛЬ: 0x22 (б1 горит, б5 мигает)
bool vA_or=false, vA_or_bl=false;      // ОРАНЖ. флаг:  0x44 (б2 горит, б6 мигает)
bool vA_grn=false, vA_grn_bl=false;    // ЗЕЛЁНАЯ:      0x88 (б3 горит, б7 мигает)

// ----- ДОБАВКА v6 (П4): вариант Б — по DBC (лампы в старшем ниббле) ----
bool vB_cc=false, vB_sl=false;         // КРУИЗ 0x40, ОГРАНИЧИТЕЛЬ 0x80
bool vB_blFlag=false;                  // флаг мигания оранжевых 0x02 (б1)
bool vB_grn=false;                     // ЗЕЛЁНАЯ 0x01 (б0)

// ----- ДОБАВКА v6 (П5): сканер 35D (реакция ЭБУ) -----------------------
uint8_t  prevScan35D[8] = {0,0,0,0,0,0,0,0};
bool     haveScan35D = false;
uint32_t scFrames = 0;                 // всего принято кадров 35D
uint32_t scSignals = 0;                // сигналов подано (по одному на изменение байта)
String   scLastDelta = "—";            // последние изменения вне б6
uint32_t scLastSignalMs = 0;           // когда был последний сигнал (для чипа)
uint8_t  scBurst = 0;                  // сколько изм. было в последнем кадре с сигналом

// ----- ДОБАВКА v6.1: шина, счётчик б6, потеря связи --------------------
uint8_t  scLastCnt  = 0;               // П7: счётчик б6 последнего 35D (на показ)
bool     lost35D    = false;           // П8: связь 35D потеряна (лампы погашены)
bool     busBad     = false;           // П6: шина в ошибке (bus-off)
uint32_t lastBusChk = 0;               // П6: момент последней проверки статуса шины
uint32_t lastTxErrMs = 0;              // П6: троттлинг «TX не удался»

// ------------------------- KS (v2.1, не менять) ----------------------
uint8_t ks7(const uint8_t* d) {
  uint16_t s = 0;
  for (int i = 0; i < 7; i++) s += d[i];
  return (uint8_t)(0x100 - (s & 0xFF));
}

String hex8(uint8_t v) {
  char b[4]; snprintf(b, sizeof(b), "%02X", v); return String(b);
}

// ------------------------- TX ----------------------------------------
uint32_t lastTxMs = 0;
uint32_t beacon_period = 200;   // ДОБАВКА v5.4 (П7): единый период маяка 4A2, мс
uint8_t  lastLoggedBg = 0xFF;

void sendFrame4A2() {
  uint8_t d[8];
  d[0] = bgMode;
  // П56 (v16): приоритет кадра б1: одиночный импульс -> удержание -> база
  d[1] = (pulseOne != 0) ? pulseOne : (b1Held ? b1Held : BTN_BASE);
  d[2] = d[3] = d[4] = d[5] = d[6] = 0x00;
  d[7] = ks7(d);
  twai_message_t m;
  m.identifier = ID_TX;
  m.extd = 0; m.rtr = 0; m.data_length_code = 8;
  memcpy(m.data, d, 8);
  if (twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK) {
    if (logAllFrames) {                    // П11 (v7): каждый кадр Блока-1
      String alls = "TX 4A2 [Блок-1]:";
      for (int i = 0; i < 8; i++) alls += " " + hex8(d[i]);
      logWrite(alls);
    }
    if (pulseOne != 0) {
      logWrite("TX 4A2: " + hex8(d[0]) + " " + hex8(d[1]) + " ... " + hex8(d[7]) +
               "  (импульс " + hex8(pulseOne) + ")");
    } else if (bgMode != lastLoggedBg) {
      logWrite("TX 4A2: фон " + hex8(bgMode) + " (маяк " + String(beacon_period) +
               " мс, повторы в лог не пишутся)");
      lastLoggedBg = bgMode;
    }
  } else if (millis() - lastTxErrMs > 5000) {   // П6 (v6.1): троттлинг 5 с
    lastTxErrMs = millis();
    logWrite("TX 4A2: НЕ УДАЛСЯ (шина занята или в ошибке)");
  }
  pulseOne = 0;  // импульс живёт один кадр
}

// =====================================================================
// ============ ДОБАВКА v5.0: движок по спецификации ===================
// ============ mmc_can.dll 3.1.3.0 — отдельный блок ===================
// v4.0 выше не тронут ни в одной строке. Блок пассивен, пока его
// не вызвали кнопкой /mode. Старые кнопки и /bg работают как
// работали; таймер 100 мс теперь зовёт и engTick().
// =====================================================================
static uint8_t eng_fsm = 0;   // 0=OFF, 1=CC, 2=SL (теория, см. шапку)
static uint8_t eng_cnt = 0;   // счётчик 0..15, инкремент после КАЖДОЙ отправки
static uint8_t eng_ad8 = 0;   // аккумулятор команд: 0x80 UP, 0x40 DOWN, 0x08 SET
static uint8_t eng_ada = 0;   // зеркало payload[4] из 0x035D (подтверждение ЭБУ)
static bool    eng_gate = false;

static const char* ENG_NAMES[3] = {"OFF", "CC", "SL"};

// h(X): XOR-цепочка констант по установленным битам (таблица спецификации)
uint8_t hFunc(uint8_t x) {
  // ОТКРЫТЫЙ ВОПРОС (v5.1): вклады битов 0x08/0x04 (cnt 4 и 8..15) в
  // спецификации отсутствуют — неясно, игнорирует их h или потеряны при
  // выгрузке. Проверка живым логом: сравнить КС реальных кадров 4A2 с
  // cnt>=8 с нашей формулой. Если разойдутся — добавим недостающие константы.
  static const uint8_t mask[6] = {0x80,0x40,0x20,0x10,0x02,0x01};
  static const uint8_t base[6] = {0xC9,0xEA,0x75,0xB4,0x98,0x4C};
  uint8_t s = 0;
  for (int i = 0; i < 6; i++) if (x & mask[i]) s ^= base[i];
  return s;
}

// Константа C от ad8: F1 база; UP/DOWN дают ^0x40; импульс SET даёт ^0x08
uint8_t cFromAd8(uint8_t a) {
  return 0xF1 ^ ((a & 0xC0) ? 0x40 : 0) ^ ((a & 0x08) ? 0x08 : 0);
}

// Отправитель движка: тот же ID 4A2, та же форма кадра (б3..б6=0, б7=ks7),
// но б0/б1/б2 собираются по спецификации. Отдельная функция — sendFrame4A2
// из v4.0 не меняется.
void engSend4A2() {
  uint8_t p1 = (eng_fsm << 4) | eng_cnt;
  uint8_t d[8];
  d[0] = eng_ad8;
  d[1] = p1;
  d[2] = cFromAd8(eng_ad8) ^ hFunc(p1);
  d[3] = d[4] = d[5] = d[6] = 0x00;
  d[7] = ks7(d);
  twai_message_t m;
  m.identifier = ID_TX; m.extd = 0; m.rtr = 0;
  m.data_length_code = 8;
  memcpy(m.data, d, 8);
  if (twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK) {
    if (logAllFrames) {                    // П11 (v7): каждый кадр Блока-2
      String alls = "TX 4A2 [Блок-2]:";
      for (int i = 0; i < 8; i++) alls += " " + hex8(d[i]);
      logWrite(alls);
    }
    if (d[0] != 0) {  // ПАТЧ 4 (v5.1): в лог только кадры с командой (ad8 != 0),
      // молчаливую периодику (маяк) не пишем — не затапливает SPIFFS/буфер;
      // периодика восстанавливается по меткам времени соседних записей
      logWrite("TX 4A2 [v5]: " + hex8(d[0]) + " " + hex8(d[1]) + " " + hex8(d[2]) +
               " ... " + hex8(d[7]) + "  (FSM=" + ENG_NAMES[eng_fsm] +
               " cnt=" + String(eng_cnt) + ")");
    } else {  // П38: маяк (периодика) — ранее в журнале был невидим.
              // Помечаем раз в 10 с, сами кадры не пишем (не топим буфер).
      static uint32_t lastB2BeaconLog = 0;
      if (millis() - lastB2BeaconLog > 10000) {
        lastB2BeaconLog = millis();
        logWrite("TX 4A2 [Блок-2]: маяк NN=" + hex8(d[1]) +
                 " (периодика в лог не пишется)");
      }
    }
  } else if (millis() - lastTxErrMs > 5000) {    // П6 (v6.1): троттлинг 5 с
    lastTxErrMs = millis();
    logWrite("TX 4A2 [v5]: НЕ УДАЛСЯ (шина занята или в ошибке)");
  }
  eng_cnt = (eng_cnt + 1) & 0xF;   // счётчик катится после КАЖДОЙ отправки
  eng_ad8 = 0;                     // команда уходит ровно один раз
}

// Прямой выбор режима (наше расширение; в DLL выбор шёл через SET 0->1->2->0)
// П3 (v6.2): гейт движком не поднимается — включение только через radio
// («активен» на Блоке-2). Кнопки режимов лишь выбирают FSM.
void engSetMode(uint8_t m) {
  if (m > 2 || m == eng_fsm) return;   // не новый режим — кадр не дублируем
  eng_fsm = m;
  eng_ad8 = 0;
  logWrite(String("[Блок-2] режим -> ") + ENG_NAMES[eng_fsm] +
           (eng_gate ? " (идёт периодика по маяку)" : " — Блок-2 НЕ активен, кадры не пойдут"));
}

// Команды внутри режима. ПАТЧ v5.2 (П5): по согласованию с пользователем
// кнопки шлют независимо от FSM — отступление от обработчиков DLL
// (там UP 0xFA2 молчал при FSM==0, DOWN 0xFA3 при FSM==1 без статуса
// давал импульс SET 0x08 — ветка SET удалена).
// Ограничение прежнее: при eng_gate==false кадры не передаются вовсе.
void engUp() {
  eng_ad8 ^= 0x80;
}

void engDown() {
  eng_ad8 ^= 0x40;
}

// Полное выключение движка: тишина, в ноль (наше удобство, не из DLL)
void engOff() { eng_gate = false; eng_fsm = 0; eng_ad8 = 0;
  logWrite("[Блок-2] движок выключен (тишина)"); }

// ПАТЧ 2 (v5.1): документируем два смысла выключения.
// Режим активен => кадры каждые 100 мс, как у реального модуля.
// Первый кадр после смены FSM — "объявление", дальше — периодика.
// /mode?m=0 = модуль жив в режиме OFF; "ДВИЖОК ВЫКЛ" = полная тишина.
// Пока гейт поднят, старая фоновая передача молчит (ПАТЧ 1, см. loop()).
// Отправка из СУЩЕСТВУЮЩЕГО таймера 100 мс.
void engTick() {
  if (!eng_gate) return;
  engSend4A2();
}

// ============ КОНЕЦ ДОБАВКИ v5.0 (движок) ============================

// =====================================================================
// ============ ДОБАВКА v5.4: ПАНЕЛЬ 4A2 (дамп-модель, П6) =============
// Модель (бриф v7, секция 9m; атрибуция подтверждена пользователем:
// дамп = код отправителя, панельная модель действительна):
//   б0 = маска кнопок (УРОВЕНЬ),
//   б1 = счётчик<<4 | нибл события,
//   б2..б7 = 0 (чек-суммы нет).
// Рукопожатия нет, будильника нет, лимита кадров нет — нибл живёт
// по Политике нибла. Период задаёт единый маяк beacon_period (П7).
// При активном движке (eng_gate) панель молчит — приоритет П1 из v5.1.
// =====================================================================
#define PN_DLC 8    // проектное решение: в скетче 8, дамп даёт 4 — решит прогон

static const uint8_t PN_BITS[6]  = {0x10,0x20,0x08,0x04,0x40,0x80};

// П10 (v6.3): поведение строго по дамп-модели ($3346 маска / $3347 события).
//   нажатие    -> событие нибл 01 (маска-снимок на момент нажатия);
//   удержание  -> б0 = маска, младший нибл б1 = 0 (событие НЕ дублируется);
//   отпускание -> событие нибл 02, б0 к этому кадру уже очищен;
//   счётчик старшего нибла б1 тикает каждый кадр и не сбрасывается;
//   вставка уходит в ближайший слот маяка, задержка 0..период — НОРМА.
static bool     pn_gate  = false;            // гейт ставит только radio «активен»
static bool     b4_gate  = false;            // П24 (v10): гейт Блока-4 (одиночные кадры)
static uint8_t  pn_mask   = 0;               // б0: уровень кнопок (зажаты сейчас)
static uint8_t  pn_held[6] = {0,0,0,0,0,0};  // кнопка удерживается (палец на ней)
static uint8_t  pn_cnt    = 1;               // счётчик 0..15, тикает каждый кадр
static uint8_t  pn_lastB0 = 0xFF, pn_lastNib = 0xFF;   // фильтр лога (стиль П4)

// очередь событий: 2 байта на событие (нибл 01/02 + маска-снимок), до 3 штук
#define PN_EV_Q 3
static uint8_t  pn_evNib[PN_EV_Q], pn_evMask[PN_EV_Q];
static uint8_t  pn_evHead = 0, pn_evTail = 0;          // пусто: head == tail

static void pnEvt(uint8_t nib, uint8_t mask) {
  uint8_t nx = (pn_evTail + 1) % PN_EV_Q;
  if (nx == pn_evHead) return;                         // очередь полна — дроп
  pn_evNib[pn_evTail] = nib; pn_evMask[pn_evTail] = mask; pn_evTail = nx;
}
static uint8_t pnEvtNib()  { return (pn_evHead == pn_evTail) ? 0 : pn_evNib[pn_evHead]; }
static uint8_t pnEvtMask() { return (pn_evHead == pn_evTail) ? pn_mask : pn_evMask[pn_evHead]; }

void pnSend() {
  uint8_t d[8] = {0,0,0,0,0,0,0,0};
  uint8_t nib  = pnEvtNib();
  uint8_t mask = pnEvtMask();
  d[0] = mask;
  d[1] = (uint8_t)((pn_cnt << 4) | nib);     // б2..б7 = 0: без чек-суммы
  twai_message_t m;
  m.identifier = ID_TX; m.extd = 0; m.rtr = 0;
  m.data_length_code = PN_DLC;
  memcpy(m.data, d, 8);
  if (twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK) {
    if (logAllFrames) {                    // П11 (v7): каждый кадр Блока-3
      String alls = "TX 4A2 [Блок-3]:";
      for (int i = 0; i < 8; i++) alls += " " + hex8(d[i]);
      logWrite(alls);
    }
    if (nib != 0 || d[0] != pn_lastB0 || nib != pn_lastNib) {
      logWrite(String("[Блок-3] TX 4A2: ") + hex8(d[0]) + " " + hex8(d[1]) + " " +
               hex8(d[2]) + " " + hex8(d[3]) + "  (маска " + hex8(mask) +
               ", нибл " + hex8(nib) +
               (nib == 1 ? " = НАЖАТИЕ" : nib == 2 ? " = ОТПУСКАНИЕ" : "") +
               ", счётчик " + String(pn_cnt) + ")");
      pn_lastB0 = d[0]; pn_lastNib = nib;
    }
  } else if (millis() - lastTxErrMs > 5000) {  // П6 (v6.1): троттлинг 5 с
    lastTxErrMs = millis();
    logWrite("[Блок-3] TX 4A2: НЕ УДАЛСЯ (шина занята или в ошибке)");
  }
  if (nib != 0) pn_evHead = (pn_evHead + 1) % PN_EV_Q; // событие ушло — сняли
  pn_cnt = (pn_cnt + 1) & 0xF;               // тикает после КАЖДОЙ отправки
}

// П3 (v6.2) + П10 (v6.3): выбор активного блока — radio на странице.
// Активен только ОДИН блок, остальные глушатся. Функция живёт ЗДЕСЬ:
// все переменные, которые она глушит (bgOn/eng_*/pn_*), объявлены выше.
void selectBlock(int8_t n) {
  // П20 (v9): гейт выбранного блока РЕАЛЬНО включается (раньше все гейты
  // только гасились — отсюда «НЕ активен» при выбранном блоке).
  // П21 (v9): повторный выбор того же блока переустанавливает его гейт.
  activeBlk = n;
  bgOn = false; pn_gate = false; b4_gate = false;
  eng_gate = false; eng_fsm = 0; eng_ad8 = 0;
  b1Held = 0;              // П56 (v16): смена блока сбрасывает удержание Блока-1
  if (n == 1) bgOn = true;
  if (n == 2) eng_gate = true;
  if (n == 3) pn_gate = true;
  if (n == 4) b4_gate = true;
  // П10 (v6.3): при смене блока чистим очередь событий Блока-3 и уровень
  // кнопок, чтобы «застрявшие» нажатия не выстрелили при возврате блока
  pn_evHead = pn_evTail = 0;
  pn_mask = 0;
  for (int i = 0; i < 6; i++) pn_held[i] = 0;
  static const char* NAMES[5] = {
    "НИКТО — тишина на 4A2",
    "Блок-1 (фон v4.0)",
    "Блок-2 (MMS DLL)",
    "Блок-3 (Приборка — ЭБУ)",
    "Блок-4 (одиночные кадры)" };
  logWrite(String("ВЫБОР БЛОКА: активен ") + NAMES[n] + "; остальные заглушены");
}

// ----- ДОБАВКА v6.1 (П8): гасим лампы всех трёх раскладок разом -------
void clearAllLamps() {
  lampCC = lampSL = lampCC_grn = lampSL_grn = lampBlink = false;
  vA_cc = vA_cc_bl = vA_sl = vA_sl_bl = vA_or = vA_or_bl = vA_grn = vA_grn_bl = false;
  vB_cc = vB_sl = vB_blFlag = vB_grn = false;
}

// ------------------------- RX ----------------------------------------
void onRx(const twai_message_t& m) {
  if (m.identifier == ID_STATUS && m.data_length_code == 8) {
    // П37: б6 — счётчик; биты 6-7 б4 — бегущий ответ приборки на
    // Блок-2 (лог 8: ходят 00-40-80 сами, кнопки не трогались).
    uint8_t b4m = m.data[4] & 0x3F, b4o = last35D[4] & 0x3F;
    bool changed = false;
    if (!have35D) changed = true;                 // первый кадр пишем всегда
    else for (int i = 0; i < 8; i++)
           if (i != 6 && (i == 4 ? b4m != b4o : m.data[i] != last35D[i])) {
             changed = true; break; }
    if (logAllFrames) {                    // П11 (v7): КАЖДЫЙ входящий 35D
      String s = "RX 35D (все):";
      for (int i = 0; i < 8; i++) s += " " + hex8(m.data[i]);
      logWrite(s);
    } else if (changed) {
      String s = "RX 35D:";
      for (int i = 0; i < 8; i++) s += " " + hex8(m.data[i]);
      logWrite(s);
    }
    memcpy(last35D, m.data, 8);
    have35D = true;
    last35Dms = millis();
    scLastCnt = m.data[6];               // П7 (v6.1): счётчик б6 на показ
    if (lost35D) {                       // П8 (v6.1): связь вернулась
      lost35D = false;
      logWrite("RX 35D: связь восстановлена");
    }
    eng_ada = m.data[4];                          // ДОБАВКА v5.0: подтверждение ЭБУ
    // ПАТЧ v5.4 (П8): раскладка подтверждена, комментарии v2.1 были перепутаны
    // П43 (откат П42): оранжевые CC/SL снова читаются с битов 6-7 б4 — как было в v12.
    lampCC    = (m.data[4] & 0x40) != 0;          // оранжевая КРУИЗА
    lampSL    = (m.data[4] & 0x80) != 0;          // оранжевая ОГРАНИЧИТЕЛЯ
    lampCC_grn= (m.data[4] & 0x04) != 0;          // зелёная круиза (пара к 0x40)
    lampSL_grn= (m.data[4] & 0x08) != 0;          // зелёная ограничителя (пара к 0x80)
    lampBlink = (m.data[4] & 0x22) != 0;          // мигание (обе половины, кейс 2)
    brakePressed = (m.data[4] & 0x10) != 0;       // тормоз — подтверждено xlsx
    hs35D     = (m.data[1] & 0x04) != 0;          // б1 бит2: «ЭБУ видит наш 4A2»

    // ----- ДОБАВКА v6 (П3): вариант А — бриф v10, раскладка б4 -----
    vA_cc    = (m.data[4] & 0x01) != 0;  vA_cc_bl = (m.data[4] & 0x10) != 0;
    vA_sl    = (m.data[4] & 0x02) != 0;  vA_sl_bl = (m.data[4] & 0x20) != 0;
    vA_or    = (m.data[4] & 0x04) != 0;  vA_or_bl = (m.data[4] & 0x40) != 0;
    vA_grn   = (m.data[4] & 0x08) != 0;  vA_grn_bl= (m.data[4] & 0x80) != 0;

    // ----- ДОБАВКА v6 (П4): вариант Б — DBC-карта б4 -----
    vB_cc    = (m.data[4] & 0x40) != 0;
    vB_sl    = (m.data[4] & 0x80) != 0;
    vB_blFlag= (m.data[4] & 0x02) != 0;   // флаг мигания оранжевых
    vB_grn   = (m.data[4] & 0x01) != 0;

    // ----- ДОБАВКА v6 (П5): сканер — реакция ЭБУ -----
    // Каждый входящий 35D считаем. Сравниваем с предыдущим ВСЕ байты,
    // КРОМЕ байта 6 (счётчик). На КАЖДОЕ изменение отдельного байта —
    // отдельный сигнал: счётчик + дельта + строка в лог.
    scFrames++;
    if (!haveScan35D) {
      memcpy(prevScan35D, m.data, 8);
      haveScan35D = true;
    } else {
      String delta = "";
      uint8_t burst = 0;
      for (int i = 0; i < 8; i++) {
        if (i == 6) continue;                 // б6 = счётчик, не учитывается
        uint8_t cur = m.data[i], prv = prevScan35D[i];
        if (i == 4) { cur &= 0x3F; prv &= 0x3F; }  // П37: биты 6-7 б4 — рукопожатие
        if (cur != prv) {
          if (delta.length()) delta += "; ";
          delta += "б" + String(i) + ": " + hex8(prv) + "→" + hex8(cur);
          prevScan35D[i] = m.data[i];
          burst++;
          scSignals++;                        // сигнал — на каждое изменение
        }
      }
      if (burst) {
        scLastDelta = delta;
        scBurst = burst;
        scLastSignalMs = millis();
        logWrite("СКАНЕР 35D: " + String(burst) + " изм. — " + delta);
      }
    }
  }
  // П41: СКОРОСТЬ из журнала убрана. Б2-б3 живого 0x180 — не скорость
  // (лог 9: на стоячей машине 127-129, похоже на напряжение бортсети x0.1 В).
  // П40: в режиме «все кадры» пишется полный дамп RX 180 (все 8 байтов) —
  // по нему после выезда с точками по спидометру зададим точную формулу.
  if (m.identifier == ID_SPEED && m.data_length_code == 8) {
    if (logAllFrames) {
      String alls = "RX 180 (все):";
      for (int i = 0; i < 8; i++) alls += " " + hex8(m.data[i]);
      logWrite(alls);
    }
  }
}

// ================== OTA: из v2.1, один в один ==================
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

// ------------------------- ВЕБ-ПАНЕЛЬ --------------------------------
const char PAGE_PROLOG[] = R"rawl(<html><head><meta charset='utf-8'>
<meta name='viewport' content='width=device-width,initial-scale=1'>
<title>CAN v16</title><style>
body{font-family:sans-serif;background:#111;color:#ddd;margin:8px auto;max-width:720px;padding:0 4px}
h2{color:#8cf;margin:8px 0 4px;font-size:1.1em}
h3{color:#8cf;margin:10px 0 4px;font-size:.95em}
button{margin:2px;padding:5px 9px;font-size:13px;border-radius:5px;border:0;background:#2a4;color:#fff;user-select:none;-webkit-user-select:none;-webkit-touch-callout:none}
button.off{background:#555}button.danger{background:#a33}button.warn{background:#c80}button.v5{background:#36c}button.hold{background:#b52}
#st{font-size:13px;line-height:1.5;background:#1c1c1c;padding:6px;border-radius:6px}
.stl{font-size:12px;line-height:1.5;background:#1c1c1c;padding:6px;border-radius:6px}
#log{background:#000;color:#9f9;font-family:monospace;font-size:11px;height:200px;overflow:auto;padding:5px;white-space:pre-wrap}
fieldset.blk{border:1px solid #3a3a3a;border-radius:8px;margin:8px 0;padding:4px 8px 8px}
fieldset.blk legend{color:#8cf;font-weight:bold;padding:1px 8px;background:#1c1c1c;border:1px solid #3a3a3a;border-radius:6px;font-size:12px}
fieldset.b2{border-color:#3af}fieldset.b2 legend{color:#7cf;border-color:#3af}
fieldset.b3{border-color:#2c5}fieldset.b3 legend{color:#8f8;border-color:#2c5}
fieldset.b1{border-color:#c80}fieldset.b1 legend{color:#fc6;border-color:#c80}
fieldset.bA{border-color:#666}fieldset.bA legend{color:#999;border-color:#666}
fieldset.bO{border-color:#666}fieldset.bO legend{color:#999;border-color:#666}
fieldset.bS{border-color:#fa3}fieldset.bS legend{color:#fb6;border-color:#fa3}
fieldset.b4{border-color:#a6f}fieldset.b4 legend{color:#b8f;border-color:#a6f}
.lamp{display:inline-block;width:16px;height:16px;border-radius:50%;border:2px solid #555;margin-right:3px;vertical-align:middle}
.lamp.on-org{background:#ff9f00;border-color:#ff9f00}
.lamp.on-grn{background:#2ecc40;border-color:#2ecc40}
.lamp.blink{animation:bl .6s step-end infinite}
@keyframes bl{50%{opacity:.15}}
.b6skip{border:2px dashed #c80}
input[type=number]{background:#222;color:#ddd;border:1px solid #555;border-radius:4px;padding:4px;width:60px}
.sel{font-size:11px;color:#8cf;font-weight:normal}
.hint{font-size:11px;color:#888}
</style></head><body>
<h2>CAN v16</h2>
<fieldset class='blk'><legend>Лампы 35D — единый блок (DBC: 0x40/0x80/0x10/0x02/0x01)</legend><div id='stLamp' class='stl'>...</div></fieldset>
<fieldset class='blk b1'><legend>БЛОК-1 — фон v4.0 <label class='sel'><input type='radio' name='blk' value='1' onchange="sel(1)">активен</label></legend>
<button onclick="f('/bg?m=0')">ВЫКЛ 0x00</button>
<button class='warn' onclick="f('/bg?m=64')">КРУИЗ 0x40</button>
<button class='warn' onclick="f('/bg?m=128')">ОГРАНИЧИТЕЛЬ 0x80</button>
<button onclick="f('/p?c=97')">RES+ 0x61</button>
<button onclick="f('/p?c=98')">RES- 0x62</button>
<button onclick="f('/p?c=100')">CANCEL 0x64</button>
<button onclick="f('/p?c=104')">?1 0x68</button><br>
<span class='hint'>П56 (v16): кнопки с удержанием — держим, код сыплется каждый кадр маяка; старые кнопки не тронуты</span><br>
<button class='hold' onpointerdown="f('/p?c=97&st=1')" onpointerup="f('/p?c=97&st=0')" onpointerleave="f('/p?c=97&st=0')" onpointercancel="f('/p?c=97&st=0')" oncontextmenu="return false">RES+ УДЕРЖ. 0x61</button>
<button class='hold' onpointerdown="f('/p?c=98&st=1')" onpointerup="f('/p?c=98&st=0')" onpointerleave="f('/p?c=98&st=0')" onpointercancel="f('/p?c=98&st=0')" oncontextmenu="return false">RES- УДЕРЖ. 0x62</button>
</fieldset>
<fieldset class='blk b2'><legend>БЛОК-2 — MMS DLL <label class='sel'><input type='radio' name='blk' value='2' onchange="sel(2)">активен</label></legend>
<button class='v5' onclick="f('/mode?m=1')">CC</button>
<button class='v5' onclick="f('/mode?m=2')">SL</button>
<button class='v5' onclick="f('/mode?m=0')">OFF</button>
<button class='v5' onclick="f('/eng?act=up')">UP</button>
<button class='v5' onclick="f('/eng?act=down')">DOWN</button>
</fieldset>
<fieldset class='blk b3'><legend>БЛОК-3. Приборка — ЭБУ <label class='sel'><input type='radio' name='blk' value='3' onchange="sel(3)">активен</label></legend>
<button onpointerdown="ph(0,1)" onpointerup="ph(0,0)" onpointerleave="ph(0,0)" onpointercancel="ph(0,0)" oncontextmenu="return false">0x10</button>
<button onpointerdown="ph(1,1)" onpointerup="ph(1,0)" onpointerleave="ph(1,0)" onpointercancel="ph(1,0)" oncontextmenu="return false">0x20</button>
<button onpointerdown="ph(2,1)" onpointerup="ph(2,0)" onpointerleave="ph(2,0)" onpointercancel="ph(2,0)" oncontextmenu="return false">0x08</button>
<button onpointerdown="ph(3,1)" onpointerup="ph(3,0)" onpointerleave="ph(3,0)" onpointercancel="ph(3,0)" oncontextmenu="return false">0x04</button>
<button onpointerdown="ph(4,1)" onpointerup="ph(4,0)" onpointerleave="ph(4,0)" onpointercancel="ph(4,0)" oncontextmenu="return false">0x40</button>
<button onpointerdown="ph(5,1)" onpointerup="ph(5,0)" onpointerleave="ph(5,0)" onpointercancel="ph(5,0)" oncontextmenu="return false">0x80</button>
</fieldset>
<fieldset class='blk b4'><legend>БЛОК-4 — одиночные кадры 4A2 (без маяка и КС) <label class='sel'><input type='radio' name='blk' value='4' onchange="sel(4)">активен</label></legend>
<button onclick="f('/b4?c=1')">0x01</button>
<button onclick="f('/b4?c=2')">0x02</button>
<button onclick="f('/b4?c=8')">0x08</button>
<button onclick="f('/b4?c=16')">0x10</button>
<button onclick="f('/b4?c=32')">0x20</button>
<button onclick="f('/b4?c=64')">0x40</button>
<button onclick="f('/b4?c=128')">0x80</button>
</fieldset>
<fieldset class='blk bS'><legend>Реакция ЭБУ — сканер 35D (б6 не учитывается)</legend><div id='stScan' class='stl'>...</div></fieldset>
<h3>Журнал</h3>
<button onclick="f('/log?act=start')">Старт лога</button>
<button onclick="f('/log?act=stop')">Стоп лога</button>
<button class='danger' onclick="if(confirm('Стереть журнал полностью?'))f('/log?act=clear')">Очистить</button>
<button onclick="dl()">Скачать log.txt</button><br>
<span class='hint'>П53: лог пишется АВТОМАТИЧЕСКИ по питанию; П54: «Очистить» не останавливает запись; П55: «Скачать» работает на ходу</span><br>
<label class='hint'><input type='checkbox' id='allcb' onchange="alllog(this.checked)"> все кадры 4A2 и 35D (пишется каждый кадр, полными байтами)</label>
<h3>Журнал (последние строки)</h3><div id='log'></div>
<fieldset class='blk'><legend>Общий маяк 4A2 (ритм всех блоков)</legend>
Период: <input id='bgp' type='number' value='200' min='10' max='1000'> мс
<button onclick="f('/bg?period=' + document.getElementById('bgp').value)">ПРИМЕНИТЬ</button>
</fieldset>
<fieldset class='blk bA'><legend>АРХИВ — вариант А (0x11/0x22/0x44/0x88), не активен</legend><div id='stArcA' class='stl'>...</div></fieldset>
<fieldset class='blk bO'><legend>АРХИВ — старая раскладка v5.4, не активна</legend><div id='stArcO' class='stl'>...</div></fieldset>
<div class='hint'>Активный блок: <label><input type='radio' name='blk' value='0' onchange="sel(0)">никто (тишина на 4A2)</label></div>
<div id='st'>...</div>
<br><a href='/ota'><button class='off'>OTA</button></a>
<script>
function f(u){fetch(u)}
function sel(n){f('/blk?n='+n)}
var phState=[0,0,0,0,0,0];
function ph(c,d){if(phState[c]==d)return;phState[c]=d;f('/pn?ch='+c+'&st='+d)}  /* П13 v7: дубль отпуска отброшен */
function alllog(v){f('/alllog?on='+(v?1:0))}
function setBlk(n){document.querySelectorAll('input[name=blk]').forEach(function(r){r.checked=(+r.value===n)})}  /* П12 v7 */
function dl(){
 fetch('/log/download').then(function(r){return r.text()}).then(function(t){
  var a=document.createElement('a');
  a.href=URL.createObjectURL(new Blob(['\uFEFF'+t],{type:'text/plain;charset=utf-8'}));
  a.download='log.txt';a.click();});
}
setInterval(function(){
  fetch('/logtail').then(function(r){return r.text()}).then(function(t){
    var el=document.getElementById('log'); el.textContent=t; el.scrollTop=el.scrollHeight;});
  fetch('/status').then(function(r){return r.json()}).then(function(j){
    document.getElementById('st').innerHTML=j.html;
    document.getElementById('stLamp').innerHTML=j.stLamp;
    document.getElementById('stScan').innerHTML=j.stScan;
    document.getElementById('stArcA').innerHTML=j.stArcA;
    document.getElementById('stArcO').innerHTML=j.stArcO;
    setBlk(j.blk);
    document.getElementById('allcb').checked=!!j.alllog;
  });
},1000);
</script></body></html>)rawl";

String statusHtml() {
  // П3 (v6.2): писатель — активный блок по radio
  static const char* WRITER[5] = {"", "Блок-1", "Блок-2", "Блок-3", "Блок-4"};
  String s = "<b>CAN v16</b> · Общий маяк: " + String(beacon_period) + " мс · " +
             (activeBlk ? (String("4A2 пишет: ") + WRITER[activeBlk]) : String("4A2 не отправляется")) +
             " · <b>ШИНА:</b> " + (busBad ? String("<span style='color:#f66'>ОШИБКА (bus-off)</span>")
                                          : String("<span style='color:#8f8'>ОК</span>"));
  if (bootErr.length()) s += " · <span style='color:#f66'>СТАРТ: " + bootErr + "</span>";
  s += "<br><b>Блок-2 (MMS DLL):</b> " + String(ENG_NAMES[eng_fsm]) +
             (eng_gate ? " (кадр уйдёт на ближайшем тике)" : "");
  s += "<br><b>Фон (Блок-1):</b> " + String(bgOn ?
             (bgMode == BG_OFF ? "ВКЛ, режим ВЫКЛ (0x00)" :
              bgMode == BG_LIM ? "ВКЛ, режим ОГРАНИЧИТЕЛЬ (0x80)" : "ВКЛ, режим КРУИЗ (0x40)") :
             "ВЫКЛ — Блок-1 заглушен, тишина");
  if (b1Held) s += " · <span style='color:#fc6'>УДЕРЖАНИЕ: код " + hex8(b1Held) + " каждый кадр</span>";
  s += "<br><b>ЭБУ:</b> ";
  if (millis() - last35Dms > 2000) s += String("35D: НЕТ СВЯЗИ") +
             (lost35D ? String(" (лампы погашены)") : String(""));
  else {
    if (!brakePressed && !lampCC_grn && !lampSL_grn) s += "ламп нет";
    if (lampCC) s += "КРУИЗ (0x40) ";           // исправление v2.1 (П8)
    if (lampSL) s += "ОГРАНИЧИТЕЛЬ (0x80) ";    // исправление v2.1 (П8)
    if (brakePressed) s += "ТОРМОЗ (0x10)";
  }
  s += "<br><b>Лог:</b> " + String(fsFull ? "место кончилось" :
       logging ? "пишется" : (ringCount == 0 ? "пусто" : "остановлен"));
  // П23 (v9): заполнение log.txt и оценка времени в режиме «все кадры»
  if (logAllFrames && logging) {
    uint32_t budget = LittleFS.totalBytes() - 65536;
    uint32_t used   = LittleFS.usedBytes();
    uint32_t pct    = budget ? used * 100 / budget : 0;
    if (pct > 100) pct = 100;
    uint32_t freeB  = used < budget ? budget - used : 0;
    uint32_t etaMin = freeB / 500 / 60;   // ~500 байт/с в режиме «все кадры»
    s += " · заполнено " + String((int)pct) + "% · осталось ~" +
         String((int)(etaMin / 60)) + " ч " + String((int)(etaMin % 60)) + " мин";
  }
  // ДОБАВКА v5.4 (П7/П6): единый маяк и панель 4A2
  s += "<br><b>Маяк 4A2:</b> период " + String(beacon_period) + " мс";
  s += "<br><b>Панель 4A2:</b> " +
       (pn_gate ? String("активна | маска ") + hex8(pn_mask) +
                  " | событий в очереди: " + String((uint8_t)((pn_evTail + PN_EV_Q - pn_evHead) % PN_EV_Q)) +
                  " | ближайший нибл " + hex8(pnEvtNib()) +
                  " | счётчик " + String(pn_cnt)
                : String("не активна"));
  s += String("<br><b>Маркер приёма 4A2 (б1 бит2):</b> ") + (hs35D ? "ЕСТЬ" : "нет");
  s += "<br><b>б4 35D:</b> " + hex8(last35D[4]);
  return s;
}

// П2 (v6.2): единый блок ламп по DBC (вариант Б, подтверждён выездом)
String statusLampDBC() {
  String s = "";
  String cls = String("lamp") + ((vB_blFlag || vB_cc) ? " on-org" : "") + (vB_blFlag ? " blink" : "");
  s += "<span class='" + cls + "'></span>КРУИЗ ор. <b>" +
       (vB_blFlag ? "МИГАЕТ" : (vB_cc ? "ГОРИТ" : "—")) + "</b>&nbsp; ";
  cls = String("lamp") + ((vB_blFlag || vB_sl) ? " on-org" : "") + (vB_blFlag ? " blink" : "");
  s += "<span class='" + cls + "'></span>ОГРАНИЧИТЕЛЬ ор. <b>" +
       (vB_blFlag ? "МИГАЕТ" : (vB_sl ? "ГОРИТ" : "—")) + "</b>&nbsp; ";
  cls = String("lamp") + (brakePressed ? " on-org" : "");
  s += "<span class='" + cls + "'></span>ТОРМОЗ <b>" + (brakePressed ? "ДА" : "нет") + "</b>&nbsp; ";
  s += String("<span class='lamp") + (vB_blFlag ? " on-org blink" : "") +
       "'></span>флаг мигания <b>" + (vB_blFlag ? "ИДЁТ" : "—") + "</b>&nbsp; ";
  cls = String("lamp") + (vB_grn ? " on-grn" : "");
  s += "<span class='" + cls + "'></span>ЗЕЛЁНАЯ <b>" + (vB_grn ? "ГОРИТ" : "—") + "</b>";
  return s;
}

// П1 (v6.2): старая раскладка v5.4 — теперь только в АРХИВЕ внизу страницы
String statusLampOld() {
  String s = "<span class='hint'>историческая, не активна · </span>";
  s += String("<span class='lamp") + (lampCC     ? " on-org" : "") + "'></span>CC ор. <b>"  + (lampCC     ? "ГОРИТ" : "—") + "</b>&nbsp; ";
  s += String("<span class='lamp") + (lampSL     ? " on-org" : "") + "'></span>SL ор. <b>"  + (lampSL     ? "ГОРИТ" : "—") + "</b>&nbsp; ";
  s += String("<span class='lamp") + (lampCC_grn ? " on-grn" : "") + "'></span>CC зел. <b>" + (lampCC_grn ? "ГОРИТ" : "—") + "</b>&nbsp; ";
  s += String("<span class='lamp") + (lampSL_grn ? " on-grn" : "") + "'></span>SL зел. <b>" + (lampSL_grn ? "ГОРИТ" : "—") + "</b>&nbsp; ";
  s += String("<span class='lamp") + (lampBlink  ? " on-org blink" : "") + "'></span>мигание <b>" + (lampBlink ? "ИДЁТ" : "—") + "</b>&nbsp; ";
  s += String("<span class='lamp") + (brakePressed ? " on-org" : "") + "'></span>тормоз <b>" + (brakePressed ? "ДА" : "нет") + "</b>";
  s += "<br>маски б4 (старые): КРУИЗ 0x40 · ОГРАНИЧ. 0x80 · ЗЕЛ. КРУИЗА 0x04 · ЗЕЛ. ОГРАНИЧ. 0x08 · мигание 0x22 · тормоз 0x10";
  return s;
}

// ДОБАВКА v6 (П3): строка варианта А — бриф v10
String statusLampA() {
  String s = "";
  // лампа: <span class='lamp ...'></span>Имя <b>СОСТОЯНИЕ</b>
  String st;
  st = vA_cc_bl ? "МИГАЕТ" : (vA_cc ? "ГОРИТ" : "—");
  s += String("<span class='lamp") + ((vA_cc_bl || vA_cc) ? " on-org" : "") +
       (vA_cc_bl ? " blink" : "") + "'></span>КРУИЗ ор. <b>" + st + "</b>&nbsp;&nbsp;";
  st = vA_sl_bl ? "МИГАЕТ" : (vA_sl ? "ГОРИТ" : "—");
  s += String("<span class='lamp") + ((vA_sl_bl || vA_sl) ? " on-org" : "") +
       (vA_sl_bl ? " blink" : "") + "'></span>ОГРАНИЧИТЕЛЬ ор. <b>" + st + "</b>&nbsp;&nbsp;";
  st = vA_or_bl ? "МИГАЕТ" : (vA_or ? "ГОРИТ" : "—");
  s += String("<span class='lamp") + ((vA_or_bl || vA_or) ? " on-org" : "") +
       (vA_or_bl ? " blink" : "") + "'></span>ОРАНЖ. флаг <b>" + st + "</b>&nbsp;&nbsp;";
  st = vA_grn_bl ? "МИГАЕТ" : (vA_grn ? "ГОРИТ" : "—");
  s += String("<span class='lamp") + ((vA_grn_bl || vA_grn) ? " on-grn" : "") +
       (vA_grn_bl ? " blink" : "") + "'></span>ЗЕЛЁНАЯ <b>" + st + "</b>";
  s += "<br>маски: КРУИЗ 0x11 (б0 горит / б4 мигает) · ОГРАНИЧ. 0x22 (б1/б5) · ОРАНЖ. 0x44 (б2/б6) · ЗЕЛ. 0x88 (б3/б7)";
  return s;
}

// ДОБАВКА v6 (П4): строка варианта Б — DBC
String statusLampB() {
  String s = "";
  String cls = String("lamp") + ((vB_blFlag || vB_cc) ? " on-org" : "") +
               (vB_blFlag ? " blink" : "");
  s += "<span class='" + cls + "'></span>КРУИЗ ор. <b>" +
       (vB_blFlag ? "МИГАЕТ" : (vB_cc ? "ГОРИТ" : "—")) + "</b>&nbsp;&nbsp;";
  cls = String("lamp") + ((vB_blFlag || vB_sl) ? " on-org" : "") +
        (vB_blFlag ? " blink" : "");
  s += "<span class='" + cls + "'></span>ОГРАНИЧИТЕЛЬ ор. <b>" +
       (vB_blFlag ? "МИГАЕТ" : (vB_sl ? "ГОРИТ" : "—")) + "</b>&nbsp;&nbsp;";
  cls = String("lamp") + (vB_blFlag ? " on-org blink" : "");
  s += "<span class='" + cls + "'></span>ОРАНЖ. флаг мигания <b>" +
       (vB_blFlag ? "ИДЁТ" : "—") + "</b>&nbsp;&nbsp;";
  cls = String("lamp") + (vB_grn ? " on-grn" : "");
  s += "<span class='" + cls + "'></span>ЗЕЛЁНАЯ <b>" + (vB_grn ? "ГОРИТ" : "—") + "</b>";
  s += "<br>маски: КРУИЗ 0x40 (б4) · ОГРАНИЧ. 0x80 (б5) · флаг мигания 0x02 (б1) · ЗЕЛ. 0x01 (б0)";
  return s;
}

// ДОБАВКА v6 (П5): строка сканера 35D
String statusScan() {
  bool active = scLastSignalMs != 0 && (millis() - scLastSignalMs < 900);
  String s = String("<span class='lamp") + (active ? " on-grn" : "") + "'></span>";
  if (active) s += "<b>СИГНАЛ ×" + String(scBurst) + "</b>";
  else        s += "ожидание";
  s += "<br>кадров 35D принято: <b>" + String(scFrames) + "</b> · сигналов подано: <b>" +
       String(scSignals) + "</b>";
  s += "<br>последние изменения (вне б6): " + scLastDelta;
  s += "<br>байты последнего 35D: ";
  for (int i = 0; i < 8; i++) {
    s += (i == 6 ? String("<span class='b6skip'>") : String("")) + hex8(last35D[i]) +
         (i == 6 ? String("</span>") : String(""));
    if (i < 7) s += " ";
  }
  return s;
}

String jsonEscape(const String& h) {
  String out = h;
  out.replace("\\", "\\\\");
  out.replace("\"", "'");
  return out;
}

void webInit() {
  server.on("/", []() { server.send_P(200, "text/html", PAGE_PROLOG); });

  server.on("/status", []() {
    String out = "{\"html\":\"" + jsonEscape(statusHtml()) + "\"";
    out += ",\"stLamp\":\"" + jsonEscape(statusLampDBC()) + "\"";
    out += ",\"stB\":\"" + jsonEscape(statusLampB()) + "\"";
    out += ",\"stScan\":\"" + jsonEscape(statusScan()) + "\"";
    out += ",\"stArcA\":\"" + jsonEscape(statusLampA()) + "\"";   // П15 (v7)
    out += ",\"stArcO\":\"" + jsonEscape(statusLampOld()) + "\""; // П15 (v7)
    out += ",\"blk\":" + String(activeBlk);                      // П12 (v7)
    out += ",\"alllog\":" + String(logAllFrames ? 1 : 0);        // П11 (v7)
    out += "}";
    server.send(200, "application/json", out);
  });

  server.on("/logtail", []() {
    // П52 (v15): reserve на всю длину ответа — одна аллокация вместо
    // перевыделений на каждую конкатенацию (раньше это фрагментировало кучу).
    String out;
    size_t est = 0;
    for (int i = 0; i < ringCount; i++)
      est += ring[(ringHead - ringCount + i + RING_LINES) % RING_LINES].length() + 1;
    out.reserve(est + 16);
    for (int i = 0; i < ringCount; i++)
      out += ring[(ringHead - ringCount + i + RING_LINES) % RING_LINES] + "\n";
    server.send(200, "text/plain", out);
  });

  // П3 (v6.2): выбор активного блока (radio на странице)
  server.on("/blk", []() {
    int n = server.arg("n").toInt();
    if (n >= 0 && n <= 4) selectBlock((int8_t)n);
    server.send(200, "text/plain", "ok");
  });

  // П11 (v7): галочка «все кадры 4A2 и 35D»
  server.on("/alllog", []() {
    logAllFrames = server.arg("on").toInt() != 0;
    logWrite(String("ЛОГ: режим ВСЕХ кадров 4A2/35D ") + (logAllFrames ? "ВКЛ" : "ВЫКЛ"));
    server.send(200, "text/plain", "ok");
  });

  // ДОБАВКА v5.0: прямой выбор режима движка (П5 v6.2: лог с именем блока)
  server.on("/mode", []() {
    int m = server.arg("m").toInt();
    if (m >= 0 && m <= 2) engSetMode((uint8_t)m);
    server.send(200, "text/plain", "ok");
  });

  // ДОБАВКА v5.0: полное выключение движка
  // ПАТЧ v5.2 (П5): кнопки UP/DOWN с панели; шлют при любом FSM.
  // П5 (v6.2): каждое нажатие кнопки Блока-2 — отдельная строка в лог
  server.on("/eng", []() {
    String a = server.arg("act");
    if      (a == "up")   { engUp();   logWrite(String("[Блок-2] кнопка UP (RES+) — импульс в б0") +
               (eng_gate ? " (уйдёт с ближайшим маяком)" : " — Блок-2 НЕ активен, кадр не уйдёт")); }
    else if (a == "down") { engDown(); logWrite(String("[Блок-2] кнопка DOWN (RES-) — импульс в б0") +
               (eng_gate ? " (уйдёт с ближайшим маяком)" : " — Блок-2 НЕ активен, кадр не уйдёт")); }
    else if (a == "off")  engOff();
    server.send(200, "text/plain", "ok");
  });

  // П10 (v6.3): кнопки Блока-3 по дамп-модели. st=1 нажата, st=0 отпущена.
  // Каждое действие ставит событие (01 нажатие / 02 отпускание) — вставка
  // уйдёт в ближайший слот маяка. Гейт ставит только radio «активен».
  server.on("/pn", []() {
    if (server.hasArg("ch")) {
      int i = server.arg("ch").toInt();
      int st = server.arg("st").toInt();
      if (i >= 0 && i < 6) {
        uint8_t b = PN_BITS[i];
        if (st) {
          if (!pn_gate) {
            // П14 (v7): блок не активен — только строка в журнале,
            // очередь и маску не трогаем
            logWrite(String("[Блок-3] кнопка 0x") + hex8(b) +
                     " НАЖАТА — Блок-3 НЕ активен, кадр не уйдёт");
          } else {
            pn_mask |= b; pn_held[i] = 1;
            pnEvt(1, pn_mask);            // событие НАЖАТИЕ (01)
            logWrite(String("[Блок-3] кнопка 0x") + hex8(b) +
                     " НАЖАТА — в очередь события 01");
          }
        } else {
          if (pn_held[i]) {               // П13 (v7): отпускание только после нажатия
            pn_held[i] = 0; pn_mask &= ~b;
            if (pn_gate) pnEvt(2, pn_mask); // событие ОТПУСКАНИЕ (02)
            logWrite(String("[Блок-3] кнопка 0x") + hex8(b) +
                     " ОТПУЩЕНА — в очередь события 02");
          } // иначе: дубль pointerup или отпускание без нажатия — молча игнор
        }
      }
    }
    server.send(200, "text/plain", "ok");
  });

  // П24 (v10): Блок-4 — одиночный кадр 4A2: б0 = значение, б1..б7 = 00,
  // БЕЗ КС, БЕЗ маяка. Гейт ставит только radio «активен» на Блоке-4.
  server.on("/b4", []() {
    int c = server.arg("c").toInt();
    if (c == 0x01 || c == 0x02 || c == 0x08 || c == 0x10 ||
        c == 0x20 || c == 0x40 || c == 0x80) {
      if (!b4_gate) {
        logWrite(String("[Блок-4] кнопка 0x") + hex8(c) +
                 " — Блок-4 НЕ активен, кадр не уйдёт");
      } else {
        uint8_t d[8] = {0,0,0,0,0,0,0,0};
        d[0] = (uint8_t)c;                    // б1..б7 нули: без КС, как в первом переборе
        twai_message_t m;
        m.identifier = ID_TX; m.extd = 0; m.rtr = 0;
        m.data_length_code = 8;
        memcpy(m.data, d, 8);
        if (twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK) {
          logWrite(String("[Блок-4] TX 4A2: ") + hex8(d[0]) +
                   " 00 00 00 00 00 00 00  (одиночный кадр, без КС)");
        } else {
          logWrite("[Блок-4] TX 4A2: НЕ УДАЛСЯ (шина занята или в ошибке)");
        }
      }
    }
    server.send(200, "text/plain", "ok");
  });

  server.on("/bg", []() {
    // ДОБАВКА v5.4 (П7): единый период маяка — действует и для фона, и для панели
    if (server.hasArg("period")) {
      int p = server.arg("period").toInt();
      if (p >= 10 && p <= 1000) { beacon_period = (uint16_t)p;
        logWrite("МАЯК 4A2: период = " + String(p) + " мс"); }
    }
    // П3 (v6.2): гейт Блока-1 ставит только radio «активен» (act=on/off
    // сохранены для совместимости, кнопок на странице больше нет)
    String bga = server.arg("act");
    if (bga == "on")  { bgOn = true;  logWrite("[Блок-1] ФОН ВКЛ"); }
    if (bga == "off") { bgOn = false; logWrite("[Блок-1] ФОН ВЫКЛ — тишина на 4A2"); }
    int m = server.arg("m").toInt();
    if (m == 0 || m == 0x40 || m == 0x80) {
      bgMode = (uint8_t)m;
      logWrite(String("[Блок-1] фон -> ") + hex8(bgMode) +
               (bgOn ? "" : " — Блок-1 НЕ активен, кадры не пойдут"));
    }
    server.send(200, "text/plain", "ok");
  });

  // П56 (v16): /p теперь умеет и одиночный импульс (как было), и УДЕРЖАНИЕ.
  //  Без аргумента st — одиночный импульс (старое поведение, кнопки не тронуты).
  //  st=1 — кнопка удерживается на странице: код уходит КАЖДЫЙ кадр маяка.
  //  st=0 — отпущена: поток прекращается, б1 возвращается к 0x20.
  //  Отпускание без нажатия и дубль pointerup отбрасываются (как П13 в Блоке-3).
  server.on("/p", []() {
    int c = server.arg("c").toInt();
    if (c == BTN_RESUP || c == BTN_RESDN || c == BTN_CANCEL || c == BTN_Q1) {
      String nm = c == BTN_RESUP ? "RES+ (0x61)" : c == BTN_RESDN ? "RES- (0x62)" :
                  c == BTN_CANCEL ? "CANCEL (0x64)" : "?1 (0x68)";
      if (server.hasArg("st")) {
        int st = server.arg("st").toInt();
        if (st == 1) {
          if (b1Held != (uint8_t)c) {
            if (!bgOn) {
              logWrite(String("[Блок-1] УДЕРЖАНИЕ ") + nm +
                       " — Блок-1 НЕ активен, кадры не пойдут");
            } else {
              b1Held = (uint8_t)c;
              logWrite(String("[Блок-1] УДЕРЖАНИЕ ") + nm +
                       " — код уйдёт КАЖДЫЙ кадр маяка (" + String(beacon_period) + " мс)");
            }
          }
        } else {
          if (b1Held == (uint8_t)c) {
            b1Held = 0;
            logWrite(String("[Блок-1] УДЕРЖАНИЕ ") + nm +
                     " окончено — б1 снова 0x20");
          } // иначе: дубль pointerup или отпускание без нажатия — молча игнор
        }
      } else {
        pulseOne = (uint8_t)c;   // уйдёт в ближайший кадр 4A2
        logWrite(String("[Блок-1] кнопка импульс ") + nm +
                 ((!bgOn || eng_gate || pn_gate) ? " — НЕ уйдёт: активен другой блок или Блок-1 ВЫКЛ" : ""));
      }
    }
    server.send(200, "text/plain", "ok");
  });

  server.on("/log", []() {
    String a = server.arg("act");
    if (a == "start") {
      if (fsFull) { logWrite("ЛОГ: место кончилось — сначала ОЧИСТИТЬ журнал"); }
      else if (!logging) {
        logFile = LittleFS.open("/log.txt", FILE_APPEND);
        logging = true;
        logWrite("ЛОГ: СТАРТ (ручной — автостарт уже включил запись, П53)");
      }
    } else if (a == "stop") {
      if (logFile) logFile.close();
      logging = false;
      logWrite("ЛОГ: СТОП (ручной — после подачи питания запись вернётся, П53)");
    } else if (a == "clear") {
      // П54 (v16): чистим и файл, и кольцевой буфер — и сразу продолжаем писать
      if (logFile) logFile.close();
      LittleFS.remove("/log.txt");
      ringHead = 0; ringCount = 0;
      fsFull = false;
      logFile = LittleFS.open("/log.txt", FILE_APPEND);
      logging = true;   // очистка НЕ останавливает запись (П53: лог живёт с питанием)
      logWrite("ЛОГ: ОЧИЩЕН (журнал + /log.txt), запись продолжается");
    }
    server.send(200, "text/plain", "ok");
  });

  server.on("/log/download", []() {
    if (LittleFS.exists("/log.txt")) {
      if (logFile) logFile.flush();   // П55 (v16): свежий срез на диске — скачиваем на ходу
      File f = LittleFS.open("/log.txt", FILE_READ);
      server.streamFile(f, "text/plain; charset=utf-8");
      f.close();
    } else {
      // П52 (v15): тот же reserve, что и в /logtail
      String out;
      size_t est = 0;
      for (int i = 0; i < ringCount; i++)
        est += ring[(ringHead - ringCount + i + RING_LINES) % RING_LINES].length() + 1;
      out.reserve(est + 16);
      for (int i = 0; i < ringCount; i++)
        out += ring[(ringHead - ringCount + i + RING_LINES) % RING_LINES] + "\n";
      server.send(200, "text/plain", out);
    }
  });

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
        // адаптация v4.0: останавливаем запись лога, чтобы не мешать прошивке
        if (logFile) logFile.close();
        logging = false;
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
        logWrite("OTA: старт прошивки, файл " + fn);
      } else if (up.status == UPLOAD_FILE_WRITE) {
        if (Update.isRunning() && !otaMsg[0])
          if (Update.write(up.buf, up.currentSize) != up.currentSize)
            snprintf(otaMsg, sizeof(otaMsg), "ОТКАЗ при записи: %s (код %d)", otaErrText(Update.getError()), Update.getError());
      } else if (up.status == UPLOAD_FILE_END) {
        if (Update.isRunning() && !otaMsg[0]) {
          if (Update.end(true)) {
            otaDone = true;
            logWrite("OTA: успешно, перезагрузка");
          } else {
            snprintf(otaMsg, sizeof(otaMsg), "ОТКАЗ: %s (код %d)", otaErrText(Update.getError()), Update.getError());
          }
        }
      }
    });

  server.begin();
}

// ------------------------- SETUP -------------------------------------
void setup() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);

  if (!LittleFS.begin(true)) bootErr = "LittleFS не поднялся";

  // П53 (v16): автостарт лога по питанию — лог живёт с момента включения платы.
  // Кнопки «Старт лога»/«Стоп лога» остаются как ручная пере-контроль.
  if (bootErr == "") {
    logFile = LittleFS.open("/log.txt", FILE_APPEND);
    logging = true;
  }

  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
      twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
      twai_filter_config_t flt = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &flt) != ESP_OK) bootErr = "CAN-модуль не установлен";
  else if (twai_start() != ESP_OK) bootErr = "CAN-модуль не запущен";
  webInit();

  logWrite("v16: плата поднялась, TX=16 RX=17. Лог пишет АВТОМАТИЧЕСКИ по питанию (П53).");
  logWrite("v16: П54 — «Очистить» чистит журнал и log.txt, запись продолжается.");
  logWrite("v16: П55 — «Скачать log.txt» работает на ходу, без остановки записи.");
  logWrite("v16: П56 — Блок-1: RES+/RES- С УДЕРЖАНИЕМ (по образцу Блока-3); старые кнопки не тронуты.");
  logWrite("v12: лампы 35D: 0x10 тормоз; биты 6-7 б4 — рукопожатие, не лампы (П37).");
  logWrite("v13: СКОРОСТЬ из журнала убрана (П41) — вернём после калибровки по дампу.");
  logWrite("v14: П43 — лампы CC/SL возвращены на биты 6-7 б4 (0x40/0x80), откат П42.");
  // П53 (v16): автозапуск лога РАЗРЕШЁН по требованию пользователя —
  // пункт 5 ЖЕЛЕЗОБЕТОНА изменён. Тесты по-прежнему стартуют кнопками панели.
}

// ------------------------- LOOP --------------------------------------
void loop() {
  server.handleClient();

  if (otaRebootAt && millis() > otaRebootAt) { delay(200); ESP.restart(); }  // OTA из v2.1, 1:1


  twai_message_t rx;
  while (twai_receive(&rx, 0) == ESP_OK) onRx(rx);

  // П8 (v6.1): потеря связи 35D — гасим лампы один раз, лампы «застывают» не должны
  if (have35D && !lost35D && millis() - last35Dms > 2000) {
    lost35D = true;
    clearAllLamps();
    logWrite("35D: НЕТ СВЯЗИ >2 с — лампы А/Б и старая раскладка погашены");
  }

  // П6 (v6.1): мониторинг шины раз в 1 с
  if (millis() - lastBusChk >= 1000) {
    lastBusChk = millis();
    twai_status_info_t st;
    if (twai_get_status_info(&st) == ESP_OK) {
      if (st.state == TWAI_STATE_BUS_OFF && !busBad) {
        busBad = true;
        logWrite("ШИНА: ОШИБКА (bus-off) — запуск восстановления");
        twai_initiate_recovery();
      } else if (st.state == TWAI_STATE_STOPPED && busBad) {
        // recovery завершён: контроллер в STOPPED — перезапускаем
        twai_start();
      } else if (st.state == TWAI_STATE_RUNNING && busBad) {
        busBad = false;
        logWrite("ШИНА: восстановлена");
      }
    }
  }

  if (millis() - lastTxMs >= beacon_period) {  // ПАТЧ v5.4 (П7): единый маяк
    lastTxMs = millis();
    if (eng_gate)      engTick();       // П1 (v5.1): Блок-2 движок в приоритете
    else if (pn_gate)  pnSend();        // П6: Блок-3 панель (дамп-модель)
    else if (bgOn)     sendFrame4A2();  // Блок-1 фон v4.0 (П1 v6: стартует ВЫКЛ)
    // П56 (v16): при активном Блоке-1 удержание RES+/RES- шлёт код
    // каждый кадр маяка — см. sendFrame4A2 (b1Held).
    // else: все блоки выключены — тишина на 4A2
  }
}
