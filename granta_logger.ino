// ============================================================
// CAN-логгер Лада Гранта (М74CAN): ESP32-S3 + Wi-Fi + TWAI 500 кбит/с
//
// ВЕРСИЯ 31.9.2 - исправления по проверке:
//   * HC_OK/EMPTY/NACK/TIMEOUT/WAIT -> HC_STATE_*: короткие константы не существовали,
//     повторная ошибка компиляции (Arduino, строки 1063-1222);
//   * HC_NONE -> HC_STATE_NONE: константа не существовала, скетч не компилился;
//   * mmcPublishEvent вызывалась с кодом кнопки (0x01..0x20) вместо события
//     0xFA1..0xFA6 - пакет DLL никогда не отправлялся; добавлен маппинг
//     mmcCodeToEvent (порядок кода2Ev совпадает с FA1..FA6);
//   * шлюз MMC: ретрай сбрасывал общий счётчик, таймаут 1000 мс был
//     недостижим; теперь mmcGwStart (старт) и mmcGwT (последний ретрай);
//   * снятие шлюза по любому принятому кадру - теперь реально работает;
//   * mmcBuildPacket: динамический байт 11 пишется только в шаблон 0x42,
//     иначе портилась сумма и CRC пакетов E0 (A-ON: FD81 вместо FC82);
//   * hcSendRequest: hcRaw очищается перед запросом;
//   * версия в баннере и на страницах: 31.9.2.
//
// ВЕРСИЯ 31.9 - ПАКЕТ ПРОТОКОЛА mmc_can.dll вживлён в панель MMC:
//   * сборка 16-байтового пакета по формуле CRC 0x10000-сумма (GetCruiseSpeed);
//   * восемь шаблонов (E0-параметры 0A/0D/42, статусы E1/E3/E5);
//   * шлюз "один запрос", повтор 300 мс, снятие по ответу или 1000 мс;
//   * события кнопок 0xFA1..0xFA6 (профили 800/40..400/120 из инициализатора);
//   * поля pkt/crc/gw в /mmcstate и строка пакета на странице /mmc;
//   * старый кадр 4A2 и новая пачка шлются вместе (сверка с логом).
//
// ВЕРСИЯ 31.8 - ОКНО КРУИЗА MMC отдельной вкладкой:
//   * страница /mmc (кнопка на главной перед Чёрным ящиком, как у Прошивки):
//     панель ММС один в один - индикатор состояния, ▲+, OFF/CC/SL, ▼-,
//     индикатор установленной скорости, DEMO с окном активации;
//   * состояние живое из шины: лампы/тормоз из 0x35D, скорость из 0x1F9;
//     кнопки шлются через ОБЩУЮ с /cc логику (пачка повторов + полный
//     MMC-кадр с единым счётчиком), автопереход в tx;
//   * карта кнопок: OFF->CC = 01, CC->SL = 02, SL->OFF = 04; первый
//     +/- = 08 (SET-кандидат на текущей скорости), дальше 10/20 (+/-5);
//   * установленная скорость - ОЦЕНКА (ЭБУ её значение в CAN не отдаёт):
//     после SET берётся текущая скорость из 0x1F9, дальше шаг +/-5;
//     хранится в mmcSetSpeed (правка через /mmcset), тормоз сбрасывает;
//   * DEMO открывает окно активации (лист 2): HardCode живой из /hcstate,
//     клавиатура рабочая, проверку ключа выполняет mmc_can.dll - не здесь;
//   * JSON /mmcstate (лампы, тормоз, скорость, режим, последний код, hex,
//     счётчик, поток, реакция) + /live дополнен полями req/set.
//
// ВЕРСИЯ 31.7 - ЧЁРНЫЙ ЯЩИК (UDS 22 00 90) отдельной страницей:
//   * страница /hc открывается в ОТДЕЛЬНОЙ ВКЛАДКЕ (кнопка на главной,
//     как у Прошивки /ota): крупный HardCode, цветной статус, строка
//     TX/RX, кнопка "ЗАПРОСИТЬ СЕЙЧАС";
//   * UDS-модуль: запрос 7E0 [03 22 00 90 ..], ответ 7E8, ISO-TP
//     (SF / FF+FC+CF), таймаут 2000 мс, период 3000 мс;
//   * авто-опрос идёт только пока открыта страница /hc (10 с после
//     последнего /hcstate) - на шину в фоне не давит;
//   * статусы: активирован (зелёный) / не активирован - яяяяяя (FF*6,
//     жёлтый) / не поддерживается (7F 22, красный) / нет ответа (красный);
//   * поля hc/hct добавлены в /live (RealDash не тронут).

// ВЕРСИЯ 31.3 - защита потока и единый счётчик:
//   * СТАРТ ПОТОКА и команда stream on сами переводят CAN в tx
//     (раньше поток "шёл" на странице и молчал на шине);
//   * автовозврат в rx через 20 с тишины не срабатывает, пока идёт поток;
//   * кнопки панели дублируются полным MMC-кадром (mmcSendButton) с ЕДИНЫМ
//     счётчиком mmcCnt - счётчик в 0x4A2 больше не скачет назад;
//   * состояние потока пишется в SPIFFS (/stream.cfg) и переживает
//     перезагрузку.
//   * на страницу возвращена секция КРУИЗ-МОДУЛЬ (MMC) как в мокапе:
//     кнопки 01/02/04/08/10/20, живая строка TX 4A2 и строка статуса
//     (счётчик / state / период / TX / поток); период в секции общий с Периодом отправки;
//
// ВЕРСИЯ 31 - панель по текущим знаниям, период по умолчанию 700 мс:
//   * МОДУЛЬ КРУИЗА (MMC) вверху файла: calcCrc (XOR-контроль по дизасму),
//     mmcBuildFrame (полный кадр [d0 кнопка][d1 = cnt<<4|state][d2 = XOR][нули]),
//     НЕПРЕРЫВНЫЙ ПОТОК 0x4A2 с единым периодом - кнопка СТОП/СТАРТ ПОТОКА
//     на странице (/stream?on=), счётчик mmcCnt, state mmcState;
//   * ЕДИНЫЙ ПЕРИОД ОТПРАВКИ: дефолт 700 мс; на странице -
//     только свободное поле ввода (20..100000 мс) и СОХРАНИТЬ;
//     никаких пресетов и никакой визуализации в виде руля;
//   * ПАНЕЛЬ КРУИЗА приведена к тому, что мы уже знаем:
//     01 = CC ON и 02 = SL ON - подтверждённые кнопки;
//     04 = СБРОС; 08/10/20 - неопознанные кандидаты SET (пометка ?);
//     приборочные коды 81..86 (бит 7 = нажато) не тронуты;
//   * DLC везде 8 - фиксировано; раскладка кадра по дизасму ЭБУ:
//     [d0 кнопка][d1 = (счётчик<<4)|state][d2 = XOR], хвост 00;
//     рабочий экспериментальный формат пачек "4A2 00 XX" не менялся;
//   * остальное (лог, триггер, RealDash, OTA) не тронуто.
//
// ВЕРСИЯ 30 - страница приведена к утверждённому мокапу (эталон, вид 1:1):
//   * секции главной страницы ровно как в мокапе: Период отправки,
//     Живой монитор, Панель круиза, Запись, Режим CAN, Прошивка;
//   * ЕДИНЫЙ ПЕРИОД ОТПРАВКИ: поле на странице (20..100000 мс),
//     сохраняется в SPIFFS (/period.cfg) и читается оттуда при старте;
//   * кнопки панели шлются ПАЧКАМИ с этим периодом: первый кадр сразу,
//     повторы каждые sendPeriod мс, пока ЭБУ не отреагирует, пока не
//     истечёт таймаут ожидания (5 с) или не наберётся предохранитель
//     в 20 кадров на пачку;
//   * со страницы убраны: статус-блок, тестовый прогон 4A2, CRC-кадр,
//     ручная посылка (обработчик /sendm удалён совсем). DLC везде 8 -
//     фиксировано, на странице не меняется;
//   * живой монитор как в мокапе: тормоз, 35D байт4, CAN, последняя
//     кнопка, задержка реакции, три лампы (зелёная / жёлтая CC / SL),
//     лента изменений. Оборотов, км/ч и зажигания на странице нет
//     (в JSON /live они остались - RealDash не тронут);
//   * /test (прогон и CRC-кадр) и /st работают по прямому адресу,
//     ссылок на них на странице больше нет;
//   * остальное (лог, триггер, RealDash, OTA) не тронуто.
//
// ВЕРСИЯ 29 - живой монитор реакции ЭБУ + кадр по CRC-контракту:
//   * секция "ЖИВОЙ МОНИТОР" на главной странице: обороты, скорость,
//     тормоз, зажигание, лампы 35D, состояние кнопки круиза и ЛЕНТА
//     ИЗМЕНЕНИЙ байта4 0x35D - обновление 500 мс, реакция видна сразу;
//   * ЗАДЕРЖКА РЕАКЦИИ ЭБУ в мс: от посылки 4A2 до смены байта4 35D;
//   * расшифровка изменившихся битов по карте v24 прямо на странице;
//   * /test?action=crc: кадр 4A2 DLC 4 по контракту pflash_034:
//     {d0=режим<<4, d1=счётчик<<4, d2=0xFF^CRC8(poly 0x1D), d3=0};
//   * весь остальной код (лог, триггер, RealDash, OTA) не тронут.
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
//     0x80 SL);
//     убраны битые комментарии /*...*/ на странице.
//
//   * v24 КРИТИЧНО: лампы байта 4 кадра 35D были сдвинуты на бит.
//     Правильная карта (чекпоинт 29.11 + XML v4): 0x01 зелёная (удержание),
//     0x02 флаг мигания оранжевой, 0x40 жёлтая CC, 0x80 оранжевая SL.
//     В v23 стояло наоборот - в заезде зелёная показалась бы как "ЛИМИТ".
//   * v24 ТРИГГЕРНАЯ ЗАПИСЬ: в /log.txt пишутся ТОЛЬКО окна -1,5/+3 с
//     вокруг событий (реакция ЭБУ, кнопки круиза, посылки, тормоз).
//     Между окнами файл не растёт - полный стек на ходу больше не нужен.
//     Выключатель: кнопка "Триггер" на странице.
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
//   * v20: перед посылкой кнопки круиза (страница) в ленту
//     печатается текущее состояние байта4 0x35D.
//   * Логи больше не теряют кадры: приём кладёт кадры в RAM-буфер, SPIFFS
//     пишет из буфера в loop (метка времени - момент ПРИЁМА, не записи).
//   * В файл идут только ID из белого списка (35D 498 4A2 551 6E2 292 280)
//     и все наши TX.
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
//   v31 - дефолт периода 700 мс; панель по текущим знаниям
//     (01 CC ON, 02 SL ON подтверждены); без пресетов и руля.
//   v30 - страница по утверждённому мокапу; единый период отправки
//     (SPIFFS), пачки кнопок до реакции ЭБУ; ручная посылка удалена.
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
//   1) Веб-страница http://192.168.4.1 (по мокапу v30):
//      - Период отправки: единый период в мс, сохранение в SPIFFS
//      - Живой монитор: тормоз, 35D байт4, CAN, последняя кнопка,
//        задержка реакции, три лампы, лента изменений (обновление 500 мс)
//      - ПАНЕЛЬ КРУИЗА: кнопки 01..80 и приборочные коды 81..86,
//        шлются пачками с единым периодом
//      - запись: Старт / Стоп / Полный стек / Триггер / Очистить /
//        Скачать + лента событий (обновление 2 с) + Очистить ленту
//      - Режим CAN: txmode / rxmode
//      - Прошивка: кнопка -> страница /ota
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
//   4) Ручная инъекция (веб-панель):
//      txmode / rxmode / send <ID> <dlc> [байты] /
//      hold <ID> <dlc> [байты] [мс] / sendstop
//      Защита: занятые ID шлются только со словом force.
//      Диагностические 7E0-7E7 - никогда.
//      КНОПКИ ПАНЕЛИ работают и на ходу - это их смысл.
//
//   5) RealDash 192.168.4.1:35000:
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



// ============================================================
// ============================================================
// v31.9: МОДУЛЬ КРУИЗА (MMC) - старый кадр 0x4A2 + ПАКЕТ ПРОТОКОЛА
// mmc_can.dll (доказанная карта реверса):
//   * пакет 16 байтов: [00 00 00 00][07 Tx][тело 8][CRC_hi CRC_lo]
//   * CRC = 0x10000 - сумма первых 14 байтов (подтверждено GetCruiseSpeed)
//   * шлюз: один запрос за раз (obj+0x64), повтор 300 мс,
//     ожидание ответа 1000 мс
//   * события кнопок: 0xFA1..0xFA6 с профилями из инициализатора dll;
//     привязка код->кнопка - гипотеза, подтверждается логом с машины
//   * 16-байтовый буфер DLL -> шина: два кадра 0x4A2 по 8 байтов
// ============================================================
unsigned long mmcCnt = 0;      // счётчик 0..15 (старший полубайт d1)
uint8_t mmcState = 0x00;       // state (низший полубайт d1), семантика - под лог
bool mmcStreamOn = false;      // непрерывный поток 0x4A2 включён
unsigned long mmcLastTx = 0;   // момент последнего кадра потока
String mmFrameHex = "00 00 00 00 00 00 00 00";  // последний MMC-кадр (для страницы)

// v31.9: пакет нового протокола и шлюз
String mmPktHex = "-", mmCrcHex = "-";
bool mmcGwBusy = false;                  // шлюз: один запрос за раз
unsigned long mmcGwT = 0;                // момент последнего ретрая
unsigned long mmcGwStart = 0;            // v31.9.2: момент старта запроса (таймаут)
const unsigned long MMC_RETRY_MS = 300;  // повтор запроса, мс
const unsigned long MMC_WAIT_MS = 1000;  // ожидание ответа, мс
uint8_t mmcPkt[16];                      // 16-байтовый пакет DLL

// --- восемь шаблонов пакетов (тела из таблицы 1001EA18..1001EAA0) ---
const uint8_t MMC_T_E0_A_ON [8] = {0x05,0x2F,0x00,0x0A,0x06,0xFF,0xAA,0xAA}; // CRC FC82
const uint8_t MMC_T_E0_A_OFF[8] = {0x05,0x2F,0x00,0x0A,0x00,0x00,0xAA,0xAA}; // CRC FD87
const uint8_t MMC_T_E0_D_ON [8] = {0x05,0x2F,0x00,0x0D,0x06,0xFF,0xAA,0xAA}; // CRC FC7F
const uint8_t MMC_T_E0_D_OFF[8] = {0x05,0x2F,0x00,0x0D,0x00,0x00,0xAA,0xAA}; // CRC FD84
const uint8_t MMC_T_E0_42   [8] = {0x05,0x2F,0x00,0x42,0x07,0x00,0xAA,0xAA}; // динам. байт 11
const uint8_t MMC_T_E1      [8] = {0x04,0x14,0xFF,0xFF,0xFF,0xAA,0xAA,0xAA}; // CRC FA05 (v31.9.2: не сходится с формулой - сверить с дампом dll)
const uint8_t MMC_T_E3      [8] = {0x04,0x14,0xFF,0xFF,0xFF,0xAA,0xAA,0xAA}; // CRC FA03 (v31.9.2: не сходится с формулой - сверить с дампом dll)
const uint8_t MMC_T_E5      [8] = {0x04,0x14,0xFF,0xFF,0xFF,0xAA,0xAA,0xAA}; // CRC FA01 (v31.9.2: не сходится с формулой - сверить с дампом dll)

// --- события кнопок и профили тайм-аутов (из инициализатора dll) ---
struct MmcBtn { uint16_t ev; uint16_t r1, r2, r3; const char* name; };
MmcBtn mmcBtns[6] = {
  {0xFA1, 800,   0, 120, "OFF/CC"},   // без автоповтора
  {0xFA2, 800, 160, 120, "CC"},
  {0xFA3, 800,  40, 120, "SL"},       // быстрый шаг - кандидат ACC+/-
  {0xFA4, 800, 280, 120, "RES"},      // средний шаг
  {0xFA5, 380,   0,  40, "SET"},      // отдельный контур
  {0xFA6, 800, 400, 120, "CANCEL"},   // медленный шаг
};
// соответствие кодов кнопок старого кадра событиям FA1..FA6 (гипотеза)
const uint8_t mmcCode2Ev[6] = {0x01, 0x02, 0x04, 0x08, 0x10, 0x20};
void mmcPublishEvent(uint16_t ev);   // v31.9.2: прототип - вызов из mmcSendButton

// v31.9.2: код кнопки старого кадра -> событие 0xFA1..0xFA6 (порядок совпадает)
uint16_t mmcCodeToEvent(uint8_t code) {
  for (int i = 0; i < 6; i++)
    if (mmcCode2Ev[i] == code) return (uint16_t)(0xFA1 + i);
  return 0;
}

// Контрольный байт старого кадра: вклад битов d0 и d1 в XOR (цепочка
// TST/EOR дизасма). Биты 0x08 и 0x04 байта d1 в контроль НЕ входят.
uint8_t calcCrc(uint8_t d0, uint8_t d1) {
  uint8_t crc = 0;
  if (d0 & 0x80) crc ^= 0xC0;
  if (d0 & 0x40) crc ^= 0x60;
  if (d0 & 0x20) crc ^= 0x30;
  if (d0 & 0x10) crc ^= 0x18;
  if (d0 & 0x08) crc ^= 0x0C;
  if (d0 & 0x04) crc ^= 0x06;
  if (d0 & 0x02) crc ^= 0x03;
  if (d0 & 0x01) crc ^= 0x01;
  if (d1 & 0x80) crc ^= 0xC9;
  if (d1 & 0x40) crc ^= 0xEA;
  if (d1 & 0x20) crc ^= 0x75;
  if (d1 & 0x10) crc ^= 0xB4;
  if (d1 & 0x02) crc ^= 0x98;
  if (d1 & 0x01) crc ^= 0x4C;
  return crc;
}

// Полный кадр 0x4A2: [d0 кнопка][d1 = cnt<<4|state][d2 = XOR][нули]
void mmcBuildFrame(uint8_t d0, uint8_t *out) {
  out[0] = d0;
  out[1] = (uint8_t)(((mmcCnt & 0x0F) << 4) | (mmcState & 0x0F));
  out[2] = calcCrc(out[0], out[1]);
  out[3] = out[4] = out[5] = out[6] = out[7] = 0x00;
}

// v31.9: сборка 16-байтового пакета по формуле из GetCruiseSpeed (dll):
// байты 0-3 нули, 4-5 = 07 Tx, тело 8 байтов, CRC = 0x10000 - сумма 14.
void mmcBuildPacket(uint8_t type, const uint8_t body[8], uint8_t dyn) {
  memset(mmcPkt, 0, sizeof(mmcPkt));
  mmcPkt[4] = 0x07; mmcPkt[5] = type;
  memcpy(&mmcPkt[6], body, 8);
  // v31.9.2: динамический байт - только у шаблона 0x42. Без условия портилась
  // сумма пакета: A-ON давал CRC FD81 вместо FC82, остальные E0 - тоже мимо.
  if (body == MMC_T_E0_42) mmcPkt[11] = dyn;
  uint32_t s = 0;
  for (int i = 0; i < 14; i++) s += mmcPkt[i];
  uint32_t c = 0x10000 - s;
  mmcPkt[14] = (uint8_t)((c >> 8) & 0xFF); // CRC_hi
  mmcPkt[15] = (uint8_t)(c & 0xFF);        // CRC_lo
  mmPktHex = "";
  for (int i = 0; i < 16; i++) { if (i) mmPktHex += " "; mmPktHex += hex8(mmcPkt[i]); }
  mmCrcHex = hex8(mmcPkt[14]) + " " + hex8(mmcPkt[15]);
}

// старт/стоп непрерывного потока 0x4A2 (режим CAN включают вызывающие -
// v31.3: mmcStreamApply, см. ниже)
void mmcStreamSet(bool on) {
  if (mmcStreamOn == on) return;
  mmcStreamOn = on;
  mmcLastTx = 0;   // включили - первый кадр сразу
  pushEvent(on ? "Поток 4A2: СТАРТ" : "Поток 4A2: СТОП");
}

// v31.4: кадр MMC одной строкой hex - для живой строки TX 4A2 на странице
String mmcHexStr(const uint8_t *f) {
  String s = "";
  for (int i = 0; i < 8; i++) { if (i) s += " "; s += hex8(f[i]); }
  return s;
}

// ------------------- состояние -------------------
bool logging = false;
bool fullStack = false;           // v22: полный стек - писать ВСЕ кадры
bool minStack = false;            // v24.2: минимальный стек - только 35D/4A2/C80
File logFile;
unsigned long logBytes = 0;

WebServer server(80);
WiFiServer realdashSrv(35000);
WiFiClient rdClient;
unsigned long lastRdSend = 0;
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

// --- v31: единый период отправки (дефолт 700 мс) и пачки кнопок ---
unsigned long sendPeriod = 700;      // единый период, мс (SPIFFS /period.cfg); v31: дефолт 700
bool ccBurst = false;                // идёт пачка повторов кнопки
unsigned long ccBurstLast = 0;       // момент последнего кадра пачки
unsigned long ccBurstCount = 0;      // сколько кадров в текущей пачке
const unsigned long CC_BURST_MAX = 20;   // предохранитель: не больше 20 кадров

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

// --- v19: белый список ID для ФАЙЛА ---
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
void pushEvent(const String &msg) {
  // v24: события открывают окно триггерной записи
  if (msg.startsWith("!!") || msg.startsWith("Тормоз:") ||
      msg.startsWith("Кнопка круиза:") || msg.startsWith("Послано:"))
    triggerRecord();
  String line = String(millis()) + " мс: " + msg;
  events[evPos] = line;
  evPos = (evPos + 1) % EV_MAX;
  if (evCount < EV_MAX) evCount++;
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

// v31.3: полный MMC-кадр 0x4A2 по коду кнопки, единый счётчик с потоком
void mmcSendButton(uint8_t code) {
  if (idBusyOnBus(0x4A2)) {
    pushEvent("MMC-кадр: 4A2 занят на шине - пропущено");
    return;
  }
  if (!txMode) {
    setCanMode(false);
    manualAuto = true;
    pushEvent("Автопереход в tx (MMC-кадр)");
  }
  lastManualSend = millis();
  uint8_t f[8];
  mmcBuildFrame(code, f);
  bool ok = doSendFrame(0x4A2, 8, f);
  if (ok) {
    mmFrameHex = mmcHexStr(f);   // v31.4: живая строка TX 4A2
    uint8_t used = mmcCnt;
    mmcCnt = (mmcCnt + 1) & 0x0F;
    pushEvent(String("MMC-кадр: 4A2 ") + hex8(code) + " " + hex8(f[1]) + " " +
              hex8(f[2]) + " 00 00 00 00 00 (счётчик " + String(used) + ")");
    // v31.9.2: было mmcPublishEvent(code) - код кнопки попадал в default,
    // пакет DLL не отправлялся вовсе. Теперь маппинг через mmcCodeToEvent.
    uint16_t mmcEv = mmcCodeToEvent(code);
    if (mmcEv) mmcPublishEvent(mmcEv);
  } else {
    pushEvent("!!! MMC-кадр не ушёл (шина занята?)");
  }
}

// v31.3: привести режим CAN в соответствие с потоком (для передачи нужен tx)
void mmcStreamApply() {
  if (mmcStreamOn && !txMode) {
    setCanMode(false);
    manualAuto = true;
    pushEvent("Автопереход в tx (поток 4A2)");
  }
}

// ============================================================
// v31.9: отправка пакета DLL, публикация события, планировщик шлюза
// (здесь - после объявления txMode/manualAuto/doSendFrame)
// ============================================================
void mmcSendPacketRaw() {
  if (idBusyOnBus(0x4A2)) { pushEvent("MMC-пакет: 4A2 занят на шине - пропущено"); return; }
  if (!txMode) {
    setCanMode(false);
    manualAuto = true;
    pushEvent("Автопереход в tx (MMC-пакет)");
  }
  lastManualSend = millis();
  uint8_t f1[8], f2[8];
  memcpy(f1, mmcPkt, 8);
  memcpy(f2, mmcPkt + 8, 8);
  bool ok = doSendFrame(0x4A2, 8, f1);
  if (ok) { delayMicroseconds(500); ok = doSendFrame(0x4A2, 8, f2); }
  if (ok) {
    mmcGwBusy = true;
    mmcGwT = millis();
    mmcGwStart = mmcGwT;    // v31.9.2: таймаут считается от старта запроса
    pushEvent("MMC-пакет отправлен: " + mmPktHex);
  } else {
    pushEvent("!!! MMC-пакет не ушёл");
  }
}

// v31.9: событие кнопки (0xFA1..0xFA6) -> пакет по текущей привязке.
// Привязки - заглушки по профилям тайм-аутов; финальную раскладку
// подтверждает лог с машины (кнопка -> кадры 4A2 рядом в ленте).
void mmcPublishEvent(uint16_t ev) {
  for (int i = 0; i < 6; i++) if (mmcBtns[i].ev == ev) {
    pushEvent(String("Событие 0x") + String(ev, HEX) + " (" + mmcBtns[i].name +
              ") " + mmcBtns[i].r1 + "/" + mmcBtns[i].r2 + "/" + mmcBtns[i].r3 + " мс");
    break;
  }
  switch (ev) {
    case 0xFA1: mmcBuildPacket(0xE0, MMC_T_E0_A_ON,  0x00); break; // параметр 0x0A вкл
    case 0xFA2: mmcBuildPacket(0xE0, MMC_T_E0_A_OFF, 0x00); break; // параметр 0x0A выкл
    case 0xFA3: mmcBuildPacket(0xE0, MMC_T_E0_D_ON,  0x00); break; // параметр 0x0D вкл
    case 0xFA4: mmcBuildPacket(0xE0, MMC_T_E0_D_OFF, 0x00); break; // параметр 0x0D выкл
    case 0xFA5: mmcBuildPacket(0xE0, MMC_T_E0_42,    0x07); break; // параметр 0x42
    case 0xFA6: mmcBuildPacket(0xE3, MMC_T_E3,       0x00); break; // статус E3
    default: return;
  }
  mmcSendPacketRaw();
}

// v31.9: шлюз/планировщик: повтор пакета 300 мс, снятие по ответу
// (любой принятый кадр снимает) или по таймауту 1000 мс
void mmcScheduler() {
  if (!mmcGwBusy) return;
  // v31.9.2: таймаут - от старта запроса (mmcGwStart), ретрай - от последнего
  // повтора (mmcGwT). Раньше ретрай сбрасывал общий счётчик, и таймаут 1000 мс
  // был недостижим - пакеты ретраились бесконечно.
  unsigned long dtWait = millis() - mmcGwStart;
  unsigned long dtRetry = millis() - mmcGwT;
  if (dtWait >= MMC_WAIT_MS) {
    mmcGwBusy = false;
    pushEvent("MMC-шлюз: ответа нет, пакет отпущен");
  } else if (dtRetry >= MMC_RETRY_MS) {
    mmcGwT = millis();
    uint8_t f1[8], f2[8];
    memcpy(f1, mmcPkt, 8);
    memcpy(f2, mmcPkt + 8, 8);
    doSendFrame(0x4A2, 8, f1);
    delayMicroseconds(500);
    doSendFrame(0x4A2, 8, f2);
  }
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
// v31.7: ЧЁРНЫЙ ЯЩИК - HardCode из КСУД по UDS 22 00 90
// Протокол из mmc_can.dll: запрос 7E0 [03 22 00 90 ..],
// ответ 7E8 [06 62 00 90 + 6 байт кода]. Пустой ящик читается
// как FF FF FF FF FF FF = "яяяяяя" в CP1251.
// Таймаут ответа 2000 мс, период опроса 3000 мс (пока открыта /hc).
// ============================================================
const uint32_t HC_TX_ID = 0x7E0;
const uint32_t HC_RX_ID = 0x7E8;
const uint32_t HC_TIMEOUT_MS = 2000;
const uint32_t HC_POLL_MS = 3000;

enum { HC_IDLE = 0, HC_WAIT_FF, HC_WAIT_CF };
enum HCState { 
    HC_STATE_NONE = 0, 
    HC_STATE_EMPTY, 
    HC_STATE_OK, 
    HC_STATE_NACK, 
    HC_STATE_TIMEOUT, 
    HC_STATE_WAIT 
};

uint8_t  hcPhase = HC_IDLE;
uint8_t  hcResult = HC_STATE_NONE;   // v31.9.2: было HC_NONE - не компилировалось
uint32_t hcTStart = 0;
uint32_t hcTLastPoll = 0;
uint32_t hcPageSeen = 0;      // когда последний раз запрашивали /hcstate
uint8_t  hcRaw[12] = {0};     // 62 00 90 + 6 байт кода
uint8_t  hcNeed = 0, hcGot = 0;
char     hcText[24] = "??????";
String   hcTxHex = "-", hcRxHex = "-";
unsigned long hcTStamp = 0;

String hcHexBytes(const uint8_t *d, uint8_t n) {
  String s;
  for (uint8_t i = 0; i < n; i++) { if (i) s += " "; s += hex8(d[i]); }
  return s;
}

void hcDecodeText() {
  uint8_t p = 0;
  for (uint8_t i = 0; i < 6; i++) {
    uint8_t b = hcRaw[3 + i];
    if (b >= 0x20 && b <= 0x7E) hcText[p++] = (char)b;
    else if (b == 0xFF) { hcText[p++] = (char)0xD1; hcText[p++] = (char)0x8F; } // я
    else hcText[p++] = '?';
  }
  hcText[p] = 0;
}

void hcFinish() {
  hcPhase = HC_IDLE;
  if (hcRaw[0] != 0x62 || hcRaw[1] != 0x00 || hcRaw[2] != 0x90) {
    hcResult = HC_STATE_NACK; strcpy(hcText, "??????"); return;
  }
  bool allFF = true;
  for (uint8_t i = 0; i < 6; i++) if (hcRaw[3 + i] != 0xFF) { allFF = false; break; }
  if (allFF) { hcResult = HC_STATE_EMPTY; strcpy(hcText, "яяяяяя"); return; }
  hcResult = HC_STATE_OK;
  hcDecodeText();
}

bool hcSendCan(const uint8_t *d) {
  if (idBusyOnBus(HC_TX_ID)) return false;
  if (!txMode) {
    setCanMode(false);
    manualAuto = true;
    pushEvent("Автопереход в tx (UDS-запрос 7E0)");
  }
  bool ok = doSendFrame(HC_TX_ID, 8, d);
  if (ok) hcTxHex = hcHexBytes(d, 8);
  return ok;
}

bool hcSendRequest() {
  static const uint8_t req[8] = {0x03, 0x22, 0x00, 0x90, 0x00, 0x00, 0x00, 0x00};
  memset(hcRaw, 0, sizeof(hcRaw));   // v31.9.2: хвосты прошлого ответа не попадут в декод
  if (!hcSendCan(req)) return false;
  hcPhase = HC_WAIT_FF;
  hcResult = HC_STATE_WAIT;
  hcGot = 0;
  hcTStart = millis();
  return true;
}

void hcRequestNow() {
  hcTLastPoll = millis();
  hcPageSeen = millis();
  hcSendRequest();
}

// приход кадров 0x7E8 из processFrame
void hcOnFrame(const uint8_t *d, uint8_t dlc) {
  if (hcPhase == HC_IDLE || dlc == 0) return;
  hcRxHex = hcHexBytes(d, dlc);
  hcTStamp = millis();
  if (hcPhase == HC_WAIT_FF) {
    uint8_t pci = d[0] & 0xF0;
    if (pci == 0x30) return;                    // FlowControl - не ответ
    if (pci == 0x70) { hcPhase = HC_IDLE; hcResult = HC_STATE_NACK; return; } // 7F 22
    if (pci == 0x10) {                          // FirstFrame
      hcNeed = ((d[0] & 0x0F) << 8) | d[1];
      if (hcNeed > 10) hcNeed = 10;
      uint8_t chunk = (uint8_t)((dlc - 2) < hcNeed ? (dlc - 2) : hcNeed);
      memcpy(hcRaw, d + 2, chunk); hcGot = chunk;
      static const uint8_t fc[8] = {0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
      hcSendCan(fc);
      hcPhase = HC_WAIT_CF; hcTStart = millis();
      return;
    }
    if (pci == 0x00 && (d[0] & 0x0F) >= 3) {    // SingleFrame
      hcNeed = d[0] & 0x0F;
      uint8_t chunk = (uint8_t)((dlc - 1) < hcNeed ? (dlc - 1) : hcNeed);
      if (chunk > 10) chunk = 10;
      memcpy(hcRaw, d + 1, chunk); hcGot = chunk;
      hcFinish();
      return;
    }
  } else if (hcPhase == HC_WAIT_CF) {
    if ((d[0] & 0xF0) != 0x20) return;          // ждем ConsecutiveFrame
    uint8_t idx = hcGot;
    for (uint8_t i = 1; i < dlc && idx < hcNeed && idx < 12; i++) hcRaw[idx++] = d[i];
    hcGot = idx;
    if (hcGot >= hcNeed) hcFinish();
  }
}

// цикл из loop(): таймауты и авто-опрос (только пока открыта /hc)
void hcPoll() {
  bool pageOpen = (millis() - hcPageSeen < 10000);
  if (hcPhase == HC_IDLE) {
    if (pageOpen && millis() - hcTLastPoll >= HC_POLL_MS) {
      hcTLastPoll = millis();
      hcSendRequest();
    }
    return;
  }
  if (millis() - hcTStart > HC_TIMEOUT_MS) {
    hcPhase = HC_IDLE;
    hcResult = HC_STATE_TIMEOUT;
  }
}

String hcStatText() {
  switch (hcResult) {
    case HC_STATE_OK:      return "активирован";
    case HC_STATE_EMPTY:   return "не активирован";
    case HC_STATE_NACK:    return "не поддерживается";
    case HC_STATE_TIMEOUT: return "нет ответа";
    case HC_STATE_WAIT:    return "ожидание ответа...";
    default:         return "-";
  }
}

// страница /hc - как /ota, в отдельной вкладке
void handleHcPage() {
  String p = R"rawliteral(<!DOCTYPE html>
<html lang="ru">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Чёрный ящик - Гранта CAN</title>
<style>
body{font-family:"PT Sans",Arial,sans-serif;margin:0 auto;max-width:560px;
padding:12px 14px 40px;background:#14141a;color:#ddd}
h2{color:#8cf;margin:6px 0 10px}
button{display:inline-block;margin:3px;padding:8px 14px;font-size:15px;
border:0;border-radius:6px;background:#2a6;color:#fff;cursor:pointer}
button:active{transform:translateY(1px)}
.note{font-size:13px;color:#999;margin-top:8px;line-height:1.5}
#code{font-family:monospace;font-size:26px;letter-spacing:2px;background:#1c1c1c;
padding:12px;border-radius:6px;margin:10px 0;text-align:center;color:#fff}
#stat{font-size:17px;font-weight:bold;padding:6px 10px;border-radius:6px;
background:#1c1c1c;text-align:center}
#stat.ok{color:#3c3}#stat.warn{color:#fc0}#stat.err{color:#f55}#stat.wait{color:#8cf}
#line{font-family:monospace;font-size:12px;background:#1c1c1c;padding:8px;
border-radius:6px;margin:10px 0;white-space:pre-wrap;word-break:break-all;color:#bbb}
a{color:#8cf}
</style>
</head>
<body>
<h2>Чёрный ящик (UDS 22 00 90)</h2>
<div id="code">??????</div>
<div id="stat" class="wait">-</div>
<div id="line">TX 7E0 -&#10;RX 7E8 -</div>
<button onclick="now()">ЗАПРОСИТЬ СЕЙЧАС</button>
<div class="note">Запрос 7E0 &#8594; [03 22 00 90], автоопрос каждые 3000 мс,
ответ ждётся 2000 мс.<br>
<b>яяяяяя</b> - код оборудования не записан (чёрный ящик не активирован).<br>
<b>не поддерживается</b> - прошивка КСУД без круизного блока.<br>
<b>нет ответа</b> - ЭБУ молчит: проверить диагностический адрес 7E0/7E8.</div>
<p><a href="/">&lt;- на главную</a></p>
<script>
function upd(){fetch('/hcstate').then(r=>r.json()).then(j=>{
document.getElementById('code').textContent=j.txt;
var st=document.getElementById('stat');st.textContent=j.st;st.className=j.cls;
document.getElementById('line').textContent='TX 7E0 ['+j.tx+']\nRX 7E8 ['+j.rx+'] ('+j.age+' мс назад)';});}
setInterval(upd,500);upd();
function now(){fetch('/hcnow');}
</script>
</body>
</html>)rawliteral";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/html", p);
}

void handleHcState() {
  const char *cls = "wait";
  switch (hcResult) {
    case HC_STATE_OK:      cls = "ok";   break;
    case HC_STATE_EMPTY:   cls = "warn"; break;
    case HC_STATE_NACK:    cls = "err";  break;
    case HC_STATE_TIMEOUT: cls = "err";  break;
    default:         cls = "wait"; break;
  }
  String j = "{\"st\":\"" + hcStatText() + "\",\"cls\":\"" + cls + "\"";
  j += ",\"txt\":\"" + String(hcText) + "\"";
  j += ",\"tx\":\"" + hcTxHex + "\"";
  j += ",\"rx\":\"" + hcRxHex + "\"";
  j += ",\"age\":" + String(millis() - hcTStamp);
  j += "}";
  hcPageSeen = millis();
  server.send(200, "application/json", j);
}

void handleHcNow() {
  hcRequestNow();
  server.send(200, "text/plain; charset=utf-8", "ok");
}

// ============================================================
// v31.8: ОКНО КРУИЗА MMC - страница /mmc в отдельной вкладке
// Панель повторяет окно модуля ММС один в один. Состояние живое:
// лампы/тормоз - из 0x35D, скорость - из 0x1F9. Кнопки шлются через
// общую с /cc логику ccSendCode: пачка повторов + полный MMC-кадр
// mmcSendButton с единым счётчиком, автопереход в tx.
// Установленная скорость - ОЦЕНКА: ЭБУ своё значение в CAN не отдаёт.
// ============================================================
int mmcReqMode = 0;      // 0 нет запроса, 1 = CC, 2 = SL
int mmcSetSpeed = -1;    // установленная скорость (оценка), -1 = нет
bool mmcBrakeReset = false;   // чтобы событие "тормоз сбросил" не спамило

// после посылки кнопки обновляем состояние панели
void mmcButtonUpdate(uint8_t code) {
  switch (code) {
    case 0x01: mmcReqMode = 1; mmcSetSpeed = -1; break;
    case 0x02: if (mmcReqMode == 1) mmcReqMode = 2; mmcSetSpeed = -1; break;
    case 0x04: mmcReqMode = 0; mmcSetSpeed = -1; break;
    case 0x08:
      if (mmcSetSpeed < 0) {
        int v = (int)(speedKmh + 0.5);
        mmcSetSpeed = v;
        pushEvent("MMC: SET-кандидат на " + String(v) + " км/ч (оценка по 0x1F9)");
      }
      break;
    case 0x10:
      if (mmcSetSpeed >= 0) { mmcSetSpeed += 5; if (mmcSetSpeed > 255) mmcSetSpeed = 255; }
      break;
    case 0x20:
      if (mmcSetSpeed >= 0) { mmcSetSpeed -= 5; if (mmcSetSpeed < 0) mmcSetSpeed = 0; }
      break;
  }
}

// v31.8: ОБЩАЯ логика кнопки круиза - используется и /cc, и окном /mmc.
// allowBusy=true - пропустить занятый 4A2 (параметр force у /cc),
// false - как раньше: занятый ID пропускаем с событием.
void ccSendCode(uint8_t byteVal, bool allowBusy) {
  if (idBusyOnBus(0x4A2) && !allowBusy) {
    pushEvent("MMC: 4A2 занят на шине - посылка пропущена");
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
  if (ok) {
    // пачка: первый кадр сразу, повторы в loop() с единым периодом
    ccBurst = true;
    ccBurstLast = millis();
    ccBurstCount = 1;
    pushEvent("Послано: 4A2 00 " + hex8(byteVal) + " (пачка: повтор каждые " +
              String(sendPeriod) + " мс, до реакции или 5 с)");
    mmcSendButton(byteVal);     // полный MMC-кадр с тем же счётчиком
    mmcButtonUpdate(byteVal);   // v31.8: обновить состояние панели MMC
  } else {
    ccBurst = false;
    pushEvent("!!! Кнопка: кадр не ушёл (шина занята?)");
  }
}

// страница /mmc - окно круиза, отдельной вкладкой (как /hc и /ota)
void handleMmcPage() {
  String p = R"rawliteral(<!DOCTYPE html>
<html lang="ru">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Окно круиза (MMC) - Гранта CAN</title>
<style>
body{font-family:"PT Sans",Arial,sans-serif;margin:0 auto;max-width:560px;
padding:12px 14px 40px;background:#14141a;color:#ddd}
h2{color:#8cf;margin:6px 0 10px}
button{display:inline-block;margin:3px;padding:8px 14px;font-size:15px;
border:0;border-radius:6px;background:#2a6;color:#fff;cursor:pointer}
button:active{transform:translateY(1px)}
.note{font-size:13px;color:#999;margin-top:8px;line-height:1.5}
a{color:#8cf}
#panel{width:150px;background:#000;border:2px solid #444;border-radius:8px;
padding:8px;margin:12px auto;transition:opacity .3s}
#panel.min{opacity:.45}
.ptop{display:flex;justify-content:space-between;align-items:center;height:32px}
#ind{width:32px;height:32px;border-radius:4px;background:#000;color:#bbb;
font-size:19px;line-height:32px;text-align:center;cursor:pointer;font-weight:bold}
#ind.g{color:#3c3}#ind.y{color:#fc0}
#ind.stop{color:#f55;font-size:11px}
#exitbtn{width:32px;height:32px;border-radius:4px;background:#000;color:#fff;
font-size:18px;line-height:30px;text-align:center;border:1px solid #444;padding:0}
.pbtn{display:block;width:112px;height:54px;margin:8px auto;border:2px solid #fff;
border-radius:8px;background:#000;color:#fff;font-size:26px;font-weight:bold;
cursor:pointer;padding:0}
.pbtn.dim{color:#bbb}
.pbtn.gr{color:#3c3}
.pbtn span{font-size:15px;vertical-align:middle}
#speed{font-family:monospace;font-size:24px;color:#333;text-align:center;height:32px;line-height:32px}
#speed.on{color:#fff}
#demo{display:block;width:112px;margin:6px auto 0;background:#000;color:#fff;
border:0;font-size:15px;font-weight:bold;letter-spacing:2px;cursor:pointer;padding:6px 0}
#demoWin{width:214px;background:#000;border:2px solid #444;border-radius:8px;
padding:10px;margin:12px auto;display:none}
#demoWin .hc{color:#fff;font-size:19px;font-weight:bold;text-align:center;margin:6px 0}
#demoWin .note{color:#aaa}
.kb{display:grid;grid-template-columns:1fr 1fr 1fr;gap:6px}
.kb button{background:#000;border:2px solid #fff;border-radius:6px;height:42px;
color:#fff;font-size:18px;font-weight:bold;margin:0;padding:0}
#line{font-family:monospace;font-size:12px;background:#1c1c1c;padding:8px;
border-radius:6px;margin:10px 0;white-space:pre-wrap;word-break:break-all;color:#bbb}
</style>
</head>
<body>
<h2>Окно круиза (MMC)</h2>
<div id="panel">
 <div class="ptop">
  <div id="ind" onclick="fold()" title="свернуть/развернуть">?</div>
  <button id="exitbtn" onclick="fold()">⇥</button>
 </div>
 <button class="pbtn" id="bUp" onclick="send('up')"><span>▲+</span></button>
 <button class="pbtn dim" id="bMode" onclick="send('mode')">OFF</button>
 <button class="pbtn" id="bDown" onclick="send('down')"><span>▼−</span></button>
 <div id="speed">--</div>
 <button id="demo" onclick="toggleDemo()">DEMO</button>
</div>
<div id="demoWin">
 <div class="hc" id="dHc">HardCode:------</div>
 <div class="hc" id="dKey">Key:0</div>
 <div class="kb">
  <button onclick="key('1')">1</button><button onclick="key('2')">2</button><button onclick="key('3')">3</button>
  <button onclick="key('4')">4</button><button onclick="key('5')">5</button><button onclick="key('6')">6</button>
  <button onclick="key('7')">7</button><button onclick="key('8')">8</button><button onclick="key('9')">9</button>
  <button onclick="key('bk')">←</button><button onclick="key('0')">0</button><button onclick="key('ok')">↵</button>
 </div>
 <div class="note">Проверку ключа выполняет mmc_can.dll, а не логгер - код
 здесь только вводится.</div>
</div>
<div id="line">ждём данные из CAN...</div>
<div class="note"><b>Индикатор:</b> ? - нет данных из CAN-шины; ⏻ - круиз и
ограничитель выключены; STOP - педаль тормоза; жёлтый/зелёный CC - круиз
вкл/активен; жёлтый/зелёный SL - ограничитель вкл/активен.<br>
<b>Кнопка режима:</b> OFF -&gt; CC -&gt; SL -&gt; OFF (кадры 01 / 02 / 04).<br>
<b>+/-:</b> первый клик - SET-кандидат 08 (активация на текущей скорости),
дальше 10 / 20 (+/-5 км/ч).<br>
Установленная скорость - <b>оценка</b> (ЭБУ её значение в CAN не отдаёт,
правка - /mmcset?v=). Бит активного ограничителя в 35D не подтверждён.</div>
<p><a href="/">&lt;- на главную</a></p>
<script>
var demoOpen=false,keyBuf='';
function send(k){fetch('/mmcbtn?k='+k).then(function(r){return r.text()}).then(function(t){upd();});}
function fold(){document.getElementById('panel').classList.toggle('min');}
function toggleDemo(){
 demoOpen=!demoOpen;
 document.getElementById('demoWin').style.display=demoOpen?'block':'none';
 upd();
}
function key(c){
 if(c=='bk'){keyBuf=keyBuf.slice(0,-1);}
 else if(c=='ok'){/* ввод - валидацию ключа делает mmc_can.dll */}
 else if(keyBuf.length<6){keyBuf+=c;}
 document.getElementById('dKey').textContent='Key:'+(keyBuf||'0');
}
function upd(){
 fetch('/mmcstate').then(function(r){return r.json()}).then(function(j){
  var ind=document.getElementById('ind');
  if(!j.seen){ind.textContent='?';ind.className='';}
  else if(j.brake){ind.textContent='STOP';ind.className='stop';}
  else if(j.green||j.lamp){ind.textContent='CC';ind.className=j.green?'g':'y';}
  else if(j.lim){ind.textContent='SL';ind.className='y';}
  else{ind.textContent='⏻';ind.className='';}
  var bm=document.getElementById('bMode');
  var ccOn=(j.lamp||j.green),slOn=j.lim;
  bm.textContent=ccOn?'CC':(slOn?'SL':'OFF');
  bm.className='pbtn '+(ccOn?'gr':(slOn?'gr':'dim'));
  var sp=document.getElementById('speed');
  sp.textContent=(j.set>=0)?String(j.set):'--';
  sp.className=(j.set>=0)?'on':'';
  var t='скорость авто: '+j.spd+' км/ч\n';
  if(!j.seen)t+='нет данных из CAN-шины (35D не приходил)\n';
  if(j.brake)t+='педаль тормоза: НАЖАТА\n';
  t+=(j.set>=0)?('установлено '+j.set+' км/ч (оценка)'):'установленная скорость: нет';
  t+='\nкнопка: 4A2 00 '+j.last+'  TX: '+j.fhex;
  t+='\nпакет MMC: '+j.pkt+'  CRC: '+j.crc+'  шлюз: '+(j.gw?'занят':'свободен');
  t+='\nсчётчик: '+j.cnt+'  CAN: '+(j.tx?'tx':'rx')+'  поток: '+(j.stream?'идёт':'остановлен');
  if(j.react)t+='\n!! ЭБУ ОТРЕАГИРОВАЛ на 4A2 00 '+j.last+' маска 0x'+j.mask+' задержка '+j.lat+' мс';
  else if(j.wait)t+='\nжду реакцию на 4A2 00 '+j.last+' ...';
  document.getElementById('line').textContent=t;
  if(demoOpen){
   fetch('/hcstate').then(function(r){return r.json()})
    .then(function(h){document.getElementById('dHc').textContent='HardCode:'+h.txt;});
  }
 }).catch(function(e){});
}
setInterval(upd,500);upd();
</script>
</body>
</html>)rawliteral";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/html", p);
}

void handleMmcState() {
  String j = "{\"seen\":" + String(seen35Db4 ? 1 : 0);
  j += ",\"brake\":" + String(brakeOn ? 1 : 0);
  j += ",\"spd\":" + String(speedKmh, 1);
  j += ",\"green\":" + String(cruiseGreen ? 1 : 0);
  j += ",\"lamp\":" + String(cruiseLamp ? 1 : 0);
  j += ",\"lim\":" + String(limiterLamp ? 1 : 0);
  j += ",\"req\":" + String(mmcReqMode);
  j += ",\"set\":" + String(mmcSetSpeed);
  j += ",\"last\":\"" + hex8(ccLastByte) + "\"";
  j += ",\"fhex\":\"" + mmFrameHex + "\"";
  j += ",\"pkt\":\"" + mmPktHex + "\"";   // v31.9: 16-байтовый пакет
  j += ",\"crc\":\"" + mmCrcHex + "\"";   // v31.9: контрольная пара
  j += ",\"gw\":" + String(mmcGwBusy ? 1 : 0);  // v31.9: шлюз занят/свободен
  j += ",\"cnt\":" + String(mmcCnt);
  j += ",\"tx\":" + String(txMode ? 1 : 0);
  j += ",\"stream\":" + String(mmcStreamOn ? 1 : 0);
  j += ",\"wait\":" + String(ccWaiting ? 1 : 0);
  j += ",\"react\":" + String(ccReaction ? 1 : 0);
  j += ",\"mask\":\"" + hex8(ccMask) + "\"";
  j += ",\"lat\":" + String(ccReactMs);
  j += ",\"hc\":\"" + hcStatText() + "\"";
  j += ",\"hct\":\"" + String(hcText) + "\"";
  j += "}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", j);
}

// v31.8: кнопки окна круиза - режим и +/- через общую логику /cc
void handleMmcBtn() {
  String k = server.arg("k");
  uint8_t code;
  if (k == "mode") {
    if (mmcReqMode == 0) code = 0x01;        // OFF -> CC (запрос на включение)
    else if (mmcReqMode == 1) code = 0x02;   // CC -> SL (запрос ограничителя)
    else code = 0x04;                        // SL -> OFF (сброс)
  } else if (k == "up") {
    code = (mmcSetSpeed < 0) ? 0x08 : 0x10;  // первый +/-: SET-кандидат
  } else if (k == "down") {
    code = (mmcSetSpeed < 0) ? 0x08 : 0x20;
  } else {
    server.send(400, "text/plain; charset=utf-8", "кнопка: k=up|down|mode");
    return;
  }
  ccSendCode(code, false);
  server.send(200, "text/plain; charset=utf-8", "ok");
}

// v31.8: ручная правка установленной скорости (калибровка оценки)
void handleMmcSet() {
  long v = server.arg("v").toInt();
  if (v >= 0 && v <= 255) {
    mmcSetSpeed = (int)v;
    pushEvent("MMC: установленная скорость вручную: " + String(v) + " км/ч");
  }
  server.send(200, "text/plain; charset=utf-8", "ok");
}

// ============================================================
// Разбор кадров
// ============================================================
void processFrame(twai_message_t *m) {
  framesTotal++;
  // v31.9.2: любой принятый кадр снимает шлюз MMC (было только по таймауту)
  if (mmcGwBusy) { mmcGwBusy = false; pushEvent("MMC-шлюз: снят по принятому кадру"); }
  registerSeen(m->identifier);
  uint8_t dlc = m->data_length_code;
  // v31.7: ответ чёрного ящика
  if (m->identifier == HC_RX_ID) hcOnFrame(m->data, dlc);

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
    // v31.8: тормоз сбрасывает окно круиза MMC (один раз за нажатие)
    if (nb && !mmcBrakeReset) {
      mmcBrakeReset = true;
      if (mmcReqMode || mmcSetSpeed >= 0) {
        mmcReqMode = 0; mmcSetSpeed = -1;
        pushEvent("MMC: тормоз сбросил окно круиза");
      }
    } else if (!nb) {
      mmcBrakeReset = false;
    }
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
<html lang="ru">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Гранта CAN v31.9.2</title>
<style>
body{font-family:"PT Sans",Arial,sans-serif;margin:0 auto;max-width:560px;
padding:12px 14px 40px;background:#14141a;color:#ddd}
h2{color:#8cf;margin:6px 0 10px}
h3{color:#8cf;margin:18px 0 6px;font-size:17px}
button,.btn{display:inline-block;margin:3px;padding:8px 14px;font-size:15px;
border:0;border-radius:6px;background:#2a6;color:#fff;text-decoration:none;cursor:pointer}
button:active{transform:translateY(1px)}
.b2{background:#555}.b3{background:#a62}
button.sent{outline:3px solid #fd0}
#ev{white-space:pre-wrap;background:#1c1c1c;padding:8px;border-radius:6px;max-height:200px;overflow-y:auto;font-size:13px}
input{background:#222;color:#eee;border:1px solid #555;padding:6px;margin:2px;
width:90px;border-radius:4px;font-size:15px}
.note{font-size:13px;color:#999;margin:4px 0}
.mono{font-family:monospace}
.lamp{display:inline-block;margin:2px;padding:4px 10px;border-radius:5px;
background:#333;color:#777;font-size:13px}
.lamp.on{color:#fff}
.lamp.g.on{background:#2a2}.lamp.y.on{background:#a80}.lamp.o.on{background:#a52}
.live{background:#1c1c1c;padding:10px;border-radius:6px}
.lval{color:#ffd97a;font-weight:bold}
#lv_banner{margin-top:6px;min-height:18px;font-size:14px}
#lv_banner.react{color:#6f6}#lv_banner.wait{color:#fd6}
#lv_hist{margin-top:6px;font-size:13px;color:#aaa;max-height:120px;overflow-y:auto}
</style>
</head>
<body>
<h2>Гранта CAN v31.9.2 - круиз + MMC</h2>

<h3>Круиз-модуль (MMC)</h3>
<form onsubmit="saveP('period2');return false">
период, мс: <input id="period2" value="700" size="6" maxlength="6">
<button class="b2">СОХРАНИТЬ</button>
<button id="sbtn2" class="b2" data-on="0" onclick="toggleStream(this)">СТАРТ ПОТОКА</button>
</form>
<div class="note">Циклический кадр 0x4A2 шлётся с этим периодом (СТОП ПОТОКА ставит его на паузу),
нажатие кнопки - сразу, даже на паузе. Раскладка по дизасму: d0 = код кнопки,
d1 = (счётчик&lt;&lt;4)|state, d2 = XOR, DLC 8.</div>
<div>
<button onclick="cc(this,'01')">01 CC ON</button>
<button onclick="cc(this,'02')">02 SL ON</button>
<button onclick="cc(this,'04')">04 СБРОС</button>
<button class="b2" onclick="cc(this,'08')">08 ?</button>
<button class="b2" onclick="cc(this,'10')">10 ?</button>
<button class="b2" onclick="cc(this,'20')">20 ?</button>
</div>
<div id="mmctx" style="font-family:monospace;background:#1c1c1c;padding:6px;border-radius:6px;margin:6px 0">TX 4A2 [00 00 00 00 00 00 00 00]</div>
<div id="mmcstat">счётчик: 0 state: 00 период: 700 мс TX: 0 поток: остановлен</div>

<h3>Период отправки</h3>
<form onsubmit="saveP();return false">
период, мс: <input id="period" value="700" size="6" maxlength="6">
<button id="pbtn">СОХРАНИТЬ</button>
<button id="sbtn" class="b2" data-on="0" onclick="toggleStream(this)">СТАРТ ПОТОКА</button>
</form>
<div class="note">Один период на всё, что мы транслируем в машину: кнопки панели
шлются пачками с этим интервалом. По умолчанию 700 мс - впишите своё число
и нажмите СОХРАНИТЬ. DLC везде 8 - фиксировано, в веб-версии не меняется.</div>

<h3>Живой монитор</h3>
<div class="live">
<div>тормоз: <span class="lval" id="lv_brk">--</span></div>
<div style="margin-top:4px">35D байт4: <span class="mono lval" id="lv_b4">--</span>
&nbsp; CAN: <span class="lval" id="lv_tx">rx</span>
&nbsp; последняя кнопка: <span class="mono" id="lv_last">--</span>
&nbsp; задержка реакции: <span class="lval" id="lv_lat">--</span></div>
<div>лампы: <span class="lamp g" id="lp_g">зелёная</span>
<span class="lamp y" id="lp_y">жёлтая CC</span>
<span class="lamp o" id="lp_o">SL</span></div>
<div style="margin-top:4px"><button class="b2" onclick="testLamps()">Тест ламп</button></div>
<div id="lv_banner"></div>
<div id="lv_hist"></div>
</div>

<h3>Панель круиза</h3>
<div>
<button onclick="cc(this,'01')">01 CC ON</button>
<button onclick="cc(this,'02')">02 SL ON</button>
<button onclick="cc(this,'04')">04 СБРОС</button>
<button class="b2" onclick="cc(this,'08')">08 СЕТ?</button>
<button class="b2" onclick="cc(this,'10')">10 СЕТ?</button>
<button class="b2" onclick="cc(this,'20')">20 СЕТ?</button>
<button class="b2" onclick="cc(this,'40')">40 гас</button>
<button class="b2" onclick="cc(this,'80')">80 гас</button>
</div>
<div style="margin-top:4px">
<button onclick="cc(this,'81')">81 К-1</button>
<button onclick="cc(this,'83')">83 К-3</button>
<button onclick="cc(this,'84')">84 К-4</button>
<button onclick="cc(this,'85')">85 К-5</button>
<button onclick="cc(this,'86')">86 К-6</button>
<span class="note"> CC ON (01) и SL ON (02) - подтверждённые кнопки; приборочные
коды (бит 7 = нажато), повтор - с периодом выше</span>
</div>

<h3>Запись</h3>
<div>
<a class="btn" href="/start">Старт</a>
<a class="btn b2" href="/stop">Стоп</a>
<a class="btn b2" href="/fullstack">Полный стек</a>
<a class="btn b2" href="/trig">Триггер</a>
<a class="btn b3" href="/clear">Очистить</a>
<a class="btn b2" href="/raw">Скачать (кадры + лента)</a>
</div>
<div id="ev"></div>
<a class="btn b3" href="/evclear">Очистить ленту</a>

<h3>Режим CAN</h3>
<div><a class="btn" href="/canmode?mode=tx">txmode</a>
<a class="btn" href="/canmode?mode=rx">rxmode</a></div>

<h3>Окно круиза (MMC)</h3>
<div><a class="btn" href="/mmc">Окно круиза (MMC)</a>
<span class="note"> панель модуля ММС: OFF/CC/SL, +/-, живое состояние 35D</span></div>

<h3>Чёрный ящик</h3>
<div><a class="btn" href="/hc">Чёрный ящик (HardCode)</a>
<span class="note"> UDS 22 00 90: активация и код оборудования</span></div>

<h3>Прошивка</h3>
<div><a class="btn" href="/ota">Обновление прошивки</a>
<span class="note"> заливка .bin прямо с телефона/ноутбука по Wi-Fi</span></div>

<script>
var periodSet=false;var periodSet2=false;
function cc(btn,v){
 btn.classList.add('sent');
 setTimeout(function(){btn.classList.remove('sent')},5000);
 document.getElementById('lv_last').textContent=v;
 var bn=document.getElementById('lv_banner');
 bn.className='wait';
 bn.textContent='ЖДУ РЕАКЦИЮ на 4A2 00 '+v+' ...';
 fetch('/cc?b='+v);
}
function saveP(id){
 if(!id)id='period';
 var p=parseInt(document.getElementById(id).value,10);
 if(!(p>=20&&p<=100000)){alert('период: 20..100000 мс');return}
 fetch('/period?p='+p).then(function(){
  document.getElementById('pbtn').classList.add('sent');
  setTimeout(function(){document.getElementById('pbtn').classList.remove('sent')},2000);
 });
}
function upd(){
 fetch('/evdata').then(r=>r.text()).then(t=>{document.getElementById('ev').textContent=t});
}
function lamps(g,y,o){
 document.getElementById('lp_g').className='lamp g'+(g?' on':'');
 document.getElementById('lp_y').className='lamp y'+(y?' on':'');
 document.getElementById('lp_o').className='lamp o'+(o?' on':'');
}
function bitnames(m){
 var r=[];var map={0:'зелёная',1:'МИГ',6:'жёлтая CC',7:'SL'};
 for(var k=7;k>=0;k--){if(m&(1<<k))r.push('b'+k+((k in map)?' ('+map[k]+')':''));}
 return r.join(',')||'-';}
function testLamps(){
 lamps(true,true,true);
 setTimeout(function(){lamps(false,false,false)},2000);}
function liveupd(){
fetch('/live').then(r=>r.json()).then(j=>{
 if(!periodSet){document.getElementById('period').value=j.period;periodSet=true;}
 var sb=document.getElementById('sbtn');
 if(sb){sb.setAttribute('data-on',j.stream?'1':'0');
  sb.textContent=j.stream?'СТОП ПОТОКА':'СТАРТ ПОТОКА';
  sb.className=j.stream?'b3':'b2';}
 var sb2=document.getElementById('sbtn2');
 if(sb2){sb2.setAttribute('data-on',j.stream?'1':'0');
  sb2.textContent=j.stream?'СТОП ПОТОКА':'СТАРТ ПОТОКА';
  sb2.className=j.stream?'b3':'b2';}
 if(!periodSet2){document.getElementById('period2').value=j.period;periodSet2=true;}
 document.getElementById('mmctx').textContent='TX 4A2 ['+j.fhex+']';
 document.getElementById('mmcstat').textContent='счётчик: '+j.cnt+' state: '+j.mst+
  ' период: '+j.period+' мс TX: '+j.txc+' поток: '+(j.stream?'идёт':'остановлен');
 document.getElementById('lv_brk').textContent=j.brake?'НАЖАТ':'нет';
 document.getElementById('lv_b4').textContent=j.seen?('0x'+j.b4):'--';
 document.getElementById('lv_tx').textContent=j.tx?'TX':'rx';
 document.getElementById('lv_last').textContent=j.last;
 document.getElementById('lv_lat').textContent=j.react?(j.lat+' мс'):'--';
 var g=typeof j.green==='undefined'?false:!!j.green,
     y=typeof j.lamp==='undefined'?false:!!j.lamp,
     o=typeof j.lim==='undefined'?false:!!j.lim;
 if(typeof j.b4!=='undefined'){var b4v=parseInt(j.b4,16);
  g=!!(b4v&0x01);y=!!(b4v&0x40);o=!!(b4v&0x80);}
 lamps(g,y,o);
 var bn=document.getElementById('lv_banner');
 if(j.react){bn.className='react';
  bn.textContent='ЭБУ ОТРЕАГИРОВАЛ на 4A2 00 '+j.last+': маска 0x'+j.mask+
  ' ['+bitnames(parseInt(j.mask,16))+'] задержка '+j.lat+' мс';}
 else if(j.wait){bn.className='wait';
  bn.textContent='ЖДУ РЕАКЦИЮ на 4A2 00 '+j.last+' ...';}
 else {bn.className='';bn.textContent='';}
 var h=document.getElementById('lv_hist');
 if(!j.hist.length){h.innerHTML='<div>изменений байта4 35D пока нет</div>';}
 else{var s='';
  for(var i=j.hist.length-1;i>=0;i--){var e=j.hist[i];
   s+='<div>'+e.ms+' мс: 0x'+e.p+' -> 0x'+e.n+
   ' ['+bitnames(parseInt(e.n,16)^parseInt(e.p,16))+']</div>';}
  h.innerHTML=s;}
}).catch(function(e){});}
function toggleStream(el){
 if(!el)el=document.getElementById('sbtn');
 var on=el.getAttribute('data-on')==='1';
 var to=on?'0':'1';
 el.setAttribute('data-on',to);
 el.textContent=to==='1'?'СТОП ПОТОКА':'СТАРТ ПОТОКА';
 el.className=to==='1'?'b3':'b2';
 fetch('/stream?on='+to).then(r=>r.text()).then(t=>liveupd());}
setInterval(upd,2000);setInterval(liveupd,500);
upd();liveupd();
</script>
</body>
</html>)rawliteral";
  server.sendHeader("Cache-Control","no-store");
  server.send(200, "text/html", p);
  }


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
  j += ",\"req\":" + String(mmcReqMode);    // v31.8: режим окна MMC
  j += ",\"set\":" + String(mmcSetSpeed);   // v31.8: установленная (оценка)
  j += ",\"seen\":" + String(seen35Db4 ? 1 : 0);
  j += ",\"b4\":\"" + hex8(last35Db4) + "\"";
  j += ",\"wait\":" + String(ccWaiting ? 1 : 0);
  j += ",\"react\":" + String(ccReaction ? 1 : 0);
  j += ",\"mask\":\"" + hex8(ccMask) + "\"";
  j += ",\"hc\":\"" + hcStatText() + "\"";
  j += ",\"hct\":\"" + String(hcText) + "\"";
  j += ",\"last\":\"" + hex8(ccLastByte) + "\"";
  j += ",\"lat\":" + String(ccReactMs);
  j += ",\"tx\":" + String(txMode ? 1 : 0);
  j += ",\"period\":" + String(sendPeriod);
  j += ",\"stream\":" + String(mmcStreamOn ? 1 : 0);   // v31.2
  j += ",\"cnt\":" + String(mmcCnt);                  // v31.4
  j += ",\"mst\":\"" + hex8(mmcState) + "\"";             // v31.4
  j += ",\"txc\":" + String(txCount);                 // v31.4
  j += ",\"fhex\":\"" + mmFrameHex + "\"";                // v31.4
  j += ",\"hist\":[";
  int start = (histPos - histCount + HIST_MAX) % HIST_MAX;
  for (int i = 0; i < histCount; i++) {
    HistEntry *e = &hist35D[(start + i) % HIST_MAX];
    if (i) j += ",";
    j += "{\"ms\":" + String((unsigned long)e->ms) +
         ",\"p\":\"" + hex8(e->prev) +
         ",\"n\":\"" + hex8(e->now) + "\"}";
  }
  
  j += "]}";
  server.sendHeader("Cache-Control","no-store");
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

// v30: единый период отправки - сохранение в SPIFFS (/period.cfg)
void savePeriodCfg() {
  if (!spiffsOk) return;
  File f = SPIFFS.open("/period.cfg", "w");
  if (f) { f.print(String(sendPeriod)); f.close(); }
}

void loadPeriodCfg() {
  if (!spiffsOk || !SPIFFS.exists("/period.cfg")) return;
  File f = SPIFFS.open("/period.cfg", "r");
  if (!f) return;
  String s2 = f.readString();
  f.close();
  long v = s2.toInt();
  if (v >= 20 && v <= 100000) sendPeriod = (unsigned long)v;
}

// v30: /period?p=NNN - единый период отправки (кнопки и всё наше TX)
void handlePeriod() {
  long v = server.arg("p").toInt();
  if (v < 20 || v > 100000) {
    server.send(200, "text/plain; charset=utf-8", "период: 20..100000 мс");
    pushEvent("Период: вне диапазона 20..100000 мс");
    return;
  }
  sendPeriod = (unsigned long)v;
  savePeriodCfg();
  pushEvent("Период отправки: " + String(sendPeriod) + " мс (сохранён)");
  server.send(200, "text/plain; charset=utf-8", "период сохранён: " +
              String(sendPeriod) + " мс");
}

// v31.3: состояние потока 4A2 переживает перезагрузку (/stream.cfg)
void saveStreamCfg() {
  if (!spiffsOk) return;
  File f = SPIFFS.open("/stream.cfg", "w");
  if (f) { f.print(mmcStreamOn ? "1" : "0"); f.close(); }
}

void loadStreamCfg() {
  if (!spiffsOk || !SPIFFS.exists("/stream.cfg")) return;
  File f = SPIFFS.open("/stream.cfg", "r");
  if (!f) return;
  int v = f.readString().toInt();
  f.close();
  if (v == 1) {
    mmcStreamSet(true);
    mmcStreamApply();   // v31.3: после загрузки поток сразу в tx
  }
}

// v31.2: /stream?on=1|0 - старт/стоп непрерывного потока 0x4A2
void handleStream() {
  String on = server.arg("on");
  if (on == "1") {
    mmcStreamSet(true);
    mmcStreamApply();   // v31.3: поток требует tx
    saveStreamCfg();    // v31.3: переживает перезагрузку
  } else if (on == "0") {
    mmcStreamSet(false);
    saveStreamCfg();
  }
  server.send(200, "text/plain; charset=utf-8",
              mmcStreamOn ? "поток: СТАРТ" : "поток: СТОП");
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
  // v31.8: общая логика с окном /mmc (force=1 сохраняет прежнее поведение /cc)
  ccSendCode(byteVal, force == "1");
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
// Setup / Loop
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("=== CAN-логгер Гранта v31.9.2 (MMC + круиз + чёрный ящик) ===");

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

  loadPeriodCfg();   // v30: единый период отправки читаем из SPIFFS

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
  loadStreamCfg();  // v31.3: восстановить поток 4A2 из SPIFFS (и tx, если надо)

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
  server.on("/period", handlePeriod);
  server.on("/stream", handleStream);   // v31.2: поток 4A2
  server.on("/cc", handleCc);
  server.on("/test", handleTest);
  // v31.7: чёрный ящик - отдельная вкладка
  server.on("/hc", handleHcPage);
  server.on("/hcstate", handleHcState);
  server.on("/hcnow", handleHcNow);
  // v31.8: окно круиза MMC - отдельная вкладка (как /hc и /ota)
  server.on("/mmc", handleMmcPage);
  server.on("/mmcstate", handleMmcState);
  server.on("/mmcbtn", handleMmcBtn);
  server.on("/mmcset", handleMmcSet);
  // v27: веб-обновление прошивки
  server.on("/ota", HTTP_GET, handleOtaPage);
  server.on("/ota", HTTP_POST, handleOtaUpload, otaUploadHandler);
  server.onNotFound([]() { server.send(404, "text/plain; charset=utf-8", "нет такой страницы"); });
  server.begin();

  pushEvent(spiffsOk ? "Модуль загружен: v31.9.2 (MMC-окно + круиз + чёрный ящик), SPIFFS: OK"
                     : "Модуль загружен: v31.9.2 (MMC-окно + круиз + чёрный ящик), !!! SPIFFS НЕ СМОНТИРОВАН");
}

void loop() {
  ArduinoOTA.handle();   // v25.2: OTA-сервер
  server.handleClient();

  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) processFrame(&m);
  drainLogBuffer();
  drainEventQueue();
  drainTrigBuffer(false);       // v24: слив триг-буфера (окна в файл)
  hcPoll();                     // v31.7: опрос чёрного ящика
  mmcScheduler();       // v31.9: шлюз пакета MMC (повтор 300 мс / снятие)

  // hold
  if (holdActive && txMode && millis() - lastHoldSend >= holdInterval) {
    lastHoldSend = millis();
    doSendFrame(holdId, holdDlc, holdData);
  }

  if (ccWaiting && millis() > ccWaitUntil) ccWaiting = false;

  testTick();           // v25.2: конечный автомат тестового прогона

  // автовозврат в приём после 20 с тишины кнопок
  if (manualAuto && txMode && !mmcStreamOn && millis() - lastManualSend > 20000) {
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

  // v30: пачка кнопки круиза - повторы с единым периодом, пока ЭБУ
  // не отреагирует, не истечёт таймаут 5 с или предохранитель в 20 кадров
  if (ccBurst && txMode && !ccReaction && ccBurstCount < CC_BURST_MAX &&
      millis() - ccBurstLast >= sendPeriod && millis() < ccWaitUntil) {
    ccBurstLast = millis();
    ccBurstCount++;
    uint8_t bd[8] = {0x00, ccLastByte, 0, 0, 0, 0, 0, 0};
    doSendFrame(0x4A2, 8, bd);
    mmcSendButton(ccLastByte);   // v31.3: MMC-кадр с тем же счётчиком mmcCnt
  }
  if (ccBurst && (!txMode || ccReaction || millis() >= ccWaitUntil ||
                  ccBurstCount >= CC_BURST_MAX)) {
    ccBurst = false;
    if (!ccReaction)
      pushEvent("Пачка 4A2 00 " + hex8(ccLastByte) + ": остановлена, реакции нет (" +
                String(ccBurstCount) + " кадров)");
  }

  // v31.2: непрерывный поток холостых 4A2 (d0=00) с единым периодом;
  // во время пачки кнопки и hold поток молчит - два отправителя 4A2 не воюют
  if (mmcStreamOn && txMode && !ccBurst && !holdActive &&
      (mmcLastTx == 0 || millis() - mmcLastTx >= sendPeriod)) {
    uint8_t mf[8];
    mmcBuildFrame(0x00, mf);
    if (doSendFrame(0x4A2, 8, mf)) {
      mmFrameHex = mmcHexStr(mf);   // v31.4: живая строка TX 4A2
      mmcCnt = (mmcCnt + 1) & 0x0F;
      mmcLastTx = millis();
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

}
