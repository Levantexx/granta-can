/*
 *  mmc_core 1.7.0-core — Lada Granta FL, круиз-контроль на ESP32-S3 N16R8
 *  ------------------------------------------------------------------
 *  СЛИЯНИЕ: ядро MMC CAN CORE v1.21 (порт mmc_can_cortex.dll) + скетч 1.6.5.
 *  1.7.3: индикация перестроена по инструкции DLL — вместо картинок state_N
 *         лампы; источник ламп только регистр статуса ЭБУ (кадр 7E8 тип 0x42,
 *         байт 2 -> e2d/ad4 — тот же регистр, из которого DLL выбирала
 *         картинку). Состояния: «?» — нет данных из CAN; жёлтый — включен;
 *         зелёный — активен; кнопки CC/SL: белые — запрос, зелёные — включен.
 *  1.7.4: гибрид — лампы по-прежнему только от статуса 0x42, поверх добавлен
 *         РЭ-слой мигания: нажатие CC/SL заводит окно ожидания 5 с; без
 *         подтверждения ЭБУ — жёлтый мигает до статуса «активен», «выключен»
 *         или OFF. Тишина ЭБУ 3 с — возврат индикации в «?».
 *
#define FW_VERSION     "1.7.9-nouds"
 *         с 6-го байта записи 14-байтового формата); hs_ctx расширен 0x80 ->
 *         0x90 (запись 14 байт с 0x7A вылезала за границу буфера); харденинг
 *         RX: кадры с DLC=0/8+ и ID вне 0x100..0x7FF отбрасываются, 30
 *         мусорных подряд -> перезапуск TWAI со строкой в журнале.
 *  1.7.6: error-passive на пустой шине больше не вызывает рестарт драйвера
 *         (на стенде это норма: некому подтверждать наши кадры) — вместо него
 *         заметка в журнале раз в 30 с; рестарт только по bus-off и мусорному
 *         потоку RX. На странице — счётчики RX.
 *  1.7.7/1.7.8: починена компиляция (счётчики объявлены; признак error-passive
 *         вычисляется из счётчиков ошибок twai_status_info_t — поля
 *         error_passive в структуре нет).
 *  1.7.9 (УДС ВЫРЕЗАН): убраны (1) keepalive 7E0 02 10 01 из планировщика,
 *         (2) рукопожатие mmc_handshake_step1, (3) периодический опрос скорости
 *         01 0D. Кнопка MAIN больше не требует открытого сеанса.
 *         Осталось: ядро (FSM кнопки, планировщик, круиз-кадр 0x4A2 раз в 3 с),
 *         кнопки через ядро, веб, журнал, OTA, ПАУЗА, ручной кадр, автотест,
 *         ручной ОПРОС ЭБУ (по кнопке) и разбор ответов — для диагностики.
 *
 *  Роли:
 *   - ЯДРО (разделы ЯДРО-0..ЯДРО-11): логика DLL один в один — шаблоны кадров
 *     из дампа 0x1001E9C8..0x1001EA30, диспетчер кнопочных битов, FSM кнопки
 *     круиза, планировщик (keepalive 7E0 раз в 1 с, круиз-кадр 0x4A2 раз в 3 с),
 *     RX-диспетчер 7E8, рукопожатие. Отклонения от DLL — ровно два, как
 *     зафиксировано заказчиком: лицензия = 1 с первого цикла, демо = 0 всегда.
 *   - СКЕТЧ (транспорт и веб): TWAI на пинах 16/17, AP "cangr", веб-страница,
 *     журнал LittleFS, OTA, разбор UDS-ответов, ручная отправка кадра,
 *     пауза периодики, опрос скорости 01 0D (проверен на реальном ЭБУ).
 *
 *  КНОПКИ ТЕПЕРЬ ИДУТ ЧЕРЕЗ ЯДРО: нажатие на странице -> событие FSM кнопки
 *  круиза (порт FUN_text_100032CC) -> зеркала abc/ad8 -> планировщик кладёт
 *  байт ad8 (c86) в круиз-кадр 0x4A2. Нулевых заглушек CMD_* нет: состояние кнопок уходит
 *  в шину ровно так, как это делала DLL.
 *
 *  Что смотреть на странице для сверки с DLL:
 *   fsmc — состояние FSM кнопки (0 idle / 1 нажата / 2 отпущена);
 *   ad8  — байт состояния кнопок (бит 3 переключается FSM при удержании);
 *   ad4  — статус круиза для кадра 0x4A2;
 *   c86/c87/c88 — байты нагрузки круиз-кадра, c2 — счётчик конвейера;
 *   строки [ЯДРО] cmd=0x4xx — посты командного диспетчера (0x400|N);
 *   строки [FSM] — события FSM (bl 0x10001694).
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <FS.h>
#include <LittleFS.h>
#include <driver/twai.h>

#define FW_VERSION     "1.7.8-at3"
#define AP_SSID        "CanGR"
#define AP_PASS        "granta2026"
#define CAN_TX_PIN     GPIO_NUM_16
#define CAN_RX_PIN     GPIO_NUM_17
#define LOG_PATH       "/mmc_log.txt"
#define LOG_MAX_BYTES  (1400UL * 1024UL)
#define RAM_LOG_LINES  150
#define FLUSH_INTERVAL 1000
#define FLUSH_SIZE     1500
#define RESP_TIMEOUT   3000      // мс ожидания ответа на запрос
#define RETRY_PAUSE    500       // мс паузы после тишины
#define POLL_PERIOD    1000      // мс период опроса скорости 01 0D
#define ADA_HOLD_MS    600       // длительность "удержания" UP/DOWN, мс
#define FSM_TICK_MS    100       // такт авто-повтора FSM при удержании

WebServer server(80);

// ================= СОСТОЯНИЕ СКЕТЧА (объявлено до ядра) =================
struct St {
  bool  sessionOpen = false;
  bool  cruiseMain  = false;
  bool  cruiseSl    = false;
  int   speed    = 0;
  int   setpoint = 0;
  uint8_t lampCc = 0;        // лампа КК: 0 выкл, 1 жёлтый (включен), 3 зелёный (активен)
  uint8_t lampSl  = 0;       // лампа SL: 0 выкл, 1 жёлтый (включен), 2 зелёный (активен)
  bool canSeen = false;      // получен хоть один статус-кадр 0x42 от ЭБУ
  uint32_t ccWinUntil = 0;   // конец окна ожидания активации КК (5 с по РЭ)
  bool     ccBlink    = false; // мигание жёлтым: активация не подтверждена
  uint32_t slWinUntil = 0;   // конец окна ожидания активации SL (5 с по РЭ)
  bool     slBlink    = false; // мигание жёлтым: активация не подтверждена
  uint32_t statusSeenAt = 0; // момент последнего статуса 0x42 (актуальность 3 с)
  bool  recording  = false;
  bool  modeFull   = true;
  uint8_t fsm = 0;
  String e2c = "--";
  String e2d = "0";
  String ad8 = "0x0";
  String idCmd = "1001";
  String lastErr = "";
} st;

enum TxState { TX_IDLE, TX_AWAIT };
TxState txState = TX_IDLE;
uint32_t txNextAt = 0;
uint32_t txDeadline = 0;
uint8_t  waitCount = 0;
bool     pollPending = false;
uint32_t pollAt = 0;
uint32_t txPauseUntil = 0;       // ПАУЗА периодики (кнопка ПАУЗА 20С)
uint32_t adaHoldUntil = 0;       // конец "удержания" UP/DOWN
uint32_t fsmLastTick = 0;

// --- харденинг RX: счётчики качества приёма (v1.7.5..1.7.8) ---
uint32_t rxGarbageTotal = 0;   // всего отброшенных битых кадров
uint32_t rxGarbageRun   = 0;   // битых подряд (порог рестарта = 30)
uint32_t rxValidTotal   = 0;   // всего валидных кадров
uint32_t rxRestartCount = 0;   // перезапусков TWAI
uint32_t lastRxValidAt  = 0;   // момент последнего валидного кадра
uint32_t lastEpNoteAt   = 0;   // момент последней заметки error-passive
bool     rxWasBusOff    = false;

// очередь событий кнопок FSM (порт очереди 0x10001694)
#define FSMQ_LEN 8
uint32_t fsmQ[FSMQ_LEN];
int fsmQHead = 0, fsmQTail = 0;
bool fsmQPush(uint32_t v) {
    int next = (fsmQHead + 1) % FSMQ_LEN;
    if (next == fsmQTail) return false;
    fsmQ[fsmQHead] = v; fsmQHead = next; return true;
}
bool fsmQPop(uint32_t &v) {
    if (fsmQHead == fsmQTail) return false;
    v = fsmQ[fsmQTail]; fsmQTail = (fsmQTail + 1) % FSMQ_LEN; return true;
}

// очередь RX: canTask складывает, хук mmc_rx забирает (единый потребитель)
#define RXQ_LEN 32
struct RxRec { uint32_t id; uint8_t len; uint8_t data[8]; };
RxRec rxQ[RXQ_LEN];
int rxQHead = 0, rxQTail = 0;
bool rxQPush(uint32_t id, uint8_t len, const uint8_t* d) {
    int next = (rxQHead + 1) % RXQ_LEN;
    if (next == rxQTail) return false;
    rxQ[rxQHead].id = id; rxQ[rxQHead].len = len;
    memcpy(rxQ[rxQHead].data, d, len > 8 ? 8 : len);
    rxQHead = next; return true;
}
bool rxQPop(uint32_t &id, uint8_t &len, uint8_t* data) {
    if (rxQHead == rxQTail) return false;
    id = rxQ[rxQTail].id; len = rxQ[rxQTail].len;
    memcpy(data, rxQ[rxQTail].data, 8);
    rxQTail = (rxQTail + 1) % RXQ_LEN; return true;
}

uint32_t recBytes = 0;
String ramLog[RAM_LOG_LINES];
int ramHead = 0, ramCount = 0;
String flushBuf = "";
uint32_t lastFlush = 0;
File logFile;

// форвард-объявления функций скетча (используются ядром и хуками)
void ramLogPush(const String& line);
void fileLogAppend(const String& line);
void logFrame(const char* tag, uint32_t id, const uint8_t* d, uint8_t len);
void logMsg(const String& msg);
bool canSend(uint32_t id, const uint8_t* d, uint8_t len);
String hex8(uint8_t b);
static bool pausedNow() { return (int32_t)(millis() - txPauseUntil) < 0; }
void twaiRestore(const char* reason);
void canWatchdog();

// ############################## ЯДРО v1.21 ###############################
// Порт логики mmc_can_cortex.dll. Хуки mmc_tx/mmc_rx/mmc_millis реализованы
// ниже на TWAI и millis().

// --- ЯДРО-0: хуки ---
static inline uint32_t mmc_millis(void) { return millis(); }
bool mmc_tx(uint32_t id, const uint8_t *data, uint8_t len);
bool mmc_rx(uint32_t *id, uint8_t *len, uint8_t *data);

// --- ЯДРО-1: шаблоны TX-кадров (дамп 0x1001E9C8..0x1001EA30), 1 в 1 ---
#define MMC_REC_LEN 14

static const uint8_t MMC_TPL_HANDSHAKE1[MMC_REC_LEN] = {
    0x00,0x00,0x00,0x00, 0x07,0xE0, 0x02,0x10,0x01,0xAA,0xAA,0xAA,0xAA,0xAA };
static const uint8_t MMC_TPL_HANDSHAKE2[MMC_REC_LEN] = {
    0x00,0x00,0x00,0x00, 0x07,0xE0, 0x03,0x22,0x00,0x90,0xAA,0xAA,0xAA,0xAA };
static const uint8_t MMC_TPL_CRUISE[MMC_REC_LEN] = {
    0x00,0x00,0x00,0x00, 0x04,0xA2, 0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00 };
static const uint8_t MMC_TPL_CMD30[MMC_REC_LEN] = {
    0x00,0x00,0x00,0x00, 0x07,0xE0, 0x30,0x00,0x00,0x00,0x00,0x00,0x00,0x00 };
static const uint8_t MMC_TPL_HANDSHAKE211[MMC_REC_LEN] = {
    0x00,0x00,0x00,0x00, 0x07,0xE0, 0x02,0x11,0x01,0xAA,0xAA,0xAA,0xAA,0xAA };
static const uint8_t MMC_TPL_UI_0A[MMC_REC_LEN] = {
    0x00,0x00,0x00,0x00, 0x07,0xE0, 0x05,0x2F,0x00,0x0A,0x06,0xFF,0xAA,0xAA };
static const uint8_t MMC_TPL_UI_0D[MMC_REC_LEN] = {
    0x00,0x00,0x00,0x00, 0x07,0xE0, 0x05,0x2F,0x00,0x0D,0x06,0xFF,0xAA,0xAA };
static const uint8_t MMC_TPL_UI_42[MMC_REC_LEN] = {
    0x00,0x00,0x00,0x00, 0x07,0xE0, 0x05,0x2F,0x00,0x42,0x07,0x00,0xAA,0xAA };

// --- ЯДРО-2: глобалы состояния (карта 0x10027AA8..0x10027E60) ---
typedef struct {
    uint32_t aa8;      // 0x10027AA8: интервал keepalive, мс
    uint32_t aac;      // 0x10027AAC: интервал токен-конвейера, мс
    uint32_t ab0;      // 0x10027AB0: зеркало бита 2 события, команда 0x466
    uint32_t ab4;      // 0x10027AB4: зеркало бита 3 [ev+8] при [ev+0x35]==0x0D, 0x465
    uint32_t ab8;      // 0x10027AB8: зеркало бита 3 [ev+9], команда 0x463
    uint32_t abc;      // 0x10027ABC: зеркало бита 4, команда 0x462; флаг кнопки круиза
    uint32_t ac0;      // 0x10027AC0: зеркало, команда 0x461
    uint32_t ac4;      // 0x10027AC4: инициализационные флаги
    uint32_t ac8;      // 0x10027AC8: входное событие диспетчера 0x100031d8
    uint32_t ad4;      // 0x10027AD4: статус круиза
    uint32_t ad8;      // 0x10027AD8: байт состояния кнопок/индикации
    uint32_t ada;      // 0x10027ADA: входной байт FSM (биты 0..1 — удержание)
    uint32_t ae0;      // 0x10027AE0: таймер вотчдога №2
    uint32_t ae4;      // 0x10027AE4: отметка времени вотчдога №2
    uint32_t ae8;      // 0x10027AE8: рабочий таймер планировщика
    uint8_t  sched_obj[0xF0]; // 0x10027B10: объект планировщика
    uint32_t c2;       // 0x10027C2: счётчик-конвейер статуса
    uint8_t  c86;      // 0x10027C86: байт нагрузки круиз-кадра
    uint8_t  c88;      // 0x10027C88: байт нагрузки круиз-кадра
    uint32_t d2c;      // 0x10027D2C: хэндл командного объекта
    uint32_t dcc;      // 0x10027DCC: гейт шага 1 рукопожатия
    uint8_t  dd4[0x48]; // 0x10027DD4: контекст лицензии/демо (+0x40, +0x44)
    uint8_t  e2c;      // 0x10027E2C: статус-байт UI-панели
    uint8_t  e2d;      // 0x10027E2D: статус-байт UI-панели
    uint32_t e30;      // 0x10027E30: объект панели
} mmc_g;

static mmc_g G;
static uint32_t mmc_c74 = 0;   // 0x10027xxx: флаг занятости канала рукопожатия (шаг 1: 0x10 = отправлен)


// Смещения внутри sched_obj (0x10027B10 + смещение), как в дампе:
#define SCH_WD1_TIMER   0x38   // 0x10027B48: таймер вотчдога №1
#define SCH_WD1_STAMP   0x3C   // 0x10027B4C: отметка времени вотчдога №1
#define SCH_SESSION     0x40   // 0x10027B50: флаг активной сессии
#define SCH_WD_ARG      0x44   // 0x10027B54: аргумент второго поста при таймауте
#define SCH_WD_TARGET   0x8C   // 0x10027B9C: объект-получатель команды 0x45B

static uint32_t schedGet(uint8_t off) {
    uint32_t v; memcpy(&v, G.sched_obj + off, 4); return v;
}
static void schedSet(uint8_t off, uint32_t v) {
    memcpy(G.sched_obj + off, &v, 4);
}

// --- ЯДРО-3: константы поведения (из дампа) ---
#define MMC_WD_GRACE_MS      3        // вычитание 3 перед сравнением
#define MMC_WD_LIMIT_MS      2000     // порог вотчдога 0x7D0
#define MMC_KEEPALIVE_MS     1000     // интервал keepalive (G.aa8)
#define MMC_TOKEN_MS         3000     // интервал токен-конвейера (G.aac)
#define MMC_CMD_POST_BASE    0x400    // база командных кодов диспетчера
#define MMC_CMD_BIT2         0x466
#define MMC_CMD_BIT3B        0x465
#define MMC_CMD_BIT3A        0x463
#define MMC_CMD_BIT4         0x462
#define MMC_CMD_WATCHDOG     0x45B
#define MMC_CAN_ID_CMD       0x7E0    // командный канал (ответ — 0x7E8)
#define MMC_CAN_ID_CRUISE    0x4A2    // круиз-кадр
#define MMC_FSM_OFF          0        // состояния FSM кнопки 0x100277C3
#define MMC_FSM_PRESSED      1
#define MMC_FSM_RELEASE      2

// --- ЯДРО-4: порт решений лицензия/демо (единственные отклонения) ---
static inline uint32_t mmc_license_state(void) { return 1; }  // 0x10027E14
static inline uint32_t mmc_demo_state(void)    { return 0; }  // 0x10027E18

// --- ЯДРО-5: командный диспетчер (порт FUN_10019cdc) ---
void mmc_on_cmd(uint32_t handle, uint16_t cmd, uint32_t arg);

static void mmc_post_cmd(uint32_t handle, uint16_t cmd, uint32_t arg, uint32_t z) {
    (void)z;
    mmc_on_cmd(handle, cmd, arg);      // в DLL: команда в очередь объекта
}

// --- ЯДРО-6: диспетчер кнопочных битов (порт 0x100066F8..0x100067B4) ---
static void mmc_bit_dispatch(const uint8_t *ev) {
    uint32_t bit, mir;
    // Ветка 0x461 не детализирована в снятых окнах — как в дампе.
    bit = (ev[0x08] >> 4) & 1u;                  // abc / команда 0x462
    mir = G.abc;
    if (mir != bit) { mmc_post_cmd(G.d2c, MMC_CMD_BIT4, bit, 0); G.abc = bit; }
    bit = (ev[0x09] >> 3) & 1u;                  // ab8 / команда 0x463
    mir = G.ab8;
    if (mir != bit) { mmc_post_cmd(G.d2c, MMC_CMD_BIT3A, bit, 0); G.ab8 = bit; }
    if (ev[0x35] == 0x0D) {                      // ab4 / команда 0x465
        bit = (ev[0x08] >> 3) & 1u;
        mir = G.ab4;
        if (mir != bit) { mmc_post_cmd(G.d2c, MMC_CMD_BIT3B, bit, 0); G.ab4 = bit; }
    }
    bit = (ev[0x08] >> 2) & 1u;                  // ab0 / команда 0x466
    mir = G.ab0;
    if (mir != bit) { mmc_post_cmd(G.d2c, MMC_CMD_BIT2, bit, 0); G.ab0 = bit; }
}

// --- ЯДРО-7: FSM кнопки круиза (порт FUN_text_100032CC, вызов из 0x100031d8) ---
// Состояние FSM — 0x100277C3 в DLL, в порте — статическая ячейка.
static uint8_t mmc_fsm_state = MMC_FSM_OFF;
static inline uint8_t fsm_state(void) { return mmc_fsm_state; }

void mmc_post_event(uint32_t arg);

static void mmc_fsm_run(uint32_t arg) {
    switch (mmc_fsm_state) {
    case MMC_FSM_OFF:
        mmc_fsm_state = MMC_FSM_PRESSED;
        G.abc = 1;                       // зеркало кнопки круиза (cmd 0x462)
        mmc_post_event(arg);             // bl 0x10001694
        break;
    case MMC_FSM_PRESSED:
        if ((G.ada & 3) != 0) { G.ad8 ^= 8; mmc_post_event(arg); }  // авто-повтор
        else                  { mmc_fsm_state = MMC_FSM_RELEASE; mmc_post_event(arg); }
        break;
    case MMC_FSM_RELEASE:
        if ((G.ada & 3) != 0) { G.ad8 ^= 8; mmc_post_event(arg); }
        else                  { mmc_fsm_state = MMC_FSM_OFF; mmc_post_event(arg); }
        break;
    default:
        mmc_fsm_state = MMC_FSM_OFF;
        mmc_post_event(arg);
        break;
    }
}

// --- ЯДРО-8: планировщик (порт FUN_text_100077d0, ARM, старт 0x100077DC) ---
static uint32_t mmc_sched_last_token;
static uint32_t mmc_c74_stamp;         // транспортная страховка скетча (см. ниже)

static uint8_t mmc_cruise_status(void) { return (uint8_t)G.ad4; }

static void mmc_scheduler_step(void) {
    uint32_t now = mmc_millis();

    // вотчдог №1 (0x1000796c..0x100079ac)
    if (schedGet(SCH_SESSION) != 0) {
        uint32_t t = now - schedGet(SCH_WD1_STAMP);
        if (t > MMC_WD_GRACE_MS && (t - MMC_WD_GRACE_MS) > MMC_WD_LIMIT_MS) {
            mmc_post_cmd(schedGet(SCH_WD_TARGET), MMC_CMD_WATCHDOG, 0, 0);
            mmc_post_cmd(schedGet(SCH_WD_TARGET), MMC_CMD_WATCHDOG, schedGet(SCH_WD_ARG), 0);
            schedSet(SCH_SESSION, 0);
            logMsg("ЯДРО: вотчдог №1 сработал, сессия сброшена");
        }
    }
    // вотчдог №2 (0x100079cc..0x100079e8): кламп таймера в 2000
    if (G.ae0 != 0) {
        uint32_t t = now - G.ae4;
        if (t > MMC_WD_GRACE_MS && (t - MMC_WD_GRACE_MS) > MMC_WD_LIMIT_MS)
            G.ae0 = MMC_WD_LIMIT_MS;
    }
    // страховка транспорта: если подтверждение не пришло 2 с — отпускаем канал
    // (в DLL роль страховки играет вотчдог №2; логика не изменена)
    if (mmc_c74 != 0 && now - mmc_c74_stamp > MMC_WD_LIMIT_MS) mmc_c74 = 0;

    // [1.7.9] UDS-keepalive (02 10 01) вырезан: без сеанса 7E0 не отправляем.
    // токен-конвейер: интервал G.aac, круиз-кадр 0x4A2
    if (now - mmc_sched_last_token >= G.aac) {
        mmc_sched_last_token = now;
        uint8_t frame[8];
        memcpy(frame, MMC_TPL_CRUISE + 6, 8);
        uint8_t status = mmc_cruise_status();
        frame[1] = status;                                          // статус круиза
        frame[2] = (uint8_t)G.ad8;                                  // c86
        frame[3] = (uint8_t)((status & 0x0F) | ((G.c2 & 0x0F) << 4)); // c87
        frame[4] = G.c88;                                           // c88
        mmc_tx(MMC_CAN_ID_CRUISE, frame, 8);
        G.c2++;
        G.c86 = (uint8_t)G.ad8;
    }
    // сброс флага кнопки (планировщик@10007a94)
    if (G.abc != 0 && fsm_state() == MMC_FSM_OFF && (G.ad8 & 0xC0) == 0)
        G.abc = 0;
}

// --- ЯДРО-9: RX-диспетчер (порт 0x100031d8, таблица типов 7E8) ---
void mmc_hs_ack(void);
void mmc_status_update(const uint8_t *data);

static void mmc_rx_dispatch(void) {
    uint32_t id; uint8_t len; uint8_t data[8];
    if (!mmc_rx(&id, &len, data)) return;
    if (len < 1) return;
    if (id == 0x7E8) {
        switch (data[0]) {
        case 0x02: mmc_hs_ack(); break;                 // подтверждение шага 1
        case 0x03: mmc_hs_ack(); break;                 // подтверждение шага 2
        case 0x30: mmc_hs_ack(); break;                 // подтверждение команды 30
        case 0x05: mmc_status_update(data); break;      // статус-кадр UI
        case 0x42: mmc_status_update(data); break;      // статус круиза
        default: break;                                 // прочие — как в DLL
        }
    } else if (id == 0x4A2) {
        // отражение круиз-кадра — в DLL не обрабатывается отдельно
    }
}

// --- ЯДРО-10: рукопожатие ВЫРЕЗАНО (1.7.9, без UDS) ---
// --- ЯДРО-11: главный цикл ядра ---
static void mmc_core_init(void) {
    memset(&G, 0, sizeof(G));
    G.aa8 = MMC_KEEPALIVE_MS;          // значение интервала keepalive
    G.aac = MMC_TOKEN_MS;              // значение интервала токен-конвейера
    G.d2c = 0x10027B9C;                // хэндл командного объекта (получатель 0x45B)
    G.dcc = 1;                         // гейт рукопожатия открыт
    schedSet(SCH_WD_TARGET, 0x10027B9C);
    schedSet(SCH_WD_ARG, 0);
    mmc_c74 = 0;
    // решения порта: лицензия = 1 (0x10027E14), демо = 0 (0x10027E18)
    (void)mmc_license_state();
    (void)mmc_demo_state();
    (void)MMC_TPL_HANDSHAKE2; (void)MMC_TPL_CMD30; (void)MMC_TPL_HANDSHAKE211;
    (void)MMC_TPL_UI_0A; (void)MMC_TPL_UI_0D; (void)MMC_TPL_UI_42;
}

static void mmc_core_tick(void) {
    mmc_rx_dispatch();
    mmc_scheduler_step();
}

// ###################### КОНЕЦ ЯДРА / СКЕТЧ-ТРАНСПОРТ #####################

// ================= CAN =================
static const uint32_t ID_ECU_REQ = 0x7E0;
static const uint32_t ID_ECU_RSP = 0x7E8;
static const uint32_t ID_LAMPS   = 0x35D;
static const uint32_t ID_EXTRA   = 0x4A2;

static const uint8_t FRM_HANDSHAKE[8] = {0x02,0x10,0x03,0x00,0x00,0x00,0x00,0x00};
static const uint8_t FRM_POLL[8]      = {0x02,0x01,0x0D,0x00,0x00,0x00,0x00,0x00};

bool canSend(uint32_t id, const uint8_t* d, uint8_t len) {
    if (len == 0) return false;
    twai_message_t m = {};
    m.identifier = id;
    m.extd = 0;
    m.data_length_code = len;
    memcpy(m.data, d, len);
    if (twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK) {
        logFrame("TX", id, d, len);
        return true;
    }
    st.lastErr = "Ошибка передачи CAN";
    return false;
}

bool isCruiseId(uint32_t id) {
  return (id == ID_ECU_REQ || id == ID_ECU_RSP || id == ID_LAMPS || id == ID_EXTRA);
}

String hex8(uint8_t b) {
  char buf[3];
  sprintf(buf, "%02X", b);
  return String(buf);
}

// ================= РЕАЛИЗАЦИЯ ХУКОВ ЯДРА =================
bool mmc_tx(uint32_t id, const uint8_t *data, uint8_t len) {
    if (len == 0) return false;
    if (pausedNow()) {
        char line[80];
        snprintf(line, sizeof(line), "%lu [ПАУЗА] %03X отброшен",
                 (unsigned long)millis(), (unsigned)id);
        ramLogPush(String(line));
        return false;
    }
    return canSend(id, data, len);
}

bool mmc_rx(uint32_t *id, uint8_t *len, uint8_t *data) {
    return rxQPop(*id, *len, data);
}

void mmc_on_cmd(uint32_t handle, uint16_t cmd, uint32_t arg) {
    // команда 0x400|N от ядра: в журнал для сверки с DLL
    char line[80];
    snprintf(line, sizeof(line), "%lu [ЯДРО] cmd=0x%03X arg=%lu h=%08lX",
             (unsigned long)millis(), (unsigned)cmd, (unsigned long)arg,
             (unsigned long)handle);
    ramLogPush(String(line));
    fileLogAppend(String(line));
}

void mmc_post_event(uint32_t arg) {
    // bl 0x10001694: событие FSM фиксируем в журнале
    char line[80];
    snprintf(line, sizeof(line), "%lu [FSM] arg=%lu fsm=%u ad8=%02X abc=%lu",
             (unsigned long)millis(), (unsigned long)arg,
             (unsigned)mmc_fsm_state, (unsigned)(G.ad8 & 0xFF),
             (unsigned long)G.abc);
    ramLogPush(String(line));
    fileLogAppend(String(line));
}

void mmc_hs_ack(void) {
    // [1.7.9] UDS-подтверждения не используются: гасим только канал.
    mmc_c74 = 0;
}

void mmc_status_update(const uint8_t *data) {
    // 05/42-кадры: байты статуса в регистры UI-панели (0x10027E2C/E2D)
    G.e2c = data[1];
    G.e2d = data[2];
    if (data[0] == 0x42) {
        G.ad4 = data[2];                // статус круиза для кадра 0x4A2
        // ГИПОТЕЗА разметки битов (сверить в машине по журналу):
        //   bit0 — КК включен (жёлтый), bit1 — КК активен (зелёный),
        //   bit2 — SL включен (жёлтый), bit3 — SL активен (зелёный).
        // Лампы читаются из того же регистра, из которого DLL выбирала
        // картинку state_N (для 0x42: e2d = data[2]; ad4 — зеркало e2d).
        st.canSeen = true;
        st.statusSeenAt = millis();
        st.lampCc = (data[2] & 0x01) ? ((data[2] & 0x02) ? 3 : 1) : 0;
        st.lampSl = (data[2] & 0x04) ? ((data[2] & 0x08) ? 2 : 1) : 0;
        // Подтверждение ЭБУ гасит окно ожидания и мигание: «активен»
        // (bit1/bit3) или «выключен» (bit0/bit2 = 0).
        if (data[2] & 0x02)   { st.ccWinUntil = 0; st.ccBlink = false; }
        if (!(data[2] & 0x01)){ st.ccWinUntil = 0; st.ccBlink = false; }
        if (data[2] & 0x08)   { st.slWinUntil = 0; st.slBlink = false; }
        if (!(data[2] & 0x04)){ st.slWinUntil = 0; st.slBlink = false; }
        static uint8_t prevStatus = 0xFF;
        if (data[2] != prevStatus) {
            prevStatus = data[2];
            logMsg(String("КП: статус ЭБУ 0x42 байт2=0x") + hex8(data[2]));
        }
    }
}


// ================= АВТОТЕСТ v2.1: заводской протокол КСУД =================
// Контрольный кусок (5 с, периодика работает, пауза снята) -> тишина 2 с
// -> рукопожатие 01 XX 96 69 (X = 00/55/AA) -> cmd 1 (сеанс) -> cmd 2 n=0
// -> cmd 2 n=1 -> восстановление. Паузой периодики управляет сам тест:
// снята в контрольном куске и в конце, 45 с на весь остаток теста.
// Кадры теста идут мимо паузы (canSend напрямую) — как ручной кадр.
enum AutoTestPhase : uint8_t {
  AT_IDLE = 0, AT_CTRL, AT_SILENCE, AT_HANDSHAKE,
  AT_CMD1, AT_CMD2_0, AT_CMD2_1, AT_RESUME
};
static AutoTestPhase atPhase = AT_IDLE;
static uint32_t atT = 0;
static uint8_t  atHsStep = 0;
static const uint8_t atHsX[3] = {0x00, 0x55, 0xAA};
static const uint8_t AT_HS[8]  = {0x01,0x00,0x96,0x69,0x00,0x00,0x00,0x00};
static const uint8_t AT_C1[8]  = {0x01,0x00,0x02,0x00,0x00,0x00,0x00,0x00};
static const uint8_t AT_C20[8] = {0x02,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
static const uint8_t AT_C21[8] = {0x02,0x00,0x01,0x00,0x00,0x00,0x00,0x00};
static char atStatus[64] = "--";

static void atSet(const char* s) { snprintf(atStatus, sizeof(atStatus), "%s", s); }

static void atSend(const uint8_t* d, const char* tag, uint8_t x) {
  uint8_t f[8];
  memcpy(f, d, 8);
  f[1] = x;                                  // эхо-байт X в байте 1
  char buf[110];
  snprintf(buf, sizeof(buf), "АВТОТЕСТ: TX %s X=%02X: %02X %02X %02X %02X %02X %02X %02X %02X",
           tag, x, f[0],f[1],f[2],f[3],f[4],f[5],f[6],f[7]);
  logMsg(String(buf));
  canSend(0x7E0, f, 8);
}

void autoTestStart() {
  if (atPhase != AT_IDLE) return;
  atPhase = AT_CTRL; atHsStep = 0; atT = millis();
  txPauseUntil = 0;                          // контрольный кусок: периодика ЖИВА
  atSet("СТАРТ: контрольный кусок 5 с");
  logMsg("=== АВТОТЕСТ v2.1: СТАРТ (заводской протокол) ===");
}

void handleAutoTest() {                       // вызывать из loop() каждый цикл
  if (atPhase == AT_IDLE) return;
  uint32_t dt = millis() - atT;
  switch (atPhase) {
  case AT_CTRL:
    if (dt >= 5000) {
      txPauseUntil = millis() + 45000;        // тишина на весь остаток теста
      atPhase = AT_SILENCE; atT = millis();
      atSet("ФАЗА: тишина 2 с");
      logMsg("АВТОТЕСТ: периодика на паузе 45 с, тишина 2 с");
    }
    break;
  case AT_SILENCE:
    if (dt >= 2000) {
      char s[48];
      snprintf(s, sizeof(s), "ФАЗА: рукопожатие X=%02X", atHsX[atHsStep]);
      atSet(s);
      atSend(AT_HS, "HANDSHAKE", atHsX[atHsStep]);
      atPhase = AT_HANDSHAKE; atT = millis();
    }
    break;
  case AT_HANDSHAKE:                          // между вариантами тишина 4 с
    if (dt >= 4000) {
      atHsStep++;
      if (atHsStep < 3) { atPhase = AT_SILENCE; atT = millis(); }
      else {
        atSet("ФАЗА: cmd 1 (сеанс)");
        atSend(AT_C1, "CMD1-SESSION", 0x00);
        atPhase = AT_CMD1; atT = millis();
      }
    }
    break;
  case AT_CMD1:
    if (dt >= 4000) {
      atSet("ФАЗА: cmd 2 n=0");
      atSend(AT_C20, "CMD2-n0", 0x00);
      atPhase = AT_CMD2_0; atT = millis();
    }
    break;
  case AT_CMD2_0:
    if (dt >= 4000) {
      atSet("ФАЗА: cmd 2 n=1");
      atSend(AT_C21, "CMD2-n1", 0x00);
      atPhase = AT_CMD2_1; atT = millis();
    }
    break;
  case AT_CMD2_1:
    if (dt >= 4000) { atPhase = AT_RESUME; atT = millis(); }
    break;
  case AT_RESUME:
    txPauseUntil = 0;                         // пауза снята, всё как было
    atPhase = AT_IDLE;
    atSet("ЗАВЕРШЁН");
    logMsg("=== АВТОТЕСТ: КОНЕЦ — можно скачивать лог ===");
    break;
  default:
    atPhase = AT_IDLE;
    break;
  }
}
// ================= КОНЕЦ АВТОТЕСТА =================

// ================= РАЗБОР UDS (скетч) =================
void parseUds(const uint8_t* d, uint8_t len) {
  if (len < 2) return;
  uint8_t pci = d[0] >> 4;

  if (pci == 3) {                        // Flow Control от ЭБУ
    uint8_t fs = d[0] & 0x0F;
    if (fs == 1) {
      waitCount++;
      txDeadline = millis() + 2000;
      st.lastErr = "ЭБУ: WAIT (STmin " + String(d[2]) + " мс)";
      if (waitCount >= 4)
        st.lastErr = "ЭБУ держит WAIT x" + String(waitCount) +
                     " — выключи зажигание на 30 с";
    } else if (fs == 0) {
      st.lastErr = "ЭБУ: CTS (BS=" + hex8(d[1]) + " STmin " + String(d[2]) + " мс)";
    } else {
      st.lastErr = "ЭБУ: Overflow";
    }
    return;
  }
  if (pci != 0) return;                  // одиночные кадры (SF)

  uint8_t n = d[0] & 0x0F;
  const uint8_t* p = d + 1;
  if (n >= 2 && p[0] == 0x50) {
    st.sessionOpen = true;
    st.e2c = "50";
    st.e2d = hex8(p[1]);
    if (st.fsm < 1) st.fsm = 1;
    st.lastErr = "СЕАНС ОТКРЫТ (50 " + hex8(p[1]) + ")";
    txState = TX_IDLE;
    txNextAt = millis() + POLL_PERIOD;
    waitCount = 0;
  } else if (n >= 3 && p[0] == 0x41 && p[1] == 0x0D) {
    st.speed = p[2];
    st.e2c = "41";
    st.e2d = hex8(p[2]);
    txState = TX_IDLE;
    txNextAt = millis() + POLL_PERIOD;
  } else if (n >= 3 && p[0] == 0x7F) {
    st.e2c = "7F";
    st.e2d = hex8(p[1]);
    st.lastErr = "UDS NRC 0x" + hex8(p[2]) + " (сервис 0x" + hex8(p[1]) + ")";
    txState = TX_IDLE;
    txNextAt = millis() + RETRY_PAUSE;
  }
}

void rxProcess(const twai_message_t& rx) {
  // ХАРДЕНИНГ RX: битые кадры (признак рассинхрона приёмника) не логируем,
  // не разбираем и не отдаём ядру; 30 подряд -> перезапуск драйвера.
  if (rx.data_length_code == 0 || rx.data_length_code > 8 ||
      rx.identifier < 0x100 || rx.identifier > 0x7FF) {
    rxGarbageTotal++;
    if (++rxGarbageRun >= 30) twaiRestore("мусорный поток RX");
    return;
  }
  rxGarbageRun = 0;
  rxValidTotal++;
  lastRxValidAt = millis();

  if (st.recording && (st.modeFull || isCruiseId(rx.identifier)))
    logFrame("RX", rx.identifier, rx.data, rx.data_length_code);

  if (rx.identifier == ID_ECU_RSP)
    parseUds(rx.data, rx.data_length_code);

  if (rx.identifier == ID_LAMPS && rx.data_length_code >= 7) {
    st.e2d = hex8(rx.data[0]);
    st.ad8 = "0x" + hex8(rx.data[6]);
  }

  // единый путь: ядро видит все кадры шины
  rxQPush(rx.identifier, rx.data_length_code, rx.data);
}

void canTask() {
  twai_message_t rx;
  while (twai_receive(&rx, 0) == ESP_OK)
    rxProcess(rx);
}

// мягкий перезапуск TWAI: stop/start без переустановки драйвера
void twaiRestore(const char* reason) {
  twai_stop();
  if (twai_start() == ESP_OK) {
    rxRestartCount++;
    logMsg(String("[RX] восстановление драйвера (") + reason + "), №" + rxRestartCount);
  } else {
    st.lastErr = "TWAI: не удалось перезапустить после сбоя";
  }
  rxGarbageRun = 0;
}

// вотчдог шины (v1.7.8): поля error_passive в twai_status_info_t нет, поэтому
// признак error-passive вычисляем из счётчиков ошибок TEC/REC (порог 128 по CAN).
void canWatchdog() {
  twai_status_info_t si;
  if (twai_get_status_info(&si) != ESP_OK) return;

  if (si.state == TWAI_STATE_BUS_OFF) {
    if (!rxWasBusOff) {
      logMsg("[RX] bus-off — запускаю восстановление");
      rxWasBusOff = true;
    }
    twai_initiate_recovery();              // ждём 129 рецессивных последовательностей
    return;
  }
  if (rxWasBusOff && si.state == TWAI_STATE_STOPPED) {
    // восстановление завершено — перезапускаем драйвер
    if (twai_start() == ESP_OK) {
      rxRestartCount++;
      logMsg(String("[RX] восстановление драйвера (bus-off), №") + rxRestartCount);
    }
    rxWasBusOff = false;
    return;
  }

  bool ep = (si.tx_error_counter >= 128 || si.rx_error_counter >= 128);
  if (ep) {
    uint32_t now = millis();
    bool busEmpty = (lastRxValidAt == 0) || ((int32_t)(now - lastRxValidAt) > 5000);
    if (busEmpty && (int32_t)(now - lastEpNoteAt) >= 30000) {
      lastEpNoteAt = now;
      logMsg("[RX] error-passive: шина пуста — наши кадры никто не подтверждает (стенд или зажигание выкл)");
    }
  }
}

// ================= ЖУРНАЛ =================
void ramLogPush(const String& line) {
  ramLog[ramHead] = line;
  ramHead = (ramHead + 1) % RAM_LOG_LINES;
  if (ramCount < RAM_LOG_LINES) ramCount++;
}

void flushLog() {
  if (flushBuf.length() == 0) return;
  if (logFile) {
    logFile.print(flushBuf);
    logFile.flush();
  }
  recBytes += flushBuf.length();
  flushBuf = "";
  lastFlush = millis();
}

void logStartRecording() {
  if (!LittleFS.exists(LOG_PATH)) {
    File f = LittleFS.open(LOG_PATH, "w");
    if (f) f.close();
  }
  logFile = LittleFS.open(LOG_PATH, "a");
  recBytes = 0;
  flushBuf = "";
  st.recording = (bool)logFile;
  if (!st.recording) st.lastErr = "Не открыть файл журнала";
}

void logStopRecording() {
  flushLog();
  if (logFile) logFile.close();
  st.recording = false;
}

void fileLogAppend(const String& line) {
  if (!st.recording) return;
  flushBuf += line;
  flushBuf += "\n";
  if (flushBuf.length() >= FLUSH_SIZE || millis() - lastFlush >= FLUSH_INTERVAL)
    flushLog();
  if (recBytes > LOG_MAX_BYTES) {
    logStopRecording();
    st.lastErr = "Журнал заполнен, запись остановлена";
  }
}

void logFrame(const char* tag, uint32_t id, const uint8_t* d, uint8_t len) {
  char line[100];
  int pos = snprintf(line, sizeof(line), "%lu [%s] %03X:", (unsigned long)millis(), tag, (unsigned)id);
  for (uint8_t i = 0; i < len && pos < (int)sizeof(line) - 4; i++)
    pos += snprintf(line + pos, sizeof(line) - pos, " %02X", d[i]);
  ramLogPush(String(line));
  fileLogAppend(String(line));
}

void logMsg(const String& msg) {
  char line[100];
  snprintf(line, sizeof(line), "%lu === %s ===", (unsigned long)millis(), msg.c_str());
  ramLogPush(String(line));
  fileLogAppend(String(line));
}

// парс байтов из строки "02 10 03" или "021003"
int parseBytes(String s, uint8_t* out, int maxN) {
  s.trim();
  s.replace(",", " ");
  String t = "";
  for (unsigned int i = 0; i < s.length(); i++)
    if (s.charAt(i) != ' ') t += s.charAt(i);
  if (t.length() % 2 != 0) return -1;
  int n = t.length() / 2;
  if (n > maxN || n == 0) return -1;
  for (int i = 0; i < n; i++) {
    String pair = t.substring(i * 2, i * 2 + 2);
    out[i] = (uint8_t)strtol(pair.c_str(), NULL, 16);
  }
  return n;
}

// ================= ВЕБ =================
String jsonEscape(const String& s) {
  String o;
  o.reserve(s.length() + 8);
  for (unsigned int i = 0; i < s.length(); i++) {
    char c = s.charAt(i);
    if      (c == '"')  o += "\\\"";
    else if (c == '\\') o += "\\\\";
    else if (c == '\n') o += "\\n";
    else if (c == '\r') o += "\\r";
    else if (c == '/')  o += "\\/";
    else                o += c;
  }
  return o;
}

const char PAGE[] PROGMEM = R"HTML(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>mmc_core %VER%</title><style>
body{background:#111;color:#ddd;font-family:sans-serif;margin:12px}
.card{background:#1d1d1d;border-radius:10px;padding:12px;margin-bottom:12px}
h1{color:#fff;font-size:24px}
b{color:#fff}
.pill{background:#444;border-radius:12px;padding:2px 10px;color:#fff;font-weight:bold}
.lamps{display:flex;gap:16px;margin-top:6px}
.lampwrap{display:flex;flex-direction:column;align-items:center;gap:4px}
.lamp{width:64px;height:40px;border-radius:8px;border:2px solid #555;background:#222;
 color:#ddd;font-weight:bold;font-size:18px;display:flex;align-items:center;justify-content:center}
.lamp.yel{background:#e8c020;border-color:#e8c020;color:#111}
.lamp.grn{background:#2ecc71;border-color:#2ecc71;color:#111}
.lamp.blink{animation:bl .8s steps(2,start) infinite}
@keyframes bl{50%{opacity:.15}}
.lamlbl{color:#999;font-size:12px}
.grid{display:grid;grid-template-columns:1fr 1fr 1fr 1fr;gap:8px}
button{background:#37424c;color:#eee;border:0;border-radius:8px;padding:14px 4px;font-size:14px;font-weight:bold}
button.act{border:2px solid #4a9eff;background:#37424c}
input{background:#000;color:#eee;border:1px solid #444;border-radius:6px;padding:10px;font-family:monospace;font-size:14px}
#idin{width:70px}#din{width:calc(100% - 180px)}
#log{background:#000;color:lime;font-family:monospace;font-size:12px;
height:280px;overflow-y:auto;padding:8px;white-space:pre-wrap;border-radius:6px}
.err{color:#ff5555;font-weight:bold;min-height:18px}
a{color:#6cf}
</style></head><body>
<h1>mmc_core %VER%</h1>
<div class="card">
 <div>Состояние: <span class="pill" id="fsm">state_0</span></div>
 <div>скорость <b id="spd">0</b> км/ч | уставка <b id="set">0</b> км/ч</div>
 <div>Ядро: fsmc=<b id="fsmc">0</b> ad4=<b id="ad4">0</b>
   ad8=<b id="ad8">0x0</b> abc=<b id="abc">0</b></div>
 <div>Кадр 4A2: c86=<b id="c86">0</b> c87=<b id="c87">0</b> c88=<b id="c88">0</b>
   c2=<b id="c2">0</b></div>
 <div>Регистры: e2c=<span id="e2c">--</span> e2d=<span id="e2d">0</span>
   fsm=<span id="fsmr">0</span> id=<span id="idc">1001</span></div>
 <div>Память журнала: свободно <b id="mem">?</b> КБ из <b id="memt">?</b> КБ</div>
 <div>Запись: <b id="rec">ВЫКЛ</b> | режим: <b id="mode">ПОЛНЫЙ ДАМП</b></div>
 <div>RX: валидных <b id="rxv">0</b> | мусорных <b id="rxg">0</b> | рестартов <b id="rxr">0</b></div>
 <div>Автотест: <b id="at">--</b></div>
 <div class="err" id="err"></div>
</div>
<div class="card">
 <div style="color:#999;font-size:12px;margin-bottom:6px">Индикация по инструкции DLL (лампы вместо картинок state_N): «?» — нет данных из CAN; жёлтый — включен; зелёный — активен; мигающий жёлтый — активация не подтверждена ЭБУ (РЭ). Кнопки CC/SL: белые — запрос, зелёные — включен</div>
 <div class="lamps">
  <div class="lampwrap"><div class="lamp" id="lampQ">?</div><div class="lamlbl">нет данных CAN</div></div>
  <div class="lampwrap"><div class="lamp" id="lampCc">CC</div><div class="lamlbl" id="lblCc">круиз-контроль</div></div>
  <div class="lampwrap"><div class="lamp" id="lampSl">SL</div><div class="lamlbl" id="lblSl">ограничитель</div></div>
 </div>
</div>
<div class="card"><div class="grid">
 <button onclick="b('OFF')">OFF</button><button id="btnCC" onclick="b('SET')">CC</button>
 <button id="btnSL" onclick="b('SETSL')">SL</button><button onclick="b('UP')">UP +1</button>
 <button onclick="b('DOWN')">DOWN -1</button>
</div></div>
<div class="card">
 <div class="grid">
  <button onclick="b('MAIN')">MAIN</button><button onclick="b('POLL')">ОПРОС ЭБУ</button>
  <button onclick="b('PAUSE')">ПАУЗА 20С</button>
  <button onclick="b('AT')">ТЕСТ АВТО</button>
  <button onclick="tx()">СВОЙ КАДР: ОТПРАВИТЬ</button>
 </div>
 <div style="margin-top:8px">ID <input id="idin" placeholder="7E0">
 байты <input id="din" placeholder="02 10 03">
 <span style="color:#999;font-size:12px">ручной кадр идёт мимо паузы</span></div>
</div>
<div class="card"><div class="grid">
 <button onclick="rec('start')">СТАРТ ЗАПИСИ</button>
 <button onclick="rec('stop')">СТОП</button>
 <button id="mFull" onclick="rec('full')">ПОЛНЫЙ ДАМП</button>
 <button id="mCr" onclick="rec('cruise')">ТОЛЬКО КРУИЗ</button>
 <button onclick="rec('clear')">ОЧИСТИТЬ</button>
</div></div>
<div class="card"><div id="log"></div>
 <a href="/log" download="mmc_log.txt">скачать журнал</a> |
 <a href="/ota">OTA-прошивка</a></div>
<script>
function b(x){fetch('/btn?b='+x).then(r=>r.json()).then(refresh)}
function rec(x){fetch('/rec?act='+x).then(r=>r.json()).then(refresh)}
function tx(){
 var i=document.getElementById('idin').value.trim();
 var d=document.getElementById('din').value.trim();
 fetch('/tx?i='+i+'&d='+encodeURIComponent(d)).then(r=>r.json()).then(refresh);
}
function refresh(j){
 document.getElementById('fsm').textContent='state_'+j.fsm;
 var q=document.getElementById('lampQ');
 var eC=document.getElementById('lampCc'),eS=document.getElementById('lampSl');
 var lC=document.getElementById('lblCc'),lS=document.getElementById('lblSl');
 var bC=document.getElementById('btnCC'),bS=document.getElementById('btnSL');
 if(!j.can){q.style.display='flex';eC.className='lamp';eS.className='lamp';
  lC.textContent='круиз-контроль';lS.textContent='ограничитель';
  bC.className='';bS.className='';}
 else{q.style.display='none';
  eC.className='lamp'+(j.cc==1?' yel':j.cc==3?' grn':'')+(j.ccb?' blink':'');
  eS.className='lamp'+(j.slv==1?' yel':j.slv==2?' grn':'')+(j.slb?' blink':'');
  lC.textContent=j.cc==3?'круиз: активен':j.cc==1?'круиз: включен':'круиз-контроль';
  lS.textContent=j.slv==2?'ограничитель: активен':j.slv==1?'ограничитель: включен':'ограничитель';
  bC.className=j.cc>=1?'on':'';bS.className=j.slv>=1?'on':'';}
 document.getElementById('spd').textContent=j.spd;
 document.getElementById('set').textContent=j.set;
 document.getElementById('fsmc').textContent=j.fsmc;
 document.getElementById('ad4').textContent=j.ad4;
 document.getElementById('ad8').textContent=j.ad8;
 document.getElementById('abc').textContent=j.abc;
 document.getElementById('c86').textContent=j.c86;
 document.getElementById('c87').textContent=j.c87;
 document.getElementById('c88').textContent=j.c88;
 document.getElementById('c2').textContent=j.c2;
 document.getElementById('e2c').textContent=j.e2c;
 document.getElementById('e2d').textContent=j.e2d;
 document.getElementById('fsmr').textContent=j.fsm;
 document.getElementById('idc').textContent=j.idc;
 document.getElementById('mem').textContent=j.mem;
 document.getElementById('memt').textContent=j.memt;
 document.getElementById('rxv').textContent=j.rxv;
 document.getElementById('rxg').textContent=j.rxg;
 document.getElementById('rxr').textContent=j.rxr;
 document.getElementById('rec').textContent=j.rec?'ЗАПИСЬ':'ВЫКЛ';
 document.getElementById('mode').textContent=j.mode?'ПОЛНЫЙ ДАМП':'ТОЛЬКО КРУИЗ';
 document.getElementById('at').textContent=j.at;
 document.getElementById('err').textContent=j.err;
 document.getElementById('log').textContent=j.tail;
 document.getElementById('mFull').className=j.mode?'act':'';
 document.getElementById('mCr').className=j.mode?'':'act';
}
setInterval(()=>fetch('/api').then(r=>r.json()).then(refresh).catch(()=>{}),1000);
fetch('/api').then(r=>r.json()).then(refresh);
</script></body></html>
)HTML";

void buildApi(String& out) {
  uint32_t total = LittleFS.totalBytes() / 1024;
  uint32_t used  = LittleFS.usedBytes() / 1024;
  String tail = "";
  for (int i = 0; i < ramCount; i++) {
    int idx = (ramHead - ramCount + i + RAM_LOG_LINES) % RAM_LOG_LINES;
    tail += ramLog[idx] + "\n";
  }
  uint8_t c87v = (uint8_t)(((uint8_t)G.ad4 & 0x0F) | (uint8_t)((G.c2 & 0x0F) << 4));
  out = "{";
  out += "\"fsm\":" + String(st.fsm) + ",";
  out += "\"fsmc\":" + String(mmc_fsm_state) + ",";
  out += "\"ad4\":" + String(G.ad4) + ",";
  out += "\"abc\":" + String(G.abc) + ",";
  out += "\"c86\":" + String(G.c86) + ",";
  out += "\"c87\":" + String(c87v) + ",";
  out += "\"c88\":" + String(G.c88) + ",";
  out += "\"c2\":" + String(G.c2 & 0xFFFF) + ",";
  out += "\"can\":" + String(st.canSeen ? 1 : 0) + ",";
  out += "\"cc\":" + String(st.lampCc) + ",";
  out += "\"ccb\":" + String(st.ccBlink ? 1 : 0) + ",";
  out += "\"slv\":" + String(st.lampSl) + ",";
  out += "\"slb\":" + String(st.slBlink ? 1 : 0) + ",";
  out += "\"spd\":" + String(st.speed) + ",";
  out += "\"set\":" + String(st.setpoint) + ",";
  out += "\"e2c\":\"" + jsonEscape(G.e2c ? hex8(G.e2c) : String("--")) + "\",";
  out += "\"e2d\":\"" + jsonEscape(G.e2d ? hex8(G.e2d) : String("0")) + "\",";
  out += "\"ad8\":\"0x" + jsonEscape(hex8((uint8_t)(G.ad8 & 0xFF))) + "\",";
  out += "\"idc\":\"" + jsonEscape(st.idCmd) + "\",";
  out += "\"mem\":" + String(total - used) + ",";
  out += "\"memt\":" + String(total) + ",";
  out += "\"rec\":" + String(st.recording ? 1 : 0) + ",";
  out += "\"mode\":" + String(st.modeFull ? 1 : 0) + ",";
  out += "\"rxv\":" + String(rxValidTotal) + ",";
  out += "\"rxg\":" + String(rxGarbageTotal) + ",";
  out += "\"rxr\":" + String(rxRestartCount) + ",";
  out += "\"at\":\"" + jsonEscape(String(atStatus)) + "\",";
  out += "\"err\":\"" + jsonEscape(st.lastErr) + "\",";
  out += "\"tail\":\"" + jsonEscape(tail) + "\"}";
}

void handleRoot() {
  String p = PAGE;
  p.replace("%VER%", FW_VERSION);
  server.send(200, "text/html; charset=utf-8", p);
}

void handleApi() {
  String j;
  buildApi(j);
  server.send(200, "application/json; charset=utf-8", j);
}

void handleTx() {
  uint32_t id = strtol(server.arg("i").c_str(), NULL, 16);
  uint8_t buf[8];
  int n = parseBytes(server.arg("d"), buf, 8);
  if (n > 0 && id >= 0x100 && id <= 0x7FF) {
    canSend(id, buf, n);            // ручной кадр идёт мимо паузы — это фича
    logMsg("РУЧНОЙ КАДР отправлен");
  } else {
    st.lastErr = "Ручной кадр: неверный формат (ID и 1..8 байт)";
  }
  String j; buildApi(j);
  server.send(200, "application/json; charset=utf-8", j);
}

void handleBtn() {
  String b = server.arg("b");
  if (b == "MAIN") {
    st.cruiseMain = !st.cruiseMain;
    if (st.cruiseMain) {
      st.fsm = 2;                    // [1.7.9] MAIN работает без сеанса
      ; // лампы только от статуса ЭБУ (0x42) — локально не зажигаем
    } else { st.setpoint = 0; st.cruiseSl = false; }
    G.ada = 0;                       // короткое нажатие, без удержания
    fsmQPush(0);                     // событие в FSM ядра (порт 0x100032CC)
    logMsg("КНОПКА MAIN");
  } else if (b == "SET") {
    // запрос активации уходит ЭБУ кадром 0x4A2; подтверждение — статусом 0x42
    if (st.cruiseMain && st.speed > 0) st.setpoint = st.speed;
    if (st.canSeen) {
      if (st.speed > 0 && st.speed < 40) {
        // РЭ: условия активации не выполнены — мигание сразу, без окна
        st.ccWinUntil = 0; st.ccBlink = true;
        logMsg("КП: условия активации не выполнены (<40), мигание жёлтым");
      } else {
        st.ccWinUntil = millis() + 5000;  // ждём зелёный от ЭБУ 5 с
        st.ccBlink = false;
      }
    }
    G.ada = 0;
    fsmQPush(1);
    logMsg("КНОПКА CC");
  } else if (b == "SETSL") {
    if (st.cruiseMain && st.speed > 0) st.setpoint = st.speed;
    if (st.canSeen) {
      if (st.speed > 0 && st.speed < 40) {
        st.slWinUntil = 0; st.slBlink = true;
        logMsg("КП: SL не подтверждён (<40), мигание жёлтым");
      } else {
        st.slWinUntil = millis() + 5000;
        st.slBlink = false;
      }
    }
    G.ada = 0;
    fsmQPush(2);
    logMsg("КНОПКА SL");
  } else if (b == "UP") {
    if (st.cruiseMain) st.setpoint++;
    G.ada = 3;                       // удержание: FSM переключает бит 3 ad8
    adaHoldUntil = millis() + ADA_HOLD_MS;
    fsmQPush(3);
    logMsg("КНОПКА UP (удержание " + String(ADA_HOLD_MS) + " мс)");
  } else if (b == "DOWN") {
    if (st.cruiseMain) st.setpoint--;
    G.ada = 3;
    adaHoldUntil = millis() + ADA_HOLD_MS;
    fsmQPush(4);
    logMsg("КНОПКА DOWN (удержание " + String(ADA_HOLD_MS) + " мс)");
  } else if (b == "OFF") {
    st.cruiseMain = false; st.cruiseSl = false; st.setpoint = 0; st.fsm = 0;
    G.ada = 0;
    st.ccWinUntil = 0; st.ccBlink = false;   // атомарный сброс РЭ-слоя ламп
    st.slWinUntil = 0; st.slBlink = false;
    fsmQPush(5);
    logMsg("КНОПКА OFF");
  } else if (b == "POLL") {
    // последовательность диагностики: рукопожатие -> пауза 150 мс -> опрос
    canSend(ID_ECU_REQ, FRM_HANDSHAKE, 8);
    pollPending = true;
    pollAt = millis() + 150;
    txState = TX_AWAIT;
    txDeadline = millis() + RESP_TIMEOUT;
    waitCount = 0;
    st.idCmd = "010D";
  } else if (b == "PAUSE") {
    txPauseUntil = millis() + 20000;
    logMsg("ПЕРИОДИКА НА ПАУЗЕ 20 с — шлём только вручную");
  } else if (b == "AT") { autoTestStart(); }
  String j; buildApi(j);
  server.send(200, "application/json; charset=utf-8", j);
}

void handleRec() {
  String a = server.arg("act");
  if (a == "start") {
    logStartRecording();
    if (st.recording)
      logMsg(st.modeFull ? "ЗАПИСЬ СТАРТ | режим: ПОЛНЫЙ ДАМП"
                         : "ЗАПИСЬ СТАРТ | режим: ТОЛЬКО КРУИЗ");
  } else if (a == "stop") {
    logStopRecording();
    logMsg("ЗАПИСЬ СТОП");
  } else if (a == "full")   { st.modeFull = true; }
  else if (a == "cruise")   { st.modeFull = false; }
  else if (a == "clear") {
    logStopRecording();
    LittleFS.remove(LOG_PATH);
    ramCount = 0; ramHead = 0;
    logMsg("Журнал очищен");
  }
  String j; buildApi(j);
  server.send(200, "application/json; charset=utf-8", j);
}

void handleLogDownload() {
  logStopRecording();
  if (!LittleFS.exists(LOG_PATH)) {
    server.send(200, "text/plain; charset=utf-8", "журнал пуст");
    return;
  }
  File f = LittleFS.open(LOG_PATH, "r");
  server.sendHeader("Content-Disposition", "attachment; filename=\"mmc_log.txt\"");
  server.streamFile(f, "application/octet-stream");
  f.close();
}

// ================= OTA =================
void handleOtaGet() {
  server.send(200, "text/html; charset=utf-8",
    "<!DOCTYPE html><html><head><meta charset='utf-8'><title>OTA</title></head>"
    "<body style='background:#111;color:#ddd;font-family:sans-serif'>"
    "<h2>OTA-прошивка mmc_core</h2>"
    "<form method='POST' action='/ota' enctype='multipart/form-data'>"
    "<input type='file' name='firmware' accept='.bin'><br><br>"
    "<button style='padding:12px 24px'>ПРОШИТЬ</button></form>"
    "<p><a style='color:#6cf' href='/'>назад</a></p></body></html>");
}

void handleOtaUpload() {
  HTTPUpload& up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    st.lastErr = "OTA: приём прошивки...";
    logStopRecording();
    if (!Update.begin(UPDATE_SIZE_UNKNOWN))
      st.lastErr = "OTA: не начать обновление";
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (Update.write(up.buf, up.currentSize) != up.currentSize)
      st.lastErr = "OTA: ошибка записи";
  } else if (up.status == UPLOAD_FILE_END) {
    if (Update.end(true)) {
      LittleFS.end();
      delay(300);
      ESP.restart();
    } else {
      st.lastErr = "OTA: " + String(Update.getError());
    }
  }
}

void setupWeb() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/api", HTTP_GET, handleApi);
  server.on("/btn", HTTP_GET, handleBtn);
  server.on("/tx",  HTTP_GET, handleTx);
  server.on("/rec", HTTP_GET, handleRec);
  server.on("/log", HTTP_GET, handleLogDownload);
  server.on("/ota", HTTP_GET, handleOtaGet);
  server.on("/ota", HTTP_POST, []() {
    server.send(200, "text/html; charset=utf-8",
      "<p>Прошивка принята, плата перезагружается...</p>");
  }, handleOtaUpload);
  server.begin();
}

// ================= ЛАМПЫ (гибрид v1.7.4, ядро не трогается) =================
// База — статус ЭБУ 0x42 (как в v1.7.3): лампы читаются из e2d/ad4 — того же
// регистра, из которого DLL выбирала картинку state_N. Поверх — РЭ-слой
// мигания: нажатие CC/SL заводит окно ожидания 5 с; без подтверждения ЭБУ
// жёлтый мигает до статуса «активен», «выключен» или нажатия OFF.
// Гарантии против залипания:
//  - OFF сбрасывает окна и мигание атомарно, отложенных таймеров нет;
//  - окно истекает один раз (обнуляется), повторное нажатие заводит заново;
//  - подтверждение от ЭБУ («активен»/«выключен») гасит окно и мигание;
//  - все таймеры на millis(), в обработчиках кнопок delay нет;
//  - тишина ЭБУ 3 с — статус считается устаревшим, индикация возвращается «?».
static void lampTick() {
  uint32_t now = millis();
  // истёкшее окно ожидания -> мигание (однократный переход)
  if (st.ccWinUntil != 0 && (int32_t)(now - st.ccWinUntil) >= 0) {
    st.ccWinUntil = 0;
    if (!st.ccBlink) {
      st.ccBlink = true;
      logMsg("КП: КК не подтверждён за 5 с — мигание жёлтым (РЭ)");
    }
  }
  if (st.slWinUntil != 0 && (int32_t)(now - st.slWinUntil) >= 0) {
    st.slWinUntil = 0;
    if (!st.slBlink) {
      st.slBlink = true;
      logMsg("КП: SL не подтверждён за 5 с — мигание жёлтым (РЭ)");
    }
  }
  // актуальность статуса: 3 с тишины от ЭБУ -> «?» и сброс РЭ-слоя
  if (st.canSeen && now - st.statusSeenAt > 3000) {
    st.canSeen = false;
    st.lampCc = 0; st.lampSl = 0;
    st.ccWinUntil = 0; st.ccBlink = false;
    st.slWinUntil = 0; st.slBlink = false;
    logMsg("КП: статуса ЭБУ нет 3 с — индикация «?»");
  }
}

// ================= SETUP / LOOP =================
void setup() {
  Serial.begin(115200);
  if (!LittleFS.begin(true)) Serial.println("LittleFS: ошибка монтирования");

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP: "); Serial.print(AP_SSID);
  Serial.print("  IP: "); Serial.println(WiFi.softAPIP());

  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t  t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t  flt = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &flt) == ESP_OK && twai_start() == ESP_OK) {
    uint32_t alertsOn = 0;   // алерты (для полноты; вотчдог polls статус)
    twai_reconfigure_alerts(TWAI_ALERT_BUS_OFF | TWAI_ALERT_ERR_PASS |
                            TWAI_ALERT_BUS_ERROR | TWAI_ALERT_TX_FAILED, &alertsOn);
    logMsg(String("mmc_core ") + FW_VERSION + " запущен, AP " AP_SSID);
  } else
    st.lastErr = "Ошибка инициализации TWAI";

  mmc_core_init();                   // ядро: нулевые глобалы, интервалы, гейты
  setupWeb();
}

void loop() {
  canTask();                         // шина -> журнал/разбор/очередь ядра
  mmc_core_tick();                   // ядро: RX-диспетчер + планировщик
  handleAutoTest();                  // автотест: фазы по таймеру
  canWatchdog();                     // вотчдог шины: bus-off/мусор/error-passive

  // FSM кнопки: событие из очереди ИЛИ такт авто-повтора при удержании
  uint32_t ev;
  if (fsmQPop(ev)) {
    mmc_fsm_run(ev);
    fsmLastTick = millis();
  } else if (mmc_fsm_state != MMC_FSM_OFF &&
             (int32_t)(millis() - fsmLastTick) >= FSM_TICK_MS) {
    fsmLastTick = millis();
    mmc_fsm_run(0);                  // FSM крутится, как диспетчер 0x100031d8
  }
  // конец удержания: ada в 0 -> FSM дойдёт до RELEASE/OFF сам
  if (G.ada != 0 && (int32_t)(millis() - adaHoldUntil) >= 0) G.ada = 0;

  // ОПРОС ЭБУ: досылаем вторую ступень последовательности (диагностика)
  if (pollPending && (int32_t)(millis() - pollAt) >= 0) {
    pollPending = false;
    if (!pausedNow()) canSend(ID_ECU_REQ, FRM_POLL, 8);
  }

  // [1.7.9] Периодический опрос скорости 01 0D удалён (без UDS).
  // Скорость теперь обновляется только по кнопке ОПРОС ЭБУ (вручную).
  if (txState == TX_AWAIT && (int32_t)(millis() - txDeadline) >= 0) {
    txState = TX_IDLE;
    txNextAt = millis() + RETRY_PAUSE;
  }

  lampTick();                        // гибрид ламп: окна РЭ + актуальность статуса
  if (st.recording && flushBuf.length() > 0 && millis() - lastFlush >= FLUSH_INTERVAL) {
    lastFlush = millis();
    flushLog();
  }
  server.handleClient();
}
