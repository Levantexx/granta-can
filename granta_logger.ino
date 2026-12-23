/*
 *  КРУИЗ ГРАНТА v2.0 (mmc_core 2.0-cruiz) — веб-интерфейс по
 *  утверждённому макету: кнопки круиза через ядро, журнал CAN+УДС с
 *  фильтрами, гейты ADA/ADC, УДС-консоль с таблицей «шлём -> ждём» и
 *  инструкцией на странице, OTA с инструкцией.
 *
 *  -----------------------------------------------------------------
 *  mmc_core 2.0-core — Lada Granta FL, круиз-контроль на ESP32-S3 N16R8
 *  -----------------------------------------------------------------
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <FS.h>
#include <LittleFS.h>
#include <driver/twai.h>

#define FW_VERSION     "2.0-cruiz"
#define AP_SSID        "CanGR"
#define AP_PASS        "granta2026"
#define CAN_TX_PIN     GPIO_NUM_16
#define CAN_RX_PIN     GPIO_NUM_17
#define LOG_PATH       "/log.txt"
#define LOG_MAX_BYTES  (1400UL * 1024UL)
#define RAM_LOG_LINES  150
#define FLUSH_INTERVAL 1000
#define FLUSH_SIZE     1500
#define RESP_TIMEOUT   3000       // мс ожидания ответа на запрос
#define RETRY_PAUSE    500        // мс паузы после тишины
#define POLL_PERIOD    1000       // мс период опроса скорости 01 0D
#define ADA_HOLD_MS    600        // длительность "удержания" UP/DOWN, мс
#define FSM_TICK_MS    100        // такт авто-повтора FSM при удержании

WebServer server(80);

// ================= СОСТОЯНИЕ СКЕТЧА =================
struct St {
  bool  sessionOpen = false;
  bool  cruiseMain  = false;
  bool  cruiseSl    = false;
  int   speed    = 0;
  int   setpoint = 0;
  uint8_t lampCc = 0;
  uint8_t lampSl  = 0;
  bool canSeen = false;
  uint32_t ccWinUntil = 0;
  bool     ccBlink    = false;
  uint32_t slWinUntil = 0;
  bool     slBlink    = false;
  uint32_t statusSeenAt = 0;
  bool    recording  = false;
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
uint32_t txPauseUntil = 0;
uint32_t adaHoldUntil = 0;
uint32_t fsmLastTick = 0;

uint32_t rxGarbageTotal = 0;
uint32_t rxGarbageRun   = 0;
uint32_t rxValidTotal   = 0;
uint32_t rxRestartCount = 0;
uint32_t lastRxValidAt  = 0;
uint32_t lastEpNoteAt   = 0;
bool     rxWasBusOff    = false;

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
    if (fsmQHead == fsmQTail) return false;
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

void ramLogPush(const String& line);
void fileLogAppend(const String& line);
void logFrame(const char* tag, uint32_t id, const uint8_t* d, uint8_t len);
void logMsg(const String& msg);
bool canSend(uint32_t id, const uint8_t* d, uint8_t len);
String hex8(uint8_t b);
static bool pausedNow() { return (int32_t)(millis() - txPauseUntil) < 0; }
void twaiRestore(const char* reason);
void canWatchdog();

bool gateAdcOpen = true;
bool adaFilterOn = false;
uint8_t last35d = 0;

// ############################## ЯДРО v1.21 ###############################
static uint8_t hs_phase = 0;          // 0 = готово, 1 = ждём 50 01, 2 = ждём 62 00 90

static inline uint32_t mmc_millis(void) { return millis(); }
bool mmc_tx(uint32_t id, const uint8_t *data, uint8_t len);
bool mmc_rx(uint32_t *id, uint8_t *len, uint8_t *data);

static const uint8_t MMC_TPL_HANDSHAKE1[14] = {
    0x00,0x00,0x00,0x00, 0x07,0xE0, 0x02,0x10,0x01,0xAA,0xAA,0xAA,0xAA,0xAA };
static const uint8_t MMC_TPL_HANDSHAKE2[14] = {
    0x00,0x00,0x00,0x00, 0x07,0xE0, 0x03,0x22,0x00,0x90,0xAA,0xAA,0xAA,0xAA };
static const uint8_t MMC_TPL_CRUISE[14] = {
    0x00,0x00,0x00,0x00, 0x04,0xA2, 0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00 };
static const uint8_t MMC_TPL_CMD30[14] = {
    0x00,0x00,0x00,0x00, 0x07,0xE0, 0x30,0x00,0x00,0x00,0x00,0x00,0x00,0x00 };
static const uint8_t MMC_TPL_HANDSHAKE211[14] = {
    0x00,0x00,0x00,0x00, 0x07,0xE0, 0x02,0x11,0x01,0xAA,0xAA,0xAA,0xAA,0xAA };
static const uint8_t MMC_TPL_UI_0A[14] = {
    0x00,0x00,0x00,0x00, 0x07,0xE0, 0x05,0x2F,0x00,0x0A,0x06,0xFF,0xAA,0xAA };
static const uint8_t MMC_TPL_UI_0D[14] = {
    0x00,0x00,0x00,0x00, 0x07,0xE0, 0x05,0x2F,0x00,0x0D,0x06,0xFF,0xAA,0xAA };
static const uint8_t MMC_TPL_UI_42[14] = {
    0x00,0x00,0x00,0x00, 0x07,0xE0, 0x05,0x2F,0x00,0x42,0x07,0x00,0xAA,0xAA };

typedef struct {
    uint32_t aa8;
    uint32_t aac;
    uint32_t ab0;
    uint32_t ab4;
    uint32_t ab8;
    uint32_t abc;
    uint32_t ac0;
    uint32_t ac4;
    uint32_t ac8;
    uint32_t ad4;
    uint32_t ad8;
    uint32_t ada;
    uint32_t ae0;
    uint32_t ae4;
    uint32_t ae8;
    uint8_t  sched_obj[0xF0];
    uint32_t c2;
    uint8_t  c86;
    uint8_t  c88;
    uint32_t d2c;
    uint32_t dcc;
    uint8_t  dd4[0x48];
    uint8_t  e2c;
    uint8_t  e2d;
    uint32_t e30;
} mmc_g;

static mmc_g G;
static uint32_t mmc_c74_stamp = 0;

#define SCH_WD1_TIMER   0x38
#define SCH_WD1_STAMP   0x3C
#define SCH_SESSION     0x40
#define SCH_WD_ARG      0x44
#define SCH_WD_TARGET   0x8C

static uint32_t schedGet(uint8_t off) { uint32_t v; memcpy(&v, G.sched_obj + off, 4); return v; }
static void schedSet(uint8_t off, uint32_t v) { memcpy(G.sched_obj + off, &v, 4); }

#define MMC_WD_GRACE_MS      3
#define MMC_WD_LIMIT_MS      2000
#define MMC_KEEPALIVE_MS     1000
#define MMC_TOKEN_MS         3000
#define MMC_CMD_POST_BASE    0x400
#define MMC_CMD_BIT2         0x466
#define MMC_CMD_BIT3B        0x465
#define MMC_CMD_BIT3A        0x463
#define MMC_CMD_BIT4         0x462
#define MMC_CMD_WATCHDOG     0x45B
#define MMC_CAN_ID_CMD       0x7E0
#define MMC_CAN_ID_CRUISE    0x4A2
#define MMC_FSM_OFF          0
#define MMC_FSM_PRESSED      1
#define MMC_FSM_RELEASE      2

static inline uint32_t mmc_license_state(void) { return 1; }
static inline uint32_t mmc_demo_state(void)    { return 0; }

void mmc_on_cmd(uint32_t handle, uint16_t cmd, uint32_t arg);

static void mmc_post_cmd(uint32_t handle, uint16_t cmd, uint32_t arg, uint32_t z) {
    (void)z;
    mmc_on_cmd(handle, cmd, arg);
}

static void mmc_bit_dispatch(const uint8_t *ev) {
    uint32_t bit, mir;
    bit = (ev[0x08] >> 4) & 1u;
    mir = G.abc;
    if (mir != bit) { mmc_post_cmd(G.d2c, MMC_CMD_BIT4, bit, 0); G.abc = bit; }
    bit = (ev[0x09] >> 3) & 1u;
    mir = G.ab8;
    if (mir != bit) { mmc_post_cmd(G.d2c, MMC_CMD_BIT3A, bit, 0); G.ab8 = bit; }
    if (ev[0x35] == 0x0D) {
        bit = (ev[0x08] >> 3) & 1u;
        mir = G.ab4;
        if (mir != bit) { mmc_post_cmd(G.d2c, MMC_CMD_BIT3B, bit, 0); G.ab4 = bit; }
    }
    bit = (ev[0x08] >> 2) & 1u;
    mir = G.ab0;
    if (mir != bit) { mmc_post_cmd(G.d2c, MMC_CMD_BIT2, bit, 0); G.ab0 = bit; }
}

static uint8_t mmc_fsm_state = MMC_FSM_OFF;
static inline uint8_t fsm_state(void) { return mmc_fsm_state; }
void mmc_post_event(uint32_t arg);

static void mmc_fsm_run(uint32_t arg) {
    switch (mmc_fsm_state) {
    case MMC_FSM_OFF:
        mmc_fsm_state = MMC_FSM_PRESSED;
        G.abc = 1;
        if ((G.ada & 3) != 0) { G.ad8 ^= 8; mmc_post_event(arg); }
        else mmc_post_event(arg);
        break;
    case MMC_FSM_PRESSED:
        if ((G.ada & 3) != 0) { G.ad8 ^= 8; mmc_post_event(arg); }
        else { mmc_fsm_state = MMC_FSM_RELEASE; mmc_post_event(arg); }
        break;
    case MMC_FSM_RELEASE:
        if ((G.ada & 3) != 0) { G.ad8 ^= 8; mmc_post_event(arg); }
        else { mmc_fsm_state = MMC_FSM_OFF; mmc_post_event(arg); }
        break;
    default:
        mmc_fsm_state = MMC_FSM_OFF;
        mmc_post_event(arg);
        break;
    }
}

static uint32_t mmc_sched_last_keepalive;
static uint8_t mmc_cruise_status(void) { return (uint8_t)G.ad4; }

static void mmc_scheduler_step(void) {
    uint32_t now = mmc_millis();

    if (schedGet(SCH_SESSION) != 0) {
        uint32_t t = now - schedGet(SCH_WD1_STAMP);
        if (t > MMC_WD_GRACE_MS && (t - MMC_WD_GRACE_MS) > MMC_WD_LIMIT_MS) {
            mmc_post_cmd(schedGet(SCH_WD_TARGET), MMC_CMD_WATCHDOG, 0, 0);
            mmc_post_cmd(schedGet(SCH_WD_TARGET), MMC_CMD_WATCHDOG, schedGet(SCH_WD_ARG), 0);
            schedSet(SCH_SESSION, 0);
            logMsg("ЯДРО: вотчдог №1 сработал, сессия сброшена");
        }
    }
    if (G.ae0 != 0) {
        uint32_t t = now - G.ae4;
        if (t > MMC_WD_GRACE_MS && (t - MMC_WD_GRACE_MS) > MMC_WD_LIMIT_MS)
            G.ae0 = MMC_WD_LIMIT_MS;
    }
    if (mmc_c74_stamp != 0 && now - mmc_c74_stamp > MMC_WD_LIMIT_MS) mmc_c74_stamp = 0;

    if (now - mmc_sched_last_keepalive >= G.aa8) {
        mmc_sched_last_keepalive = now;
        mmc_tx(MMC_CAN_ID_CMD, MMC_TPL_HANDSHAKE1 + 6, 8);
    }
    if (now - mmc_sched_last_token >= G.aac) {
        mmc_sched_last_token = now;
        uint8_t frame[8];
        memcpy(frame, MMC_TPL_CRUISE + 6, 8);
        uint8_t status = mmc_cruise_status();
        frame[1] = status;
        frame[2] = (uint8_t)G.ad8;
        frame[3] = (uint8_t)((status & 0x0F) | ((G.c2 & 0x0F) << 4));
        frame[4] = G.c88;
        mmc_tx(MMC_CAN_ID_CRUISE, frame, 8);
        G.c2++;
        G.c86 = (uint8_t)G.ad8;
    }
    if (G.abc != 0 && fsm_state() == MMC_FSM_OFF && (G.ad8 & 0xC0) == 0)
        G.abc = 0;
}

static void mmc_hs_ack_old(void);                     // больше не вызывается

static void check_handshake(const uint8_t* d, uint8_t len) {
    if (hs_phase == 1 && len >= 3 && d[1] == 0x50 && d[2] == 0x01) {
        hs_phase = 2;
        mmc_handshake_step2();
        logMsg("РУКОПОЖАТИЕ: шаг 1 подтверждён (50 01), отправляем шаг 2");
    } else if (hs_phase == 2 && len >= 4 && d[1] == 0x62 && d[2] == 0x00 && d[3] == 0x90) {
        hs_phase = 0;
        st.sessionOpen = true;
        schedSet(SCH_SESSION, 1);
        schedSet(SCH_WD1_STAMP, millis());
        logMsg("РУКОПОЖАТИЕ: шаг 2 подтверждён (62 00 90), сессия открыта");
    }
}

static void mmc_handshake_step1(void) {
    if (hs_phase != 0) return;
    if (G.dcc == 0) return;
    static uint8_t hs_ctx[0x90];
    memcpy(hs_ctx + 0x6C + 0x0E, MMC_TPL_HANDSHAKE1, 14);
    mmc_tx(MMC_CAN_ID_CMD, hs_ctx + 0x6C + 0x0E + 6, 8);
    hs_phase = 1;
}

static void mmc_handshake_step2(void) {
    if (hs_phase != 2) return;
    static uint8_t hs_ctx[0x90];
    memcpy(hs_ctx + 0x6C + 0x0E, MMC_TPL_HANDSHAKE2, 14);
    mmc_tx(MMC_CAN_ID_CMD, hs_ctx + 0x6C + 0x0E + 6, 8);
    hs_phase = 2;
}

static void mmc_rx_dispatch(void) {
    uint32_t id; uint8_t len; uint8_t data[8];
    if (!mmc_rx(&id, &len, data)) return;
    if (len < 1) return;
    if (id == 0x7E8) {
        if (hs_phase) { check_handshake(data, len); }
        else {
            if (len >= 3 && data[1] == 0x42) mmc_status_update(data);
        }
    } else if (id == 0x4A2) {
        // отражение круиз-кадра — в DLL не обрабатывается отдельно
    }
    rxQPush(id, len, data);
}

void mmc_hs_ack_old(void) {
    mmc_c74_stamp = 0;
    if (!st.sessionOpen) {
        st.sessionOpen = true;
        if (st.fsm < 1) st.fsm = 1;
        logMsg("РУКОПОЖАТИЕ ПОДТВЕРЖДЕНО (7E8)");
    }
    schedSet(SCH_SESSION, 1);
    schedSet(SCH_WD1_STAMP, millis());
}

void mmc_status_update(const uint8_t *data) {
    G.e2c = data[1];
    G.e2d = data[2];
    if (data[0] == 0x42) {
        G.ad4 = data[2];
        st.canSeen = true;
        st.statusSeenAt = millis();
        st.lampCc = (data[2] & 0x01) ? ((data[2] & 0x02) ? 3 : 1) : 0;
        st.lampSl = (data[2] & 0x04) ? ((data[2] & 0x08) ? 2 : 1) : 0;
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

// ###################### КОНЕЦ ЯДРА / СКЕТЧ-ТРАНСПОРТ #####################

static const uint32_t ID_ECU_REQ = 0x7E0;
static const uint32_t ID_ECU_RSP = 0x7E8;
static const uint32_t ID_LAMPS   = 0x35D;
static const uint32_t ID_EXTRA   = 0x4A2;

static const uint8_t FRM_HANDSHAKE[8] = {0x02,0x10,0x03,0x00,0x00,0x00,0x00,0x00};
static const uint8_t FRM_POLL[8]      = {0x02,0x01,0x0D,0x00,0x00,0x00,0x00,0x00};

bool canSend(uint32_t id, const uint8_t* d, uint8_t len) {
    if (len == 0) return false;
    if (id == 0x4A2 && !gateAdcOpen) {
        char line[80];
        snprintf(line, sizeof(line), "%lu [ГЕЙТ] ADC закрыт — 4A2 отброшен",
                 (unsigned long)millis());
        ramLogPush(String(line));
        return false;
    }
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
    char line[80];
    snprintf(line, sizeof(line), "%lu [ЯДРО] cmd=0x%03X arg=%lu h=%08lX",
             (unsigned long)millis(), (unsigned)cmd, (unsigned long)arg,
             (unsigned long)handle);
    ramLogPush(String(line));
    fileLogAppend(String(line));
}

void mmc_post_event(uint32_t arg) {
    char line[80];
    snprintf(line, sizeof(line), "%lu [FSM] arg=%lu fsm=%u ad8=%02X abc=%lu",
             (unsigned long)millis(), (unsigned long)arg,
             (unsigned)mmc_fsm_state, (unsigned)(G.ad8 & 0xFF),
             (unsigned long)G.abc);
    ramLogPush(String(line));
    fileLogAppend(String(line));
}

// ================= АВТОТЕСТ v2.1 =================
enum AutoTestPhase : uint8_t {
  AT_IDLE = 0, AT_CTRL, AT_SILENCE, AT_HANDSHAKE, AT_CMD1, AT_CMD2_0, AT_CMD2_1, AT_RESUME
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
  f[1] = x;
  char buf[110];
  snprintf(buf, sizeof(buf), "АВТОТЕСТ: TX %s X=%02X: %02X %02X %02X %02X %02X %02X %02X %02X",
           tag, x, f[0],f[1],f[2],f[3],f[4],f[5],f[6],f[7]);
  logMsg(String(buf));
  canSend(0x7E0, f, 8);
}

void autoTestStart() {
  if (atPhase != AT_IDLE) return;
  atPhase = AT_CTRL; atHsStep = 0; atT = millis();
  txPauseUntil = 0;
  atSet("СТАРТ: контрольный кусок 5 с");
  logMsg("=== АВТОТЕСТ v2.1: СТАРТ (заводской протокол) ===");
}

void handleAutoTest() {
  if (atPhase == AT_IDLE) return;
  uint32_t dt = millis() - atT;
  switch (atPhase) {
  case AT_CTRL:
    if (dt >= 5000) {
      txPauseUntil = millis() + 45000;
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
  case AT_HANDSHAKE:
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
    txPauseUntil = 0;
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
  if (pci == 3) {
    uint8_t fs = d[0] & 0x0F;
    if (fs == 1) {
      waitCount++;
      txDeadline = millis() + 2000;
      st.lastErr = "ЭБУ: WAIT (STmin " + String(d[2]) + " мс)";
      if (waitCount >= 4)
        st.lastErr = "ЭБУ держит WAIT x" + String(waitCount) + " — выключи зажигание на 30 с";
    } else if (fs == 0) {
      st.lastErr = "ЭБУ: CTS (BS=" + hex8(d[1]) + " STmin " + String(d[2]) + " мс)";
    } else {
      st.lastErr = "ЭБУ: Overflow";
    }
    return;
  }
  if (pci != 0) return;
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
  } else if (n >= 1 && p[0] == 0x71) {
    String sb = "";
    for (uint8_t k = 1; k < n && k < 8; k++) sb += hex8(p[k]) + " ";
    st.e2c = "71";
    st.lastErr = "РУТИНА ОТВЕТ: 71 " + sb;
    txState = TX_IDLE;
    txNextAt = millis() + RETRY_PAUSE;
  } else if (n >= 1 && p[0] == 0x54) {
    st.e2c = "54";
    st.lastErr = "DTC СТЁРТЫ (54)";
    txState = TX_IDLE;
    txNextAt = millis() + RETRY_PAUSE;
  } else if (n >= 3 && p[0] == 0x62 && p[1] == 0x00 && p[2] == 0x90) {
    String vin = "";
    for (uint8_t k = 3; k < n; k++) if (p[k] >= 0x20 && p[k] < 0x7F) vin += char(p[k]);
    st.e2c = "62";
    st.e2d = hex8(n);
    st.lastErr = "VIN: " + vin;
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
    last35d = rx.data[6];
  }
  rxQPush(rx.identifier, rx.data_length_code, rx.data);
}

void canTask() {
  twai_message_t rx;
  while (twai_receive(&rx, 0) == ESP_OK)
    rxProcess(rx);
}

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

void canWatchdog() {
  twai_status_info_t si;
  if (twai_get_status_info(&si) != ESP_OK) return;
  if (si.state == TWAI_STATE_BUS_OFF) {
    if (!rxWasBusOff) {
      logMsg("[RX] bus-off — запускаю восстановление");
      rxWasBusOff = true;
    }
    twai_initiate_recovery();
    return;
  }
  if (rxWasBusOff && si.state == TWAI_STATE_STOPPED) {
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
<!DOCTYPE html><html lang="ru"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Круиз Гранта %VER%</title><style>
body{background:#111;color:#ddd;font-family:sans-serif;margin:12px;font-size:15px}
.card{background:#1d1d1d;border-radius:10px;padding:12px;margin-bottom:12px}
h1{color:#fff;font-size:22px;margin:2px 0 4px}
h2{color:#fff;font-size:16px;margin:0 0 8px}
b{color:#fff}
.pill{background:#444;border-radius:12px;padding:2px 10px;color:#fff;font-weight:bold}
.sub{color:#888;font-size:12px}
.note{color:#e8c020;font-size:12px;margin-top:8px}
.inst{color:#9a9a9a;font-size:12px;line-height:1.5;margin-top:10px}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(96px,1fr));gap:8px}
button{background:#2a2a2a;color:#eee;border:1px solid #555;border-radius:8px; padding:12px 6px;font-size:15px;font-weight:bold;cursor:pointer;min-height:46px}
button:active{background:#3a5a3a}
button.act{background:#2ecc71;color:#111;border-color:#2ecc71}
button.danger{border-color:#a33;color:#faa}
.lamps{display:flex;gap:18px;margin-top:8px;justify-content:center}
.lampwrap{display:flex;flex-direction:column;align-items:center;gap:4px}
.lamp{width:64px;height:40px;border-radius:8px;border:2px solid #555;background:#222; color:#ddd;font-weight:bold;font-size:18px;display:flex;align-items:center;justify-content:center}
.lamp.yel{background:#e8c020;border-color:#e8c020;color:#111}
.lamp.grn{background:#2ecc71;border-color:#2ecc71;color:#111}
.lamp.blink{animation:bl .8s steps(2,start) infinite}
@keyframes bl{50%{opacity:.15}}
.lamlbl{font-size:11px;color:#999}
table{width:100%;border-collapse:collapse;font-size:12px;font-family:monospace}
th{color:#888;text-align:left;font-weight:normal;border-bottom:1px solid #333;padding:4px 4px}
td{padding:4px;white-space:nowrap;vertical-align:top}
td.mono{color:#6cf}
td.wait{color:#8f8}
.status{display:flex;flex-wrap:wrap;gap:8px;font-size:13px;margin-top:6px}
.status span{background:#262626;border-radius:6px;padding:3px 8px}
a{color:#6cf;text-decoration:none}
.row{display:flex;gap:8px;align-items:center;flex-wrap:wrap;margin-top:8px}
#log{background:#0d0d0d;border-radius:8px;padding:8px;margin-top:8px;font-family:monospace; font-size:12px;line-height:1.5;height:220px;overflow-y:auto;white-space:pre-wrap;color:lime}
.err{color:#ff5555;font-weight:bold;min-height:18px;font-size:13px;margin-top:6px}
input{background:#111;color:#eee;border:1px solid #444;border-radius:6px;padding:6px;font-size:13px}
</style></head><body>

<h1>Круиз Гранта <span class="pill">%VER%</span></h1>
<div class="sub">Lada Granta FL · круиз-контроль</div>

<div class="card">
 <h2>Статус</h2>
 <div class="status">
  <span>сеанс: <b id="sess">--</b></span>
  <span>скорость: <b id="spd">0</b> км/ч</span>
  <span>уставка: <b id="set">0</b></span>
  <span>RX валидных: <b id="rxv">0</b></span>
  <span>мусорных: <b id="rxg">0</b></span>
  <span>рестартов: <b id="rxr">0</b></span>
 </div>
 <div class="lamps">
  <div class="lampwrap"><div class="lamp" id="lampQ">?</div><div class="lamlbl">нет данных CAN</div></div>
  <div class="lampwrap"><div class="lamp" id="lampCc">CC</div><div class="lamlbl" id="lblCc">круиз-контроль</div></div>
  <div class="lampwrap"><div class="lamp" id="lampSl">SL</div><div class="lamlbl" id="lblSl">ограничитель</div></div>
 </div>
 <div class="err" id="err"></div>
 <div class="note">Лампы — только от статуса ЭБУ (7E8, тип 0x42). Мигание — окно ожидания 5 с по РЭ; тишина ЭБУ 3 с — «?».</div>
</div>

<div class="card">
 <h2>Круиз-контроль — кнопки (FSM 0xFA1/0xFA2/0xFA3)</h2>
 <div class="grid">
  <button class="danger" onclick="b('OFF')">OFF</button>
  <button onclick="b('SET')">CC · SET</button>
  <button onclick="b('SETSL')">SL · LIMIT</button>
  <button onclick="b('UP')">UP +1</button>
  <button onclick="b('DOWN')">DOWN −1</button>
 </div>
 <div class="sub" style="margin-top:8px">
  CC — цикл FSM 0→1→2 (круиз→ограничитель→выкл). UP/DOWN — удержание 600 мс, биты 0x80/0x40 в ad8. Кнопки уходят в шину кадром 0x4A2, как в DLL.
 </div>
</div>

<div class="card">
 <h2>Журнал CAN и УДС</h2>
 <div class="row">
  <button id="fAll"  class="act" onclick="setFlt('all')">ВСЁ</button>
  <button id="f4a2"  onclick="setFlt('4a2')">4A2</button>
  <button id="f35d"  onclick="setFlt('35d')">35D</button>
  <button id="fuds"  onclick="setFlt('uds')">УДС</button>
 </div>
 <div class="row">
  <button id="mFull" onclick="rec('full')">ПОЛНЫЙ ДАМП</button>
  <button id="mCr"   onclick="rec('cruise')">ТОЛЬКО КРУИЗ</button>
 </div>
 <div id="log"></div>
 <div class="status">
  <span>запись: <b id="recs">ВЫКЛ</b></span>
  <span>режим: <b id="mode">ПОЛНЫЙ ДАМП</b></span>
  <span>память: свободно <b id="mem">?</b> из <b id="memt">?</b> КБ</span>
 </div>
 <div class="grid" style="margin-top:10px">
  <button class="act" onclick="rec('start')">СТАРТ ЗАПИСИ</button>
  <button class="danger" onclick="rec('stop')">СТОП</button>
  <button onclick="rec('clear')">ОЧИСТИТЬ</button>
  <button onclick="location.href='/log'">СКАЧАТЬ ЖУРНАЛ</button>
 </div>
 <div class="sub" style="margin-top:6px">«ТОЛЬКО КРУИЗ» — в файл пишутся кадры 4A2 (TX) и 35D (RX, статус ЭБУ). «СКАЧАТЬ» останавливает запись и отдаёт файл mmc_log.txt.</div>
</div>

<div class="card">
 <h2>Гейты (из DLL)</h2>
 <div class="grid">
  <button id="gAda" onclick="gate('ada')" data-v="0">ADA-ФИЛЬТР ВЫКЛ</button>
  <button id="gAdc" class="act" onclick="gate('adc')" data-v="1">ГЕЙТ ADC ОТКРЫТ</button>
 </div>
 <div class="sub" style="margin-top:8px">
  ADA-фильтр — при проблемном статусе ЭБУ (35D, биты 0xC0) кнопки не отправляются.
  Гейт ADC — разрешение отправки круиз-кадра 0x4A2.
  По умолчанию: фильтр выключен, гейт открыт.
 </div>
</div>

<div class="card">
 <h2>УДС-команды (7E0 → 7E8)</h2>
 <table>
  <tr><th>кнопка</th><th>шлём</th><th>ждём</th><th></th></tr>
  <tr><td><button onclick="uds('session')">СЕАНС</button></td><td class="mono">02 10 01</td><td class="wait">50 01</td></tr>
  <tr><td><button onclick="uds('reset')">СБРОС</button></td><td class="mono">02 11 01</td><td class="wait">51 01</td></tr>
  <tr><td><button onclick="uds('cc_on')">КРУИЗ ВКЛ</button></td><td class="mono">05 2F 00 0A 06 FF</td><td class="wait">71 00 0A</td></tr>
  <tr><td><button onclick="uds('cc_off')">КРУИЗ ВЫКЛ</button></td><td class="mono">05 2F 00 0A 00 00</td><td class="wait">71 00 0A</td></tr>
  <tr><td><button onclick="uds('lim_on')">LIMIT ВКЛ</button></td><td class="mono">05 2F 00 0D 06 FF</td><td class="wait">71 00 0D</td></tr>
  <tr><td><button onclick="uds('lim_off')">LIMIT ВЫКЛ</button></td><td class="mono">05 2F 00 0D 00 00</td><td class="wait">71 00 0D</td></tr>
  <tr><td><button onclick="uds('rt42')">РУТИНА</button></td><td class="mono">05 2F 00 42 07 00</td><td class="wait">71 00 42</td></tr>
  <tr><td><button onclick="uds('dtc')">СТЕРЕТЬ DTC</button></td><td class="mono">04 14 FF FF FF ×3 блока</td><td class="wait">54</td></tr>
  <tr><td><button onclick="uds('read')">ЧТЕНИЕ VIN</button></td><td class="mono">03 22 00 90</td><td class="wait">62 00 90 + VIN</td></tr>
 </table>
 <div class="note">Привязка рутин 000A/000D к круизу/ограничителю — интерпретация пары вкл/выкл из DLL; подтвердится на машине.</div>
 <div class="inst">
  Как читать ответы. Каждая кнопка шлёт ISO-TP одиночный кадр на 7E0 (02 10 01 = длина 2, сервис 10, код 01),
  ответ приходит с 7E8: положительный — тот же сервис +1 (10→50, 11→51, 2F→71, 14→54, 22→62),
  отрицательный — 7F сервис код-причины (0x31 «команда не поддерживается», 0x22 «условие не выполнено»).
  СЕАНС открывает диагностический сеанс — без него ЭБУ игнорирует остальные команды.
  СБРОС — перезагрузка ЭБУ; в DLL шлётся фоном каждые 500 мс при закрытых гейтах, здесь кнопкой вручную.
  КРУИЗ/LIMIT — RoutineControl 2F на рутины 000A/000D: 06FF — включить, 0000 — выключить.
  РУТИНА 0042 0700 — шаблон из DLL, семантика неизвестна: проверка, отвечает ли ЭБУ на 2F с этим ID.
  DTC — очистка памяти ошибок на трёх адресах (7E0, 7E3, 7E5), как в DLL.
  ЧТЕНИЕ 22 0090 — почти наверняка VIN: в ответе 17 байт ASCII.
  Все запросы и ответы видны в журнале под фильтром УДС (строки 7E0/7E8).
 </div>
</div>

<div class="card">
 <h2>OTA-прошивка</h2>
 <form method="POST" action="/ota" enctype="multipart/form-data" class="row">
  <input type="file" name="firmware" accept=".bin">
  <button type="submit" class="act">ПРОШИТЬ</button>
 </form>
 <div class="inst">
  Как прошивать: подключись к Wi-Fi точке доступа этого устройства и открой эту страницу в браузере.
  Выбери файл .bin (сборка для ESP32-S3) и нажми ПРОШИТЬ. Во время приёма прошивки запись журнала
  останавливается; после загрузки плата сама перезагрузится (~30 с), и версия в шапке сменится.
  Не выключай питание до завершения — прерванная прошивка потребует перепрошивки по USB.
 </div>
</div>

<div class="card">
 <h2>Состояние кнопок (для сверки с DLL)</h2>
 <div class="status">
  <span>fsmc: <b id="fsmc">0</b></span>
  <span>ad8: <b id="ad8">0x0</b></span>
  <span>ad4: <b id="ad4">0</b></span>
  <span>abc: <b id="abc">0</b></span>
  <span>c86: <b id="c86">0</b></span>
  <span>c87: <b id="c87">0</b></span>
  <span>c88: <b id="c88">0</b></span>
  <span>c2: <b id="c2">0</b></span>
  <span>35D байт6: <b id="u35d">0x0</b></span>
 </div>
 <div class="sub" style="margin-top:6px">fsmc — состояние FSM кнопки (0 idle / 1 нажата / 2 отпущена); ad8 — байт состояния кнопок; строки [ЯДРО] cmd=0x4xx и [FSM] в журнале — посты команд и события FSM.</div>
</div>

<script>
var flt='all', lastTail='';
function b(x){fetch('/btn?b='+x).then(r=>r.json()).then(refresh)}
function uds(c){fetch('/uds?c='+c).then(r=>r.json()).then(refresh)}
function gate(k,v){fetch('/gate?k='+k+'&v='+document.getElementById(k=='ada'?'gAda':'gAdc').getAttribute('data-v')).then(r=>r.json()).then(refresh)}
function rec(x){fetch('/rec?act='+x).then(r=>r.json()).then(refresh)}
function setFlt(x){flt=x;['all','4a2','35d','uds'].forEach(function(k){ document.getElementById(k=='all'?'fAll':k=='4a2'?'f4a2':k=='35d'?'f35d':'fuds').className=(flt==k?'act':'');}); applyLog();}
function applyLog(){
 var out='', ls=lastTail.split('\n');
 for(var i=0;i<ls.length;i++){
  var L=ls[i]; if(!L) continue;
  var show=(flt=='all');
  if(!show){ if(flt=='4a2') show=L.indexOf('4A2:')>=0;
   else if(flt=='35d') show=L.indexOf('35D:')>=0;
   else if(flt=='uds') show=(L.indexOf('7E0:')>=0||L.indexOf('7E8:')>=0||L.indexOf('[УДС]')>=0);
  }
  if(show) out+=L+'\n';
 }
 document.getElementById('log').textContent=out;
 var el=document.getElementById('log'); el.scrollTop=el.scrollHeight;
}
function refresh(j){
 document.getElementById('sess').textContent=j.can?'открыт':'--';
 document.getElementById('spd').textContent=j.spd;
 document.getElementById('set').textContent=j.set;
 document.getElementById('rxv').textContent=j.rxv;
 document.getElementById('rxg').textContent=j.rxg;
 document.getElementById('rxr').textContent=j.rxr;
 var q=document.getElementById('lampQ'),eC=document.getElementById('lampCc'),eS=document.getElementById('lampSl');
 var lC=document.getElementById('lblCc'),lS=document.getElementById('lblSl');
 if(!j.can){q.style.opacity=.25;eC.className='lamp';eS.className='lamp'; lC.textContent='круиз-контроль';lS.textContent='ограничитель';}
 else{q.style.opacity=1;
  eC.className='lamp'+(j.cc==1?' yel':j.cc==3?' grn':'')+(j.ccb?' blink':'');
  eS.className='lamp'+(j.slv==1?' yel':j.slv==2?' grn':'')+(j.slb?' blink':'');
  lC.textContent=j.cc==3?'круиз: активен':j.cc==1?'круиз: включен':'круиз-контроль';
  lS.textContent=j.slv==2?'ограничитель: активен':j.slv==1?'ограничитель: включен':'ограничитель';}
 document.getElementById('fsmc').textContent=j.fsmc;
 document.getElementById('ad4').textContent=j.ad4;
 document.getElementById('ad8').textContent=j.ad8;
 document.getElementById('abc').textContent=j.abc;
 document.getElementById('c86').textContent=j.c86;
 document.getElementById('c87').textContent=j.c87;
 document.getElementById('c88').textContent=j.c88;
 document.getElementById('c2').textContent=j.c2;
 document.getElementById('u35d').textContent=j.u35d;
 document.getElementById('err').textContent=j.err;
 document.getElementById('recs').textContent=j.rec?'ЗАПИСЬ':'ВЫКЛ';
 document.getElementById('mode').textContent=j.mode?'ПОЛНЫЙ ДАМП':'ТОЛЬКО КРУИЗ';
 document.getElementById('mFull').className=j.mode?'act':'';
 document.getElementById('mCr').className=j.mode?'':'act';
 document.getElementById('mem').textContent=j.mem;
 document.getElementById('memt').textContent=j.memt;
 var gA=document.getElementById('gAda'),gC=document.getElementById('gAdc');
 gA.textContent=j.gAda?'ADA-ФИЛЬТР ВКЛ':'ADA-ФИЛЬТР ВЫКЛ';
 gA.className=j.gAda?'act':'';
 gC.textContent=j.gAdc?'ГЕЙТ ADC ОТКРЫТ':'ГЕЙТ ADC ЗАКРЫТ';
 gC.className=j.gAdc?'act':'';
 gA.setAttribute('data-v',j.gAda?0:1);
 gC.setAttribute('data-v',j.gAdc?0:1);
 lastTail=j.tail; applyLog();
}
setInterval(function(){fetch('/api').then(function(r){return r.json()}).then(refresh).catch(function(){})},1000);
fetch('/api').then(function(r){return r.json()}).then(refresh);
</script>
</body></html>
)HTML;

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
  out += "\"fsm":" + String(st.fsm) + ",";
  out += "\"fsmc":" + String(mmc_fsm_state) + ",";
  out += "\"ad4":" + String(G.ad4) + ",";
  out += "\"abc":" + String(G.abc) + ",";
  out += "\"c86":" + String(G.c86) + ",";
  out += "\"c87":" + String(c87v) + ",";
  out += "\"c88":" + String(G.c88) + ",";
  out += "\"c2":" + String(G.c2 & 0xFFFF) + ",";
  out += "\"can":" + String(st.canSeen ? 1 : 0) + ",";
  out += "\"cc":" + String(st.lampCc) + ",";
  out += "\"ccb":" + String(st.ccBlink ? 1 : 0) + ",";
  out += "\"slv":" + String(st.lampSl) + ",";
  out += "\"slb":" + String(st.slBlink ? 1 : 0) + ",";
  out += "\"spd":" + String(st.speed) + ",";
  out += "\"set":" + String(st.setpoint) + ",";
  out += "\"gAda":" + String(adaFilterOn ? 1 : 0) + ",";
  out += "\"gAdc":" + String(gateAdcOpen ? 1 : 0) + ",";
  out += "\"u35d":\"0x" + jsonEscape(hex8(last35d)) + "\",";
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
  out += "\"err\":\"" + jsonEscape(st.lastErr) + "\",";
  out += "\"tail\":\"" + jsonEscape(tail) + "\"}";
}

void handleRoot() {
  String p = PAGE;
  p.replace("%VER%", FW_VERSION);
  server.send(200, "text/html; charset=utf-8", p);
}

void handleApi() {
  String j; buildApi(j);
  server.send(200, "application/json; charset=utf-8", j);
}

void handleBtn() {
  String b = server.arg("b");
  if (adaFilterOn && (last35d & 0xC0) != 0) {
    st.lastErr = "ADA-фильтр: ЭБУ 35D 0x" + hex8(last35d) + " — кнопка не отправлена";
    String j; buildApi(j);
    server.send(200, "application/json; charset=utf-8", j);
    return;
  }
  if (b == "SET") {
    if (st.cruiseMain && st.speed > 0) st.setpoint = st.speed;
    if (st.canSeen) {
      if (st.speed > 0 && st.speed < 40) {
        st.ccWinUntil = 0; st.ccBlink = true;
        logMsg("КП: условия активации не выполнены (<40), мигание жёлтым");
      } else {
        st.ccWinUntil = millis() + 5000;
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
    G.ada = 3;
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
    st.ccWinUntil = 0; st.ccBlink = false;
    st.slWinUntil = 0; st.slBlink = false;
    fsmQPush(5);
    logMsg("КНОПКА OFF");
  }
  String j; buildApi(j);
  server.send(200, "application/json; charset=utf-8", j);
}

static void udsSend(const uint8_t* f, const char* name) {
  logMsg(String("[УДС] ") + name + " -> 7E0");
  canSend(ID_ECU_REQ, f, 8);
  txState = TX_AWAIT;
  txDeadline = millis() + RESP_TIMEOUT;
  waitCount = 0;
  st.idCmd = String(name);
}

void handleUds() {
  String c = server.arg("c");
  if (c == "session") { static const uint8_t F[8] = {0x02,0x10,0x01,0,0,0,0,0}; udsSend(F, "СЕАНС 10 01"); }
  else if (c == "reset") { static const uint8_t F[8] = {0x02,0x11,0x01,0,0,0,0,0}; udsSend(F, "СБРОС 11 01"); }
  else if (c == "cc_on") { static const uint8_t F[8] = {0x05,0x2F,0x00,0x0A,0x06,0xFF,0,0}; udsSend(F, "КРУИЗ ВКЛ 2F 000A"); }
  else if (c == "cc_off") { static const uint8_t F[8] = {0x05,0x2F,0x00,0x0A,0x00,0x00,0,0}; udsSend(F, "КРУИЗ ВЫКЛ 2F 000A"); }
  else if (c == "lim_on") { static const uint8_t F[8] = {0x05,0x2F,0x00,0x0D,0x06,0xFF,0,0}; udsSend(F, "LIMIT ВКЛ 2F 000D"); }
  else if (c == "lim_off") { static const uint8_t F[8] = {0x05,0x2F,0x00,0x0D,0x00,0x00,0,0}; udsSend(F, "LIMIT ВЫКЛ 2F 000D"); }
  else if (c == "rt42") { static const uint8_t F[8] = {0x05,0x2F,0x00,0x42,0x07,0x00,0,0}; udsSend(F, "РУТИНА 2F 0042 0700"); }
  else if (c == "dtc") {
    static const uint8_t F[8] = {0x04,0x14,0xFF,0xFF,0xFF,0,0,0};
    static const uint32_t T[3] = {0x7E0, 0x7E3, 0x7E5};
    for (int i = 0; i < 3; i++) {
      logMsg(String("[УДС] DTC -> ") + (T[i] == 0x7E0 ? "7E0" : (T[i] == 0x7E3 ? "7E3" : "7E5"));
      canSend(T[i], F, 8);
    }
    txState = TX_AWAIT; txDeadline = millis() + RESP_TIMEOUT; st.idCmd = "14 FFFFFF";
  }
  else if (c == "read") { static const uint8_t F[8] = {0x03,0x22,0x00,0x90,0,0,0,0}; udsSend(F, "ЧТЕНИЕ 22 0090"); }
  String j; buildApi(j);
  server.send(200, "application/json; charset=utf-8", j);
}

void handleGate() {
  String k = server.arg("k");
  String v = server.arg("v");
  bool on = (v == "1");
  if (k == "ada") {
    adaFilterOn = on;
    logMsg(String("[ГЕЙТ] ADA-фильтр ") + (on ? "ВКЛ — проблемный статус ЭБУ блокирует кнопки" : "ВЫКЛ"));
  } else if (k == "adc") {
    gateAdcOpen = on;
    logMsg(String("[ГЕЙТ] ADC ") + (on ? "ОТКРЫТ — 4A2 отправляется" : "ЗАКРЫТ — 4A2 блокирован"));
  }
  String j; buildApi(j);
  server.send(200, "application/json; charset=utf-8", j);
}

void handleRec() {
  String a = server.arg("act");
  if (a == "start") { logStartRecording(); if (st.recording) logMsg(st.modeFull ? "ЗАПИСЬ СТАРТ | ПОЛНЫЙ ДАМП" : "ЗАПИСЬ СТАРТ | ТОЛЬКО КРУИЗ"); }
  else if (a == "stop") { logStopRecording(); logMsg("ЗАПИСЬ СТОП"); }
  else if (a == "full")   { st.modeFull = true; }
  else if (a == "cruise") { st.modeFull = false; }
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
  server.on("/uds", HTTP_GET, handleUds);
  server.on("/gate", HTTP_GET, handleGate);
  server.on("/rec", HTTP_GET, handleRec);
  server.on("/log", HTTP_GET, handleLogDownload);
  server.on("/ota", HTTP_GET, handleOtaGet);
  server.on("/ota", HTTP_POST, []() {
    server.send(200, "text/html; charset=utf-8",
      "<p>Прошивка принята, плата перезагружается...</p>");
  }, handleOtaUpload);
  server.begin();
}

static void lampTick() {
  uint32_t now = millis();
  if (st.ccWinUntil != 0 && (int32_t)(now - st.ccWinUntil) >= 0) {
    st.ccWinUntil = 0;
    if (!st.ccBlink) { st.ccBlink = true; logMsg("КП: КК не подтверждён за 5 с — мигание жёлтым (РЭ)"); }
  }
  if (st.slWinUntil != 0 && (int32_t)(now - st.slWinUntil) >= 0) {
    st.slWinUntil = 0;
    if (!st.slBlink) { st.slBlink = true; logMsg("КП: SL не подтверждён за 5 с — мигание жёлтым (РЭ)"); }
  }
  if (st.canSeen && now - st.statusSeenAt > 3000) {
    st.canSeen = false; st.lampCc = 0; st.lampSl = 0;
    st.ccWinUntil = 0; st.ccBlink = false;
    st.slWinUntil = 0; st.slBlink = false;
    logMsg("КП: статуса ЭБУ нет 3 с — индикация «?»");
  }
}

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
    uint32_t alertsOn = 0;
    twai_reconfigure_alerts(TWAI_ALERT_BUS_OFF | TWAI_ALERT_ERR_PASS | TWAI_ALERT_BUS_ERROR | TWAI_ALERT_TX_FAILED, &alertsOn);
    logMsg(String("mmc_core ") + FW_VERSION + " запущен, AP " + String(AP_SSID));
  } else
    st.lastErr = "Ошибка инициализации TWAI";
  mmc_core_init();
  setupWeb();
}

void loop() {
  canTask();
  mmc_core_tick();
  handleAutoTest();
  canWatchdog();
  uint32_t ev;
  if (fsmQPop(ev)) {
    mmc_fsm_run(ev);
    fsmLastTick = millis();
  } else if (mmc_fsm_state != MMC_FSM_OFF && (int32_t)(millis() - fsmLastTick) >= FSM_TICK_MS) {
    fsmLastTick = millis();
    mmc_fsm_run(0);
  }
  if (G.ada != 0 && (int32_t)(millis() - adaHoldUntil) >= 0) G.ada = 0;
  if (pollPending && (int32_t)(millis() - pollAt) >= 0) {
    pollPending = false;
    if (!pausedNow()) canSend(ID_ECU_REQ, FRM_POLL, 8);
  }
  if (txState == TX_IDLE && !pausedNow() && (int32_t)(millis() - txNextAt) >= 0) {
    canSend(ID_ECU_REQ, FRM_POLL, 8);
    st.idCmd = "010D";
    txState = TX_AWAIT;
    txDeadline = millis() + RESP_TIMEOUT;
  }
  if (txState == TX_AWAIT && (int32_t)(millis() - txDeadline) >= 0) {
    txState = TX_IDLE;
    txNextAt = millis() + RETRY_PAUSE;
  }
  lampTick();
  if (st.recording && flushBuf.length() > 0 && millis() - lastFlush >= FLUSH_INTERVAL) {
    lastFlush = millis();
    flushLog();
  }
  server.handleClient();
}
