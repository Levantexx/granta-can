/*
 * КРУИЗ ГРАНТА v2.2 ТЕСТ — веб-интерфейс, журнал, OTA.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#define FW_VERSION     "2.2-cruiz-f11-test"
#include <Update.h>
#include <FS.h>
#include <LittleFS.h>
#include <driver/twai.h>

#define AP_SSID        "CanGR"
#define AP_PASS        "granta2026"
#define CAN_TX_PIN     GPIO_NUM_16
#define CAN_RX_PIN     GPIO_NUM_17
#define LOG_PATH       "/log.txt"
#define LOG_MAX_BYTES  (1400UL * 1024UL)
#define RAM_LOG_LINES  150
#define FLUSH_INTERVAL 1000
#define FLUSH_SIZE     1500

WebServer server(80);

struct St {
  int   speed    = 0;
  uint8_t lampCc = 0;
  bool canSeen = false;
  bool ccBlink = false;
  bool recording  = false;
  bool modeFull   = true;
  uint8_t fsm = 0;
  String lastErr = "";
  uint32_t txOk  = 0;
  uint32_t txErr = 0;
  uint32_t p35d  = 0;
} st;

uint32_t txPauseUntil = 0;
uint32_t last35dMs    = 0;

uint32_t rxGarbageTotal = 0;
uint32_t rxGarbageRun   = 0;
uint32_t rxValidTotal   = 0;
uint32_t rxRestartCount = 0;
bool busOffWas          = false;

#define FSMQ_LEN 8
uint32_t fsmQ[FSMQ_LEN];
int fsmQHead = 0, fsmQTail = 0;
bool fsmQPush(uint32_t v) { int next = (fsmQHead + 1) % FSMQ_LEN; if (next == fsmQTail) return false; fsmQ[fsmQHead] = v; fsmQHead = next; return true; }
bool fsmQPop(uint32_t &v) { if (fsmQHead == fsmQTail) return false; v = fsmQ[fsmQTail]; fsmQTail = (fsmQTail + 1) % FSMQ_LEN; return true; }

#define RXQ_LEN 32
struct RxRec { uint32_t id; uint8_t len; uint8_t data[8]; };
RxRec rxQ[RXQ_LEN];
int rxQHead = 0, rxQTail = 0;
bool rxQPush(uint32_t id, uint8_t len, const uint8_t* d) { int next = (rxQHead + 1) % RXQ_LEN; if (next == rxQTail) return false; rxQ[rxQHead].id = id; rxQ[rxQHead].len = len; memcpy(rxQ[rxQHead].data, d, len > 8 ? 8 : len); rxQHead = next; return true; }
bool rxQPop(uint32_t &id, uint8_t &len, uint8_t* data) { if (rxQHead == rxQTail) return false; id = rxQ[rxQTail].id; len = rxQ[rxQTail].len; memcpy(data, rxQ[rxQTail].data, 8); rxQTail = (rxQTail + 1) % RXQ_LEN; return true; }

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

// --- ЯДРО ---
static inline uint32_t mmc_millis(void) { return millis(); }
bool mmc_tx(uint32_t id, const uint8_t *data, uint8_t len);
bool mmc_rx(uint32_t *id, uint8_t *len, uint8_t *data);
void mmc_post_event(uint32_t arg);

static const uint8_t MMC_TPL_CRUISE[8] = {0,0,0,0,0,0,0,0};

typedef struct { uint8_t abc, ad8, ada; } mmc_g;
static mmc_g G = {0, 0, 0};
static uint8_t mmc_fsm_state = 0;
static uint8_t mmc_cnt = 0;
static uint32_t mmc_sched_last_token = 0;
static uint8_t rxLastP1 = 0xFF, rxLastP2 = 0xFF;

#define MMC_TOKEN_MS       100
#define MMC_CAN_ID_CRUISE  0x4A2
#define MMC_FSM_OFF 0
#define MMC_FSM_PRESSED 1
#define MMC_FSM_RELEASE 2

static uint8_t mmc_h(uint8_t x) {
  uint8_t v = 0;
  if (x & 0x80) v ^= 0xC9;
  if (x & 0x40) v ^= 0xEA;
  if (x & 0x20) v ^= 0x75;
  if (x & 0x10) v ^= 0xB4;
  if (x & 0x02) v ^= 0x98;
  if (x & 0x01) v ^= 0x4C;
  return v;
}
static uint8_t mmc_c_const(uint8_t ad8) {
  uint8_t c = 0xF1;
  if (ad8 & (0x40 | 0x80)) c = 0xB1;
  if (ad8 & 0x08)          c |= 0x08;
  return c;
}

static void mmc_handler_set(void) {
  G.abc = 1;
  switch (mmc_fsm_state) {
  case 0: mmc_fsm_state = 1; break;
  case 1: if ((G.ada & 3) == 0) mmc_fsm_state = 2; else G.ad8 ^= 0x08; break;
  case 2: if ((G.ada & 3) == 0) mmc_fsm_state = 0; else G.ad8 ^= 0x08; break;
  default: mmc_fsm_state = 0; break;
  }
  mmc_post_event(1);
}
static void mmc_handler_up(void) {
  if (mmc_fsm_state == 0) return;
  G.ad8 ^= 0x80;
  mmc_post_event(3);
}
static void mmc_handler_down(void) {
  if (mmc_fsm_state == 0) return;
  if (mmc_fsm_state == 1 && (G.ada & 3) == 0) G.ad8 ^= 0x08;
  else                                        G.ad8 ^= 0x40;
  mmc_post_event(4);
}
static void mmc_fsm_run(uint32_t arg) {
  switch (arg) {
  case 1: mmc_handler_set(); break;
  case 3: mmc_handler_up(); break;
  case 4: mmc_handler_down(); break;
  case 5: mmc_fsm_state = 0; G.ad8 = 0; G.abc = 0; mmc_post_event(arg); break;
  default: break;
  }
}

static void mmc_scheduler_step(void) {
  uint32_t now = mmc_millis();
  if (now - mmc_sched_last_token >= MMC_TOKEN_MS) {
    mmc_sched_last_token = now;
    if (G.abc != 0) {
      uint8_t frame[8] = {0};
      uint8_t p1 = (uint8_t)((mmc_fsm_state << 4) | (mmc_cnt & 0x0F));
      frame[0] = G.ad8;
      frame[1] = p1;
      frame[2] = (uint8_t)(mmc_c_const(G.ad8) ^ mmc_h(p1));
      mmc_tx(MMC_CAN_ID_CRUISE, frame, 8);
      mmc_cnt = (uint8_t)((mmc_cnt + 1) & 0x0F);
      G.ad8 = 0;
      if (mmc_fsm_state != 0 && (G.ada & 0xC0) == 0) G.abc = 0;
    }
  }
}

static void mmc_rx_dispatch(void) {
  uint32_t id; uint8_t len; uint8_t data[8];
  if (!mmc_rx(&id, &len, data)) return;
  if (len < 1) return;
  if (id == 0x035D && len >= 5) {
    if (data[4] != G.ada) { G.ada = data[4]; mmc_post_event(0x035D); }
  } else if (id == 0x4A2 && len >= 3) {
    uint8_t p1 = data[1], p2 = (uint8_t)(data[2] & 0x0F);
    if (p1 != rxLastP1 || p2 != rxLastP2) {
      rxLastP1 = p1; rxLastP2 = p2;
      if (G.abc != 0) { G.abc = 0; logMsg("RX 4A2: изменились кнопки руля — ABC=0"); }
    }
  }
}

static void mmc_core_init(void) {
  mmc_fsm_state = 0; G.ad8 = 0; G.ada = 0; G.abc = 0; mmc_cnt = 0;
  mmc_sched_last_token = 0;
}
static void mmc_core_tick(void) {
  mmc_rx_dispatch();
  mmc_scheduler_step();
}

// --- CAN ---
static const uint32_t ID_LAMPS   = 0x35D;
static const uint32_t ID_SPEED   = 0x1F9;
static const uint32_t ID_DIAG_RESP = 0x7E8;

uint8_t  udsResp[8]     = {0};
uint8_t  udsRespLen     = 0;
uint32_t udsRespCount   = 0;

bool canSend(uint32_t id, const uint8_t* d, uint8_t len) {
  if (len == 0) return false;
  twai_message_t m = {};
  m.identifier = id; m.extd = 0; m.data_length_code = len;
  memcpy(m.data, d, len);
  if (twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK) {
    st.txOk++; logFrame("TX", id, d, len); return true;
  }
  st.txErr++; st.lastErr = "Ошибка передачи CAN"; return false;
}

String hex8(uint8_t b) { char buf[3]; sprintf(buf, "%02X", b); return String(buf); }

// --- ЯДРО-9: UDS ---
static const uint32_t MMC_CAN_ID_DIAG = 0x7E0;
bool diagRstStream  = false;
uint32_t diagRstLast = 0;
bool diagSessionSent = false;

static void diagSend(const uint8_t* uds, uint8_t n, const char* tag) {
  uint8_t f[8] = {0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA};
  f[0] = n; memcpy(&f[1], uds, n);
  canSend(MMC_CAN_ID_DIAG, f, 8);
  char line[80]; snprintf(line, sizeof(line), "[UDS] %s: %02X %02X %02X %02X %02X", tag, uds[0], uds[1], uds[2], uds[3], uds[4]);
  logMsg(String(line));
}
static void diagSessionOn(void) {
  if (diagSessionSent) return;
  const uint8_t uds[2] = {0x10, 0x01};
  diagSend(uds, 2, "10 01"); diagSessionSent = true;
}
static void diagRcrOn(void) { const uint8_t uds[5] = {0x2F, 0x00, 0x0A, 0x06, 0xFF}; diagSend(uds, 5, "2F 000A 06FF ВКЛ"); }
static void diagRcrOff(void) { const uint8_t uds[5] = {0x2F, 0x00, 0x0A, 0x00, 0x00}; diagSend(uds, 5, "2F 000A 0000 ВЫКЛ"); }
static void diagTick(void) {
  if (!diagRstStream || G.abc != 0) return;
  if (millis() - diagRstLast < 500) return;
  diagRstLast = millis();
  const uint8_t uds[2] = {0x11, 0x01};
  diagSend(uds, 2, "11 01");
}

// --- ХУКИ ---
bool mmc_tx(uint32_t id, const uint8_t *data, uint8_t len) {
  if (len == 0) return false;
  if (pausedNow()) { ramLogPush(String((unsigned long)millis() + " [ПАУЗА] " + String(id) + " отброшен")); return false; }
  return canSend(id, data, len);
}
bool mmc_rx(uint32_t *id, uint8_t *len, uint8_t *data) { return rxQPop(*id, *len, data); }
void mmc_post_event(uint32_t arg) {
  char line[80]; snprintf(line, sizeof(line), "%lu [FSM] arg=%lu fsm=%u ad8=%02X abc=%lu", (unsigned long)millis(), (unsigned long)arg, (unsigned)mmc_fsm_state, (unsigned)(G.ad8 & 0xFF), (unsigned long)G.abc);
  ramLogPush(String(line)); fileLogAppend(String(line));
}

void lampUpdate(const uint8_t *d) {
  uint8_t b = d[4];
  st.canSeen = true;
  st.lampCc = (b & 0x01) ? 3 : ((b & 0x40) ? 1 : 0);
  st.ccBlink = (b & 0x02) != 0;
  static uint8_t prevLamp = 0xFF;
  if (b != prevLamp) { prevLamp = b; logMsg(String("КП: лампы КК 35D байт4=0x") + hex8(b)); }
}

void rxProcess(const twai_message_t& rx) {
  if (rx.data_length_code == 0 || rx.data_length_code > 8 || rx.identifier < 0x100 || rx.identifier > 0x7FF) {
    rxGarbageTotal++; if (++rxGarbageRun >= 30) twaiRestore("мусорный поток RX"); return;
  }
  rxGarbageRun = 0; rxValidTotal++;
  if (rx.identifier == ID_LAMPS || rx.identifier == ID_SPEED || rx.identifier == 0x4A2) {
    logFrame("RX", rx.identifier, rx.data, rx.data_length_code);
  } else if (st.recording && st.modeFull) {
    logFrame("RX", rx.identifier, rx.data, rx.data_length_code);
  }
  if (rx.identifier == ID_LAMPS && rx.data_length_code >= 5) {
    uint32_t now = millis();
    if (last35dMs != 0) { uint32_t dt = now - last35dMs; if (dt < 2000) st.p35d = st.p35d ? (st.p35d * 7 + dt) / 8 : dt; }
    last35dMs = now;
    lampUpdate(rx.data);
  } else if (rx.identifier == ID_SPEED && rx.data_length_code >= 4) {
    st.speed = ((rx.data[2] << 8) | rx.data[3]) / 100;
  }
  if (rx.identifier == ID_DIAG_RESP && rx.data_length_code >= 1) {
    udsRespLen = rx.data_length_code; memcpy(udsResp, rx.data, udsRespLen); udsRespCount++;
    logFrame("UDS", rx.identifier, rx.data, rx.data_length_code);
  }
  rxQPush(rx.identifier, rx.data_length_code, rx.data);
}

void canTask() { twai_message_t rx; while (twai_receive(&rx, 0) == ESP_OK) rxProcess(rx); }

void twaiRestore(const char* reason) {
  twai_stop();
  if (twai_start() == ESP_OK) { rxRestartCount++; logMsg(String("[RX] восстановление: ") + reason + ", №" + rxRestartCount); }
  else st.lastErr = "TWAI: не удалось перезапустить";
  rxGarbageRun = 0;
}

String twaiStateName(uint32_t s) {
  switch (s) {
  case TWAI_STATE_STOPPED:    return "STOPPED";
  case TWAI_STATE_RUNNING:    return "RUNNING";
  case TWAI_STATE_BUS_OFF:    return "BUS_OFF";
  case TWAI_STATE_RECOVERING: return "RECOVERING";
  default:                    return "BUSY";
  }
}

void canBusOffCheck() {
  twai_status_info_t s;
  if (twai_get_status_info(&s) != ESP_OK) return;
  if (s.state == TWAI_STATE_BUS_OFF) {
    if (!busOffWas) { busOffWas = true; twai_initiate_recovery(); logMsg("[RX] BUS-OFF: восстановление"); }
  } else if (busOffWas && s.state == TWAI_STATE_STOPPED) {
    busOffWas = false;
    if (twai_start() == ESP_OK) { rxRestartCount++; logMsg(String("[RX] восстановлено, №") + rxRestartCount); }
    else st.lastErr = "TWAI: не запустить после BUS-OFF";
  }
}

// --- ЖУРНАЛ ---
void fileLogAppend(const String& line) {
  if (!st.recording) return;
  flushBuf += line + "\n";
  if (flushBuf.length() >= FLUSH_SIZE || millis() - lastFlush >= FLUSH_INTERVAL) flushLog();
  if (recBytes > LOG_MAX_BYTES) { logStopRecording(); st.lastErr = "Журнал заполнен"; }
}
void flushLog() {
  if (flushBuf.length() == 0) return;
  if (logFile) { logFile.print(flushBuf); logFile.flush(); }
  recBytes += flushBuf.length(); flushBuf = ""; lastFlush = millis();
}
void logStartRecording() {
  if (!LittleFS.exists(LOG_PATH)) { File f = LittleFS.open(LOG_PATH, "w"); if (f) f.close(); }
  logFile = LittleFS.open(LOG_PATH, "a"); recBytes = 0; flushBuf = ""; st.recording = (bool)logFile;
  if (!st.recording) st.lastErr = "Не открыть файл";
}
void logStopRecording() { flushLog(); if (logFile) logFile.close(); st.recording = false; }
void ramLogPush(const String& line) { ramLog[ramHead] = line; ramHead = (ramHead + 1) % RAM_LOG_LINES; if (ramCount < RAM_LOG_LINES) ramCount++; }
void logFrame(const char* tag, uint32_t id, const uint8_t* d, uint8_t len) {
  char line[100]; int pos = snprintf(line, sizeof(line), "%lu [%s] %03X:", (unsigned long)millis(), tag, (unsigned)id);
  for (uint8_t i = 0; i < len && pos < (int)sizeof(line) - 4; i++) pos += snprintf(line + pos, sizeof(line) - pos, " %02X", d[i]);
  ramLogPush(String(line)); fileLogAppend(String(line));
}
void logMsg(const String& msg) { char line[100]; snprintf(line, sizeof(line), "%lu === %s ===", (unsigned long)millis(), msg.c_str()); ramLogPush(String(line)); fileLogAppend(String(line)); }

// --- ТЕСТЫ ---
enum { TST_IDLE = 0, TST_T1, TST_T2, TST_T3, TST_T4, TST_T5, TST_T6, TST_T7, TST_T8 };
static const char* TST_NAMES[] = { "-", "T1 шина", "T2 петля", "T3 ACK", "T4 одиночный", "T5 поток", "T6 payload[0]", "T7 периодика", "T8 UDS" };
static const uint8_t T6_VARIANTS[] = { 0x00,0x01,0x02,0x04,0x08,0x40,0x80, 0x61,0x62,0x64,0x68 };
static const uint16_t T7_PERIODS[] = { 50, 100, 200, 500 };

struct TestCtl { int stage = 0, step = 0, idx = 0; uint32_t tNext = 0, tMark = 0; String stat = "--"; };
static TestCtl tst;

static void buildSpecFrame(uint8_t ad8v, uint8_t p1, uint8_t* f) {
  for (int i = 0; i < 8; i++) f[i] = 0;
  f[0] = ad8v; f[1] = p1; f[2] = (uint8_t)(mmc_c_const(ad8v) ^ mmc_h(p1));
}

static void testLog(const String& s) { logMsg(String("[") + (tst.stage ? TST_NAMES[tst.stage] : "ТЕСТ") + "] " + s); }

static bool twaiReinstallMode(twai_mode_t mode) {
  twai_driver_uninstall();
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, mode);
  twai_timing_config_t  t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t  f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  return twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK;
}

void testStart() { if (tst.stage) testStop(); tst = TestCtl(); tst.stage = TST_T1; tst.tNext = millis() + 3000; testLog("прогон T1"); }
void testStop() { if (!tst.stage) return; if (tst.stage == TST_T2) twaiReinstallMode(TWAI_MODE_NORMAL); tst.stage = 0; tst.stat = "остановлен"; testLog("остановлен"); }

void testTick() {
  if (tst.stage == 0) return;
  if ((int32_t)(millis() - tst.tNext) < 0) return;
  uint8_t f[8];
  switch (tst.stage) {
  case TST_T1: {
    twai_status_info_t s;
    if (twai_get_status_info(&s) == ESP_OK) {
      String msg = "состояние=" + twaiStateName(s.state)
                 + " txErr=" + String(s.tx_error_counter)
                 + " rxErr=" + String(s.rx_error_counter)
                 + " txLost=" + String(s.tx_failed_count)
                 + " arbLost=" + String(s.arb_lost_count)
                 + " txOk=" + String(st.txOk)
                 + " txFail=" + String(st.txErr);
      testLog(msg);
    } else testLog("не удалось получить статус TWAI");
    tst.stage = TST_T2; tst.step = 0; tst.tNext = millis() + 150; break;
  }
  case TST_T2: {
    if (tst.step == 0) {
      tst.step = 1; tst.tMark = rxValidTotal;
      if (!twaiReinstallMode(TWAI_MODE_NO_ACK)) { testLog("FAIL: T2 не переустановить"); tst.stage = 0; tst.stat = "T2 FAIL"; break; }
      buildSpecFrame(0, 0x01, f);
      twai_message_t m = {}; m.identifier = MMC_CAN_ID_CRUISE; m.data_length_code = 8; memcpy(m.data, f, 8); m.flags = TWAI_MSG_FLAG_SELF;
      if (twai_transmit(&m, pdMS_TO_TICKS(50)) != ESP_OK) { twaiReinstallMode(TWAI_MODE_NORMAL); testLog("FAIL: петлевой кадр не ушёл"); tst.stage = 0; tst.stat = "T2 FAIL"; break; }
      testLog("петлевой кадр отправлен, жду эхо 200 мс"); tst.tNext = millis() + 200;
    } else {
      uint32_t got = rxValidTotal - tst.tMark;
      testLog(got ? "PASS: эхо вернулось" : "FAIL: эхо не вернулось");
      tst.stat = got ? "T2 PASS" : "T2 FAIL";
      twaiReinstallMode(TWAI_MODE_NORMAL);
      tst.stage = TST_T3; tst.step = 0; tst.tNext = millis() + 150; break;
    }
  }
  case TST_T3: {
    buildSpecFrame(0, 0x02, f);
    bool ok = canSend(MMC_CAN_ID_CRUISE, f, 8);
    if (tst.step == 0) { tst.step = 1; tst.tNext = millis() + 100; if (!ok) { testLog("FAIL: нет ACK"); tst.stage = 0; tst.stat = "T3 FAIL"; } }
    else { testLog(ok ? "PASS: ACK есть" : "FAIL: нет ACK"); tst.stat = ok ? "T3 PASS" : "T3 FAIL"; tst.stage = TST_T4; tst.step = 0; tst.tNext = millis() + 300; } break;
  }
  case TST_T4: {
    if (tst.step == 0) { tst.step = 1; buildSpecFrame(0, 0x03, f); canSend(MMC_CAN_ID_CRUISE, f, 8); testLog("T4: смотрите лампы"); tst.tNext = millis() + 7000; tst.stat = "T4 наблюдение"; }
    else { testLog("T4 завершён"); tst.stage = TST_T5; tst.step = 0; tst.idx = 0; tst.tNext = millis() + 200; } break;
  }
  case TST_T5: {
    if (tst.idx < 30) { buildSpecFrame(0, (uint8_t)tst.idx, f); canSend(MMC_CAN_ID_CRUISE, f, 8); tst.idx++; tst.tNext = millis() + 100; }
    else { testLog("T5 завершён"); tst.stat = "T5 PASS"; tst.stage = TST_T6; tst.step = 0; tst.idx = 0; tst.tNext = millis() + 1000; } break;
  }
  case TST_T6: {
    if (tst.idx < (int)(sizeof(T6_VARIANTS))) {
      uint8_t v = T6_VARIANTS[tst.idx];
      buildSpecFrame(v, (uint8_t)(tst.idx & 0x0F), f);
      canSend(MMC_CAN_ID_CRUISE, f, 8);
      testLog(String("T6: payload[0]=0x") + hex8(v));
      tst.idx++; tst.tNext = millis() + 2000;
    } else { testLog("T6 завершён"); tst.stage = TST_T7; tst.step = 0; tst.idx = 0; tst.tNext = millis() + 500; } break;
  }
  case TST_T7: {
    if (tst.step < 4) {
      if (tst.idx < 15) { buildSpecFrame(0, (uint8_t)tst.idx, f); canSend(MMC_CAN_ID_CRUISE, f, 8); tst.idx++; tst.tNext = millis() + T7_PERIODS[tst.step]; }
      else { testLog(String("серия ") + (unsigned)T7_PERIODS[tst.step] + " мс x15 завершена"); tst.step++; tst.idx = 0; tst.tNext = millis() + 1000; }
    } else { testLog("T7 завершён"); tst.stat = "T7 PASS"; tst.stage = TST_T8; tst.step = 0; tst.tNext = millis() + 500; } break;
  }
  case TST_T8: {
    if (tst.step == 0) {
      tst.step = 1; tst.tMark = udsRespCount;
      for (int i = 0; i < 8; i++) f[i] = 0xAA;
      f[0] = 2; memcpy(&f[1], (uint8_t[]){0x10, 0x01}, 2);
      canSend(MMC_CAN_ID_DIAG, f, 8);
      testLog("UDS 10 01 отправлен, жду 7E8 до 2 с"); tst.tNext = millis() + 2000; tst.stat = "T8 жду";
    } else {
      if (udsRespCount != tst.tMark) {
        String rp = "ответ 7E8:";
        for (int i = 0; i < udsRespLen; i++) rp += " " + hex8(udsResp[i]);
        if (udsResp[0] == 0x50) rp += " -> positive";
        else if (udsResp[0] == 0x7F) rp += String(" -> NRC 0x") + hex8(udsRespLen >= 4 ? udsResp[3] : 0x00);
        else rp += " -> нестандарт";
        testLog(rp); tst.stat = "T8 ответ";
      } else { testLog("7E8 нет за 2 с"); tst.stat = "T8 тишина"; }
      tst.stage = 0; testLog("прогон завершён"); break;
    }
  }
  default: break;
  }
}

// --- ВЕБ ---
String jsonEscape(const String& s) {
  String o; o.reserve(s.length() + 8);
  for (unsigned int i = 0; i < s.length(); i++) {
    char c = s.charAt(i);
    if (c == '"') o += "\\\"";
    else if (c == '\\') o += "\\\\";
    else if (c == '\n') o += "\\n";
    else if (c == '\r') o += "\\r";
    else if (c == '/') o += "\/";
    else o += c;
  }
  return o;
}

const char PAGE[] PROGMEM =
  "<!DOCTYPE html><html lang=\"ru\"><head><meta charset=\"utf-8\"><meta name=\"viewport\" content=\"width=device-width,initial-scale=1\"><title>Круиз Гранта %VER%</title><style>"
  "body{background:#111;color:#ddd;font-family:sans-serif;margin:12px;font-size:15px}.card{background:#1d1d1d;border-radius:10px;padding:12px;margin-bottom:12px}h1{color:#fff;font-size:22px;margin:2px 0 4px}h2{color:#fff;font-size:16px;margin:0 0 8px}b{color:#fff}.pill{background:#444;border-radius:12px;padding:2px 10px;color:#fff;font-weight:bold}.sub{color:#888;font-size:12px}.note{color:#e8c020;font-size:12px;margin-top:8px}.inst{color:#9a9a9a;font-size:12px;line-height:1.5;margin-top:10px}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(96px,1fr));gap:8px}button{background:#2a2a2a;color:#eee;border:1px solid #555;border-radius:8px;padding:12px 6px;font-size:15px;font-weight:bold;cursor:pointer;min-height:46px}button:active{background:#3a5a3a}button.act{background:#2ecc71;color:#111;border-color:#2ecc71}button.danger{border-color:#a33;color:#faa}.lamwrap{display:flex;flex-direction:column;align-items:center;gap:4px}.lamp{width:64px;height:40px;border-radius:8px;border:2px solid #555;background:#222;color:#ddd;font-weight:bold;font-size:18px;display:flex;align-items:center;justify-content:center}.lamp.yel{background:#e8c020;border-color:#e8c020;color:#111}.lamp.grn{background:#2ecc71;border-color:#2ecc71;color:#111}.lamp.blink{animation:bl .8s steps(2,start) infinite}@keyframes bl{50%{opacity:.15}}.lamlbl{font-size:11px;color:#999}table{width:100%;border-collapse:collapse;font-size:12px;font-family:monospace}th{color:#888;text-align:left;font-weight:normal;border-bottom:1px solid #333;padding:4px}td{padding:4px;white-space:nowrap;vertical-align:top}td.mono{color:#6cf}td.wait{color:#8f8}.status{display:flex;flex-wrap:wrap;gap:8px;font-size:13px;margin-top:6px}.status span{background:#262626;border-radius:6px;padding:3px 8px}a{color:#6cf;text-decoration:none}.row{display:flex;gap:8px;align-items:center;flex-wrap:wrap;margin-top:8px}#log{background:#0d0d0d;border-radius:8px;padding:8px;margin-top:8px;font-family:monospace;font-size:12px;line-height:1.5;height:220px;overflow-y:auto;white-space:pre-wrap;color:lime}.err{color:#ff5555;font-weight:bold;min-height:18px;font-size:13px;margin-top:6px}input{background:#111;color:#eee;border:1px solid #444;border-radius:6px;padding:6px;font-size:13px}"</style></head><body>"
  "<h1>Круиз Гранта <span class=\"pill\">%VER%</span></h1><div class=\"card\"><h2>Статус</h2><div class=\"status\">"
  "<span>CAN: <b id=\"sess\">--</b></span><span>скорость: <b id=\"spd\">0</b> км/ч</span><span>RX валидных: <b id=\"rxv\">0</b></span><span>мусорных: <b id=\"rxg\">0</b></span><span>рестартов: <b id=\"rxr\">0</b></span><span>TX ok: <b id=\"txo\">0</b></span><span>TX err: <b id=\"txe\">0</b></span><span>35D период: <b id=\"p35d\">--</b></span></div>"
  "<div class=\"lamwrap\"><div class=\"lamp\" id=\"lampQ\">?</div><div class=\"lamlbl\">нет данных CAN</div></div><div class=\"lamwrap\"><div class=\"lamp\" id=\"lampCc\">CC</div><div class=\"lamlbl\" id=\"lblCc\">круиз-контроль</div></div>"
  "<div class=\"err\" id=\"err\"></div><div class=\"note\">Лампы — от кадра 35D ECM (байт 4): жёлтая — включен, зелёная — активен, мигание — флаг прибора.</div></div>"
  "<div class=\"card\"><h2>Круиз-контроль — кнопки (FSM 0xFA1/0xFA2/0xFA3)</h2><div class=\"grid\">"
  "<button class=\"danger\" onclick=\"b('OFF')\">OFF</button><button onclick=\"b('SET')\">CC · SET</button><button onclick=\"b('UP')\">UP (RES+)</button><button onclick=\"b('DOWN')\">DOWN (SET-)</button></div></div>"
  "<div class=\"card\"><h2>Резервный канал UDS 0x7E0 (спека разд. 6)</h2><div class=\"grid\">"
  "<button onclick=\"b('RCRON')\">RCR вкл (2F 000A 06FF)</button><button onclick=\"b('RCROFF')\">RCR выкл (2F 000A 0000)</button><button id=\"btnRst\" onclick=\"b('RST')\">Поток 11 01</button></div>"
  "<div class=\"note\">RoutineControl — второй вход в круиз. Поток 11 01 (500 мс) идёт, пока гейт ABC закрыт. При старте автоматически уходит 10 01.</div></div>"
  "<div class=\"card\"><h2>ТЕСТОВЫЙ ПРОГОН T1–T8</h2><div class=\"row\"><button class=\"act\" onclick=\"b('TSTART')\">ЗАПУСТИТЬ ПРОГОН</button><button class=\"danger\" onclick=\"b('TSTOP')\">СТОП ТЕСТА</button></div>"
  "<div class=\"status\"><span>стадия: <b id=\"tsn\">--</b></span><span>итог: <b id=\"tst\">--</b></span></div><div class=\"sub\" style=\"margin-top:6px\">T1 статус шины · T2 петля TX/RX · T3 ACK · T4 одиночный 4A2 · T5 поток 100 мс ×30 · T6 перебор payload[0] по 2 с · T7 периодика 50/100/200/500 мс · T8 UDS 10 01 → 7E8</div></div>"
  "<div class=\"card\"><h2>Журнал CAN</h2><div class=\"row\"><button id=\"fAll\" class=\"act\" onclick=\"setFlt('all')\">ВСЁ</button><button id=\"f4a2\" onclick=\"setFlt('4a2')\">4A2</button><button id=\"f35d\" onclick=\"setFlt('35d')\">35D</button></div><div class=\"row\">"
  "<button id=\"mFull\" onclick=\"rec('full')\">ПОЛНЫЙ ДАМП</button><button id=\"mCr\" onclick=\"rec('cruise')\">ТОЛЬКО КРУИЗ</button></div><div id=\"log\"></div><div class=\"status\">"
  "<span>запись: <b id=\"recs\">ВЫКЛ</b></span><span>режим: <b id=\"mode\">ПОЛНЫЙ ДАМП</b></span><span>память: свободно <b id=\"mem\">?</b> из <b id=\"memt\">?</b> КБ</span></div><div class=\"grid\" style=\"margin-top:10px\">"
  "<button class=\"act\" onclick=\"rec('start')\">СТАРТ ЗАПИСИ</button><button class=\"danger\" onclick=\"rec('stop')\">СТОП</button><button onclick=\"rec('clear')\">ОЧИСТИТЬ</button><button onclick=\"location.href='/log'\">СКАЧАТЬ ЖУРНАЛ</button></div></div>"
  "<div class=\"card\"><h2>RAW TX — произвольный кадр</h2><div class=\"row\"><input id=\"rawid\" size=\"6\" placeholder=\"4A2\"><input id=\"rawd\" size=\"26\" placeholder=\"00 00 00 00 00 00 00 00\"><button class=\"act\" onclick=\"rawTx()\">ОТПРАВИТЬ</button></div>"
  "<div class=\"sub\" style=\"margin-top:6px\">ID — hex, байты — hex через пробел, до 8. Шлёт напрямую, минуя ядро и гейт ABC.</div></div>"
  "<div class=\"card\"><h2>OTA-прошивка</h2><form method=\"POST\" action=\"/ota\" enctype=\"multipart/form-data\" class=\"row\"><input type=\"file\" name=\"firmware\" accept=\".bin\"><button type=\"submit\" class=\"act\">ПРОШИТЬ</button></form></div>"
  "<div class=\"card\"><h2>Состояние кнопок (для сверки с DLL)</h2><div class=\"status\">"
  "<span>fsmc: <b id=\"fsmc\">0</b></span><span>ad8: <b id=\"ad8\">0x0</b></span><span>p1: <b id=\"p1\">0x00</b></span><span>cnt: <b id=\"cnt\">0</b></span><span>ada: <b id=\"ada\">0x00</b></span><span>abc: <b id=\"abc\">0</b></span></div>"
  "<div class=\"sub\" style=\"margin-top:6px\">fsmc — 0 idle / 1 нажата / 2 отпущена; p1 — payload[1]; cnt — мл. ниббл; ada — байт из 35D; ad8 — аккумулятор; строки [FSM] в журнале — события FSM.</div></div>"
  "<script>var flt='all', lastTail=''; function b(x){fetch('/btn?b='+x).then(r=>r.json()).then(refresh)} function rec(x){fetch('/rec?act='+x).then(r=>r.json()).then(refresh)} function setFlt(x){flt=x;['all','4a2','35d'].forEach(function(k){document.getElementById(k=='all'?'fAll':'f'+k).className=(flt==k?'act':'');});applyLog()} function applyLog(){var out='',ls=lastTail.split('\\n');for(var i=0;i<ls.length;i++){var L=ls[i];if(!L)continue;var show=false;if(flt=='all')show=true;else if(flt=='4a2')show=L.indexOf('4A2:')>=0;else if(flt=='35d')show=L.indexOf('35D:')>=0;if(show)out+=L+'\\n';}document.getElementById('log').textContent=out;var el=document.getElementById('log');el.scrollTop=el.scrollHeight;lastTail=j.tail;applyLog()} function rawTx(){var id=document.getElementById('rawid').value.trim();var d=document.getElementById('rawd').value.trim();fetch('/rawtx?id='+encodeURIComponent(id)+'&d='+encodeURIComponent(d)).then(r=>r.json()).then(refresh).catch(function(){});}"
  "function refresh(j){document.getElementById('sess').textContent=j.can?'есть':'--';document.getElementById('spd').textContent=j.spd;document.getElementById('rxv').textContent=j.rxv;document.getElementById('rxg').textContent=j.rxg;document.getElementById('rxr').textContent=j.rxr;"
  "var q=document.getElementById('lampQ'),eC=document.getElementById('lampCc'),lC=document.getElementById('lblCc');if(!j.can){q.style.opacity=.25;eC.className='lamp';lC.textContent='круиз-контроль';}else{eC.className='lamp'+(j.cc==1?' yel':j.cc==3?' grn':'')+(j.ccb?' blink':'');q.style.opacity=1;lC.textContent=j.cc==3?'круиз: активен':j.cc==1?'круиз: включен':'круиз-контроль';}"
  "document.getElementById('fsmc').textContent=j.fsmc;document.getElementById('p1').textContent=j.p1;document.getElementById('cnt').textContent=j.cnt;document.getElementById('ada').textContent=j.ada;document.getElementById('ad8').textContent=j.ad8;document.getElementById('abc').textContent=j.abc;document.getElementById('err').textContent=j.err;"
  "document.getElementById('recs').textContent=j.rec?'ЗАПИСЬ':'ВЫКЛ';document.getElementById('mode').textContent=j.mode?'ПОЛНЫЙ ДАМП':'ТОЛЬКО КРУИЗ';document.getElementById('mFull').className=j.mode?'act':'';document.getElementById('mCr').className=j.mode?'':'act';document.getElementById('mem').textContent=j.mem;document.getElementById('memt').textContent=j.memt;document.getElementById('btnRst').className=j.rst?'act':'';"
  "document.getElementById('txo').textContent=j.txo;document.getElementById('txe').textContent=j.txe;document.getElementById('p35d').textContent=j.p35d?j.p35d+' мс':'--';document.getElementById('tsn').textContent=j.tsn;document.getElementById('tst').textContent=j.tst;}setInterval(function(){fetch('/api').then(r=>r.json()).then(refresh).catch(function(){})},1000);fetch('/api').then(r=>r.json()).then(refresh);</script></body></html>";

void buildApi(String& out) {
  uint32_t total = LittleFS.totalBytes() / 1024;
  uint32_t used  = LittleFS.usedBytes() / 1024;
  String tail = "";
  for (int i = 0; i < ramCount; i++) {
    int idx = (ramHead - ramCount + i + RAM_LOG_LINES) % RAM_LOG_LINES;
    tail += ramLog[idx] + "\n";
  }
  out = "{";
  out += "\"fsm\":" + String(st.fsm) + ",";
  out += "\"fsmc\":" + String(mmc_fsm_state) + ",";
  out += "\"p1\":\"0x" + jsonEscape(hex8((uint8_t)((mmc_fsm_state << 4) | (mmc_cnt & 0x0F)))) + "\",";
  out += "\"cnt\":" + String(mmc_cnt & 0x0F) + ",";
  out += "\"ada\":\"0x" + jsonEscape(hex8(G.ada)) + "\",";
  out += "\"abc\":" + String(G.abc) + ",";
  out += "\"can\":" + String(st.canSeen ? 1 : 0) + ",";
  out += "\"cc\":" + String(st.lampCc) + ",";
  out += "\"ccb\":" + String(st.ccBlink ? 1 : 0) + ",";
  out += "\"spd\":" + String(st.speed) + ",";
  out += "\"ad8\":\"0x" + jsonEscape(hex8((uint8_t)(G.ad8 & 0xFF))) + "\",";
  out += "\"rst\":" + String(diagRstStream ? 1 : 0) + ",";
  out += "\"mem\":" + String(total - used) + ",";
  out += "\"memt\":" + String(total) + ",";
  out += "\"rec\":" + String(st.recording ? 1 : 0) + ",";
  out += "\"mode\":" + String(st.modeFull ? 1 : 0) + ",";
  out += "\"rxv\":" + String(rxValidTotal) + ",";
  out += "\"rxg\":" + String(rxGarbageTotal) + ",";
  out += "\"rxr\":" + String(rxRestartCount) + ",";
  out += "\"txo\":" + String(st.txOk) + ",";
  out += "\"txe\":" + String(st.txErr) + ",";
  out += "\"p35d\":" + String(st.p35d) + ",";
  out += "\"tsn\":\"" + jsonEscape(String(tst.stage ? TST_NAMES[tst.stage] : "-")) + "\",";
  out += "\"tst\":\"" + jsonEscape(tst.stat) + "\",";
  out += "\"err\":\"" + jsonEscape(st.lastErr) + "\",";
  out += "\"tail\":\"" + jsonEscape(tail) + "\"}";
}

void handleRoot() { String p = (const char*)PAGE; p.replace("%VER%", FW_VERSION); server.send(200, "text/html; charset=utf-8", p); }
void handleApi() { String j; buildApi(j); server.send(200, "application/json; charset=utf-8", j); }

void handleBtn() {
  String b = server.arg("b");
  if (b == "SET") { fsmQPush(1); logMsg("[КНОПКА] SET -> событие 1"); }
  else if (b == "UP") { fsmQPush(3); logMsg("[КНОПКА] UP -> событие 3"); }
  else if (b == "DOWN") { fsmQPush(4); logMsg("[КНОПКА] DOWN -> событие 4"); }
  else if (b == "OFF") { fsmQPush(5); logMsg("[КНОПКА] OFF -> сброс"); }
  else if (b == "RCRON") { diagRcrOn(); }
  else if (b == "RCROFF") { diagRcrOff(); }
  else if (b == "RST") { diagRstStream = !diagRstStream; logMsg(diagRstStream ? "[UDS] поток 11 01 ВКЛ" : "[UDS] поток 11 01 ВЫКЛ"); }
  else if (b == "TSTART") { testStart(); }
  else if (b == "TSTOP") { testStop(); }
  String j; buildApi(j); server.send(200, "application/json; charset=utf-8", j);
}

void handleRec() {
  String a = server.arg("act");
  if (a == "start") { logStartRecording(); logMsg(st.modeFull ? "ЗАПИСЬ СТАРТ | ПОЛНЫЙ ДАМП" : "ЗАПИСЬ СТАРТ | ТОЛЬКО КРУИЗ"); }
  else if (a == "stop") { logStopRecording(); logMsg("ЗАПИСЬ СТОП"); }
  else if (a == "full") { st.modeFull = true; }
  else if (a == "cruise") { st.modeFull = false; }
  else if (a == "clear") { logStopRecording(); LittleFS.remove(LOG_PATH); ramCount = 0; ramHead = 0; logMsg("Журнал очищен"); }
  String j; buildApi(j); server.send(200, "application/json; charset=utf-8", j);
}

void handleRawTx() {
  String idS = server.arg("id"); String dS = server.arg("d");
  uint32_t id = (uint32_t)strtoul(idS.c_str(), NULL, 16);
  uint8_t d[8] = {0}; uint8_t len = 0; int pos = 0;
  while (len < 8 && pos < (int)dS.length()) { while (pos < (int)dS.length() && dS.charAt(pos) == ' ') pos++; if (pos >= (int)dS.length()) break; String tok = dS.substring(pos, pos + 2); d[len++] = (uint8_t)strtoul(tok.c_str(), NULL, 16); pos += 2; }
  if (id >= 0x100 && id <= 0x7FF && len > 0) { if (canSend(id, d, len)) logMsg("[RAW] отправлен " + idS); else st.lastErr = "RAW: ошибка"; } else { st.lastErr = "RAW: плохой ID или данные"; logMsg("[RAW] отклонено"); }
  String j; buildApi(j); server.send(200, "application/json; charset=utf-8", j);
}

void handleLogDownload() {
  logStopRecording();
  if (!LittleFS.exists(LOG_PATH)) { server.send(200, "text/plain; charset=utf-8", "журнал пуст"); return; }
  File f = LittleFS.open(LOG_PATH, "r");
  server.sendHeader("Content-Disposition", "attachment; filename=\"mmc_log.txt\"");
  server.streamFile(f, "application/octet-stream");
  f.close();
}

void handleOtaGet() {
  server.send(200, "text/html; charset=utf-8", "<!DOCTYPE html><html><head><meta charset='utf-8'><title>OTA</title></head><body style='background:#111;color:#ddd;font-family:sans-serif'><h2>OTA</h2><form method='POST' action='/ota' enctype='multipart/form-data'><input type='file' name='firmware' accept='.bin'><br><br><button style='padding:12px 24px'>ПРОШИТЬ</button></form><p><a style='color:#6cf' href='/'>назад</a></p></body></html>");
}

void handleOtaUpload() {
  HTTPUpload& up = server.upload();
  if (up.status == UPLOAD_FILE_START) { st.lastErr = "OTA: приём..."; logStopRecording(); if (!Update.begin(UPDATE_SIZE_UNKNOWN)) st.lastErr = "OTA: ошибка"; }
  else if (up.status == UPLOAD_FILE_WRITE) { if (Update.write(up.buf, up.currentSize) != up.currentSize) st.lastErr = "OTA: запись"; }
  else if (up.status == UPLOAD_FILE_END) { if (Update.end(true)) { LittleFS.end(); delay(300); ESP.restart(); } else { st.lastErr = "OTA: " + String(Update.getError()); } }
}

void setupWeb() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/api", HTTP_GET, handleApi);
  server.on("/btn", HTTP_GET, handleBtn);
  server.on("/rec", HTTP_GET, handleRec);
  server.on("/rawtx", HTTP_GET, handleRawTx);
  server.on("/log", HTTP_GET, handleLogDownload);
  server.on("/ota", HTTP_GET, handleOtaGet);
  server.on("/ota", HTTP_POST, [](){ server.send(200, "text/html; charset=utf-8", "<p>Прошивка принята, плата перезагружается...</p>"); }, handleOtaUpload);
  server.begin();
}

void setup() {
  Serial.begin(115200);
  if (!LittleFS.begin(true)) Serial.println("LittleFS: ошибка");
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP: "); Serial.print(AP_SSID); Serial.print("  IP: "); Serial.println(WiFi.softAPIP());
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t  t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t  flt = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &flt) == ESP_OK && twai_start() == ESP_OK) logMsg(String("mmc_core ") + FW_VERSION + " запущен"); else st.lastErr = "TWAI: ошибка инициализации";
  mmc_core_init();
  setupWeb();
  diagSessionOn();
}

void loop() {
  canTask();
  canBusOffCheck();
  mmc_core_tick();
  diagTick();
  testTick();
  uint32_t ev; if (fsmQPop(ev)) mmc_fsm_run(ev);
  if (st.recording && flushBuf.length() > 0 && millis() - lastFlush >= FLUSH_INTERVAL) { lastFlush = millis(); flushLog(); }
  server.handleClient();
}
