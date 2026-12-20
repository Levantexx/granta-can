/*
  Granta CAN — CC 2.10
  2.10 — ГЛАВНОЕ: тела пакетов перечитаны как ПРЕСС/РЕЛИЗ-пары:
        0x0A 06 FF = нажатие клавиши A, 0x0A 00 00 = отпускание клавиши A;
        0x0D 06 FF / 0x0D 00 00 — то же для клавиши B.
        (Именно поэтому в логе 10 «OK» и «SET+» делали одно и то же — это была
        одна клавиша, нажатие и отпускание.) Один пакет на действие, без ретрая.
        Слот 0x4A2 снова держит маску как УРОВЕНЬ (семантика 2.7).
        Панель показывает ПОЛНЫЙ байт d4 в hex: жёлтая/зелёная круиза и лампа SL
        ещё не разведены по битам — ничего не прячем.
        Веб-конфиг (формат, слот, пакет, период) — в SPIFFS /cc.cfg.
  2.9 — двухкадровые пакеты DLL (16 байтов -> 2 кадра 4A2, пауза 500 мкс, CRC),
        веб-конфиг, ОЗУ-лог 16 КБ, явные прототипы (ошибка CI esp32 core 4.0.0).
  2.8 — пакетный уровень вкл/выкл со страницы, ОЗУ-лог, усиленный эхо-фильтр.
  2.7 — REPLACE-семантика нажатий: чистый код кнопки в d1, без накопления бит.
  Круиз, UDS-диагностика, лог в SPIFFS, OTA. Плата: ESP32,
  Partition Scheme с OTA-разделом.
*/

#include <WiFi.h>
#include <WebServer.h>
#include <SPIFFS.h>
#include <driver/twai.h>
#include <Update.h>

// ---------- Сеть ----------
const char* AP_SSID = "CANGR";
const char* AP_PASS = "granta2026";

// ---------- CAN ----------
#define CAN_TX_PIN  GPIO_NUM_16
#define CAN_RX_PIN  GPIO_NUM_17
#define CAN_BAUD    500000

// ---------- Круиз ----------
#define CRUISE_ID          0x4A2
#define LIVENESS_TIMEOUT   2000    // тайм-аут живости 0x02DE, мс
#define GATES_ENABLE       0       // 1 — вентили DLL; 0 — слать всегда
#define BENCH_MODE         0       // 1 — стенд без ЭБУ: одна посылка на нажатие

// Коды d1 слотового канала (формат A) — это ЗНАЧЕНИЯ, назначение уточняем тестом:
#define D1_CODE_01 0x01
#define D1_CODE_02 0x02
#define D1_CODE_04 0x04
#define D1_CODE_08 0x08
#define D1_CODE_10 0x10
#define D1_CODE_20 0x20

WebServer server(80);

// ---------- предварительные объявления (явные — CI esp32 4.0.0) ----------
void canSend(uint32_t id, const uint8_t *d, uint8_t len);
void cruiseSendNow();
void cruiseScheduler();
void pktSendEvent(uint8_t evt, uint8_t dyn);
void logFrame(uint32_t t, bool tx, uint16_t id, uint8_t dlc, const uint8_t *d);
void logFlush();
void recStart();
void recStop();
void webSetup();
void cfgLoad();
void cfgSave();
void udsHex(const uint8_t *d, uint8_t n, char *out, size_t sz);
void udsSendTo(uint32_t id, const uint8_t *p, uint8_t n);
void udsService();
const char* udsStateName();
void udsOpenSession();
void udsReadVin();
void udsEcuReset();
void udsIoSwitch(uint8_t didLo, bool on);
void udsIo42(uint8_t hi, uint8_t lo);
void udsClearDtc(uint32_t ecu);
void udsCommand(const String &c);
void udsOnCan(const uint8_t *d, uint8_t len);
void onCanFrame(uint32_t id, uint8_t len, const uint8_t *d, bool isTx);

// ---------- Конфиг (SPIFFS /cc.cfg) ----------
uint8_t  g_fmt = 0;      // формат слота: 0 = A (кнопка в d1), 1 = B (DLL)
uint8_t  g_slotOn = 1;   // ламповый поток 4A2 вкл/выкл
uint8_t  g_pktOn = 1;    // пакетный уровень вкл/выкл
uint32_t g_period = 100; // период слота, мс

// ---------- Статус от ЭБУ (RX) ----------
bool     g_bit40 = false, g_bit80 = false, g_brake = false;
uint8_t  g_stD4 = 0;
uint8_t  g_stD5 = 0;
int      g_setSpeed = -1;
uint32_t tLast35D = 0, tLast2DE = 0, tLastCruiseTx = 0;
uint32_t g_ecuResp = 0;
char     g_lastTx[80] = "-";
char     g_lastPkt[40] = "-";
uint32_t g_rxCount = 0;
bool     g_gatesBlocked = false;
uint32_t g_slotPauseUntil = 0;  // пауза слота вокруг пакета

// ---------- Круизный слот 0x4A2 ----------
uint8_t  g_d1 = 0;         // код кнопки (формат A) / маска (формат B)
uint8_t  g_counter = 0;    // счётчик mod 16 (формат B)
bool     g_permission = false;
uint8_t  g_lastTxBytes[8] = {0};
uint32_t g_echoCnt = 0;
uint32_t g_d1Since = 0;    // тайм-аут удержания кода (формат A)

// ---------- Пакетный уровень ----------
uint32_t g_pktCount = 0;

// ---------- Лог ----------
bool     g_rec = false;
uint8_t  g_stack = 0;      // 0 = полный стек, 1 = только круизные кадры
File     g_logFile;
uint32_t g_logCount = 0;
bool     g_logOverflow = false;
#define LOGBUF_SZ 16384
uint8_t  g_logBuf[LOGBUF_SZ];
size_t   g_logLen = 0;

#define TAPE_N 64
struct TapeEnt { uint32_t t; bool tx; uint16_t id; uint8_t dlc; uint8_t d[8]; };
TapeEnt  g_tape[TAPE_N];
uint8_t  g_tapePos = 0, g_tapeCnt = 0;

// ---------- UDS ----------
#define UDS_TX_ID 0x7E0
#define UDS_RX_ID 0x7E8
enum { UDS_IDLE = 0, UDS_SESS_OPENING, UDS_SESS_OPEN, UDS_VIN_WAIT, UDS_VIN_DONE, UDS_FAIL };
uint8_t  udsState = UDS_IDLE;
uint32_t udsTimer = 0;
char     udsVin[18] = "";
char     udsLastReq[32] = "-";
char     udsLastRsp[40] = "-";
char     udsErr[32] = "";
uint16_t udsRxTotal = 0, udsRxGot = 0;
uint8_t  udsRxBuf[32], udsRxSn = 0;
bool     udsRxActive = false, udsWantVin = false;

// ============================================================
//  Отправка CAN + лог TX
// ============================================================
void canSend(uint32_t id, const uint8_t *d, uint8_t len) {
  twai_message_t m;
  m.identifier = id;
  m.extd = 0; m.rtr = 0;
  m.data_length_code = len;
  for (uint8_t i = 0; i < 8; i++) m.data[i] = (i < len) ? d[i] : 0;
  bool ok = twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK;
  if (ok) logFrame(millis(), true, (uint16_t)id, len, d);
}

// ============================================================
//  ПАКЕТНЫЙ УРОВЕНЬ — формат DLL, 16 байтов двумя кадрами 4A2
//  pkt[0..5]  заголовок (на шину уходит в кадре 1)
//  pkt[6..13] полезная нагрузка CAN-кадра
//  pkt[14..15] CRC = 0x10000 - СУММА(0..13)
// ============================================================
// События (14 байтов без CRC). Пресс/релиз-семантика:
//   A_PRESS = нажатие клавиши A (0x0A 06 FF)
//   A_REL   = отпускание клавиши A (0x0A 00 00)
//   B_PRESS = нажатие клавиши B (0x0D 06 FF)
//   B_REL   = отпускание клавиши B (0x0D 00 00)
//   EVT_42  = динамическое значение (байт 11 пакета) — кандидат SET+/SET−
//   EVT_E3  = отдельное событие (назначение не установлено)
static const uint8_t PKT_HDR_A[6] = {0x00,0x00,0x00,0x00,0x07,0xE0};
static const uint8_t PKT_HDR_E3[6] = {0x00,0x00,0x00,0x00,0x07,0xE3};

enum { EVT_A_PRESS = 0, EVT_A_REL, EVT_B_PRESS, EVT_B_REL, EVT_42, EVT_E3, EVT_N };

const char* evtName(uint8_t e) {
  switch (e) {
    case EVT_A_PRESS: return "A press (0A 06 FF)";
    case EVT_A_REL:   return "A release (0A 00 00)";
    case EVT_B_PRESS: return "B press (0D 06 FF)";
    case EVT_B_REL:   return "B release (0D 00 00)";
    case EVT_42:      return "42 07 xx";
    case EVT_E3:      return "E3";
  }
  return "?";
}

void pktSendEvent(uint8_t evt, uint8_t dyn) {
  uint8_t pkt[16];
  if (evt == EVT_E3) memcpy(pkt, PKT_HDR_E3, 6);
  else               memcpy(pkt, PKT_HDR_A, 6);
  // payload = pkt[6..13]
  pkt[6] = 0x05; pkt[7] = 0x2F;
  pkt[8] = 0x00; pkt[9] = 0x00; pkt[10] = 0x00;
  pkt[11] = 0xAA; pkt[12] = 0xAA; pkt[13] = 0xAA;
  if (evt == EVT_A_PRESS) { pkt[9] = 0x0A; pkt[10] = 0x06; pkt[11] = 0xFF; }
  else if (evt == EVT_A_REL) { pkt[9] = 0x0A; pkt[10] = 0x00; pkt[11] = 0x00; }
  else if (evt == EVT_B_PRESS) { pkt[9] = 0x0D; pkt[10] = 0x06; pkt[11] = 0xFF; }
  else if (evt == EVT_B_REL) { pkt[9] = 0x0D; pkt[10] = 0x00; pkt[11] = 0x00; }
  else if (evt == EVT_42) { pkt[9] = 0x42; pkt[10] = 0x07; pkt[11] = dyn; }
  else if (evt == EVT_E3) { pkt[6] = 0x04; pkt[7] = 0x14; pkt[8] = 0xFF; pkt[9] = 0xFF; pkt[10] = 0xFF; }

  uint32_t s = 0;
  for (uint8_t i = 0; i < 14; i++) s += pkt[i];
  uint16_t c = (uint16_t)(0x10000u - s);
  pkt[14] = (uint8_t)(c >> 8);
  pkt[15] = (uint8_t)(c & 0xFF);

  // кадр 1 = pkt[0..7], пауза 500 мкс (как в DLL), кадр 2 = pkt[8..15]
  bool ok = canSend(CRUISE_ID, pkt, 8);
  if (ok) {
    delayMicroseconds(500);
    canSend(CRUISE_ID, pkt + 8, 8);
    g_pktCount++;
    char tmp[24];
    udsHex(pkt + 9, 3, tmp, sizeof(tmp));
    snprintf(g_lastPkt, sizeof(g_lastPkt), "%s", evtName(evt));
    // слот молчит 30 мс вокруг пакета, чтобы не вклиниваться между кадрами
    g_slotPauseUntil = millis() + 30;
  }
  (void)ok;
}

// ============================================================
//  Защитный байт кадра 0x4A2 (формат B) — из дампа DLL
// ============================================================
uint8_t mmcChecksum(uint8_t mask, uint8_t statByte) {
  uint8_t c = 0xF1;
  if (mask & 0x80) c ^= 0xC0;
  if (mask & 0x40) c ^= 0x60;
  if (mask & 0x20) c ^= 0x30;
  if (mask & 0x10) c ^= 0x18;
  if (mask & 0x08) c ^= 0x0C;
  if (mask & 0x04) c ^= 0x06;
  if (mask & 0x02) c ^= 0x03;
  if (mask & 0x01) c ^= 0x01;
  if (statByte & 0x80) c ^= 0xC9;
  if (statByte & 0x40) c ^= 0xEA;
  if (statByte & 0x20) c ^= 0x75;
  if (statByte & 0x10) c ^= 0xB4;
  if (statByte & 0x02) c ^= 0x98;
  if (statByte & 0x01) c ^= 0x4C;
  return c;
}

// ============================================================
//  Слот 0x4A2: формат A — код кнопки в d1, ДЕРЖИМ как уровень;
//  формат B — маска/статус/счётчик/защитный байт (DLL)
// ============================================================
void cruiseSendNow() {
  uint8_t d[8] = {0};
  if (g_fmt == 0) {
    d[1] = g_d1;
  } else {
    uint8_t stat = g_stD5 & 0x0F;
    uint8_t b1 = stat | (g_counter << 4);
    d[0] = g_d1;
    d[1] = b1;
    d[2] = mmcChecksum(g_d1, b1);
  }
  if (canSend(CRUISE_ID, d, 8)) {
    snprintf(g_lastTx, sizeof(g_lastTx), "%02X %02X %02X %02X %02X %02X %02X %02X",
             d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
    memcpy(g_lastTxBytes, d, 8);
    tLastCruiseTx = millis();
    if (g_fmt == 1) {
      g_counter = (g_counter + 1) & 0x0F;
      g_d1 = 0;
    }
  }
}

void cruiseScheduler() {
  uint32_t now = millis();
  if (!g_slotOn) return;
  if (now < g_slotPauseUntil) return;
  if (now - tLastCruiseTx < g_period) return;

#if BENCH_MODE
  if (g_d1) cruiseSendNow();
  g_gatesBlocked = false;
#else
  bool live = (now - tLast2DE) < LIVENESS_TIMEOUT;
  bool gateOk = g_permission && (!GATES_ENABLE || (live && (g_stD4 & 0xC0)));
  g_gatesBlocked = (g_d1 != 0) && !gateOk;
  if (!gateOk) return;
  cruiseSendNow();
#endif

  // формат A: код держится в потоке до сброса или 15 с
  if (g_fmt == 0 && g_d1 && g_d1Since && now - g_d1Since > 15000) {
    g_d1 = 0;
    g_d1Since = 0;
  }
}

// ============================================================
//  RX-диспетчер
// ============================================================
void onCanFrame(uint32_t id, uint8_t len, const uint8_t *d, bool isTx) {
  uint32_t now = millis();
  logFrame(now, isTx, (uint16_t)id, len, d);
  if (isTx) return;
  g_rxCount++;

  switch (id) {
    case 0x35D:
      tLast35D = now;
      g_stD4 = d[4];
      g_stD5 = d[5];
      g_bit40 = d[4] & 0x40;
      g_bit80 = d[4] & 0x80;
      g_brake = d[4] & 0x10;
      break;

    case 0x02DE:
      tLast2DE = now;
      break;

    case 0x0555: {
      int v = (int)d[1] - 0x28;
      if (v >= 0 && v < 400) g_setSpeed = v;
    } break;

    case 0x0551:
      break;

    case 0x4A2: {
      if (memcmp(d, g_lastTxBytes, 8) == 0) { g_echoCnt++; break; }
      if (now - tLastCruiseTx < 500) {
        g_ecuResp++;
        g_permission = false;
        if (g_fmt == 0) { g_d1 = 0; g_d1Since = 0; }
      }
    } break;

    case UDS_RX_ID:
      udsOnCan(d, len);
      break;

    default:
      break;
  }
}

// ============================================================
//  UDS-клиент (без изменений от 2.7)
// ============================================================
void udsHex(const uint8_t *d, uint8_t n, char *out, size_t sz) {
  size_t p = 0;
  for (uint8_t i = 0; i < n && p + 4 < sz; i++) {
    p += snprintf(out + p, sz - p, "%s%02X", i ? " " : "", d[i]);
  }
}

void udsSendTo(uint32_t id, const uint8_t *p, uint8_t n) {
  uint8_t f[8] = {0};
  f[0] = n;
  for (uint8_t i = 0; i < n && i < 7; i++) f[1 + i] = p[i];
  for (uint8_t i = n + 1; i < 8; i++) f[i] = 0xAA;
  canSend(id, f, 8);
  char tmp[24];
  udsHex(f, 8, tmp, sizeof(tmp));
  snprintf(udsLastReq, sizeof(udsLastReq), "%03X %s", (unsigned)id, tmp);
  udsTimer = millis();
}

void udsOnCan(const uint8_t *d, uint8_t len) {
  uint8_t pci = d[0] >> 4;
  uint8_t n   = d[0] & 0x0F;

  if (pci == 0) {
    if (n >= 1 && d[1] == 0x7F) {
      snprintf(udsLastRsp, sizeof(udsLastRsp), "7F %02X %02X", d[2], (n >= 3) ? d[3] : 0);
      snprintf(udsErr, sizeof(udsErr), "NRC 0x%02X", (n >= 3) ? d[3] : 0);
      udsState = UDS_FAIL;
      return;
    }
    udsHex(d + 1, n, udsLastRsp, sizeof(udsLastRsp));
    udsErr[0] = 0;
    if (n >= 2 && d[1] == 0x50) udsState = UDS_SESS_OPEN;
    else if (n >= 2 && d[1] == 0x62 && udsWantVin) {
      uint8_t k = 0;
      for (uint8_t i = 3; i < n && k < 17; i++) udsVin[k++] = (char)d[i];
      udsVin[k] = 0;
      udsState = UDS_VIN_DONE;
      udsWantVin = false;
    }
  } else if (pci == 1) {
    udsRxTotal = ((uint16_t)(d[0] & 0x0F) << 8) | d[1];
    udsRxGot = 0; udsRxSn = 1; udsRxActive = true;
    for (uint8_t i = 0; i < 6 && udsRxGot < udsRxTotal && udsRxGot < sizeof(udsRxBuf); i++)
      udsRxBuf[udsRxGot++] = d[2 + i];
    uint8_t fc[8] = {0x30, 0x00, 0x00, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA};
    canSend(UDS_TX_ID, fc, 8);
    snprintf(udsLastRsp, sizeof(udsLastRsp), "FF, всего %u байт", udsRxTotal);
    udsErr[0] = 0;
  } else if (pci == 2 && udsRxActive) {
    if ((d[0] & 0x0F) != udsRxSn) {
      snprintf(udsErr, sizeof(udsErr), "сбой номера кадра");
      udsState = UDS_FAIL; udsRxActive = false;
      return;
    }
    for (uint8_t i = 1; i < 8 && udsRxGot < udsRxTotal && udsRxGot < sizeof(udsRxBuf); i++)
      udsRxBuf[udsRxGot++] = d[i];
    udsRxSn = (udsRxSn + 1) & 0x0F;
    if (udsRxGot >= udsRxTotal) {
      udsRxActive = false;
      udsHex(udsRxBuf, udsRxTotal, udsLastRsp, sizeof(udsLastRsp));
      if (udsWantVin) {
        uint8_t k = 0;
        for (uint8_t i = 1; i < udsRxTotal && k < 17; i++) udsVin[k++] = (char)udsRxBuf[i];
        udsVin[k] = 0;
        udsState = UDS_VIN_DONE;
        udsWantVin = false;
      }
    }
  }
}

void udsService() {
  if (udsState == UDS_SESS_OPENING || udsState == UDS_VIN_WAIT) {
    if (millis() - udsTimer > 3000) {
      snprintf(udsErr, sizeof(udsErr), "тайм-аут ответа ЭБУ");
      udsState = UDS_FAIL;
    }
  }
}

const char* udsStateName() {
  switch (udsState) {
    case UDS_SESS_OPENING: return "открывается сеанс...";
    case UDS_SESS_OPEN:    return "сеанс открыт";
    case UDS_VIN_WAIT:     return "жду VIN";
    case UDS_VIN_DONE:     return "VIN получен";
    case UDS_FAIL:         return "ошибка";
    default:               return "ожидание";
  }
}

void udsOpenSession() {
  uint8_t p[] = {0x10, 0x01};
  udsSendTo(UDS_TX_ID, p, 2);
  udsState = UDS_SESS_OPENING;
  udsErr[0] = 0;
}

void udsReadVin() {
  uint8_t p[] = {0x22, 0x00, 0x90};
  udsVin[0] = 0;
  udsWantVin = true;
  udsSendTo(UDS_TX_ID, p, 3);
  udsState = UDS_VIN_WAIT;
}

void udsEcuReset() {
  uint8_t p[] = {0x11, 0x01};
  udsSendTo(UDS_TX_ID, p, 2);
  udsState = UDS_IDLE;
}

void udsIoSwitch(uint8_t didLo, bool on) {
  uint8_t p[] = {0x2F, 0x00, didLo, (uint8_t)(on ? 0x06 : 0x00), (uint8_t)(on ? 0xFF : 0x00)};
  udsSendTo(UDS_TX_ID, p, 5);
}

void udsIo42(uint8_t hi, uint8_t lo) {
  uint8_t p[] = {0x2F, 0x00, 0x42, hi, lo};
  udsSendTo(UDS_TX_ID, p, 5);
}

void udsClearDtc(uint32_t ecu) {
  uint8_t p[] = {0x14, 0xFF, 0xFF, 0xFF};
  udsSendTo(ecu, p, 4);
}

void udsCommand(const String &c) {
  if      (c == "sess")   udsOpenSession();
  else if (c == "vin")    udsReadVin();
  else if (c == "reset")  udsEcuReset();
  else if (c == "ioa_on") udsIoSwitch(0x0A, true);
  else if (c == "ioa_off")udsIoSwitch(0x0A, false);
  else if (c == "iod_on") udsIoSwitch(0x0D, true);
  else if (c == "iod_off")udsIoSwitch(0x0D, false);
  else if (c == "io42_1") udsIo42(0x07, 0x00);
  else if (c == "io42_0") udsIo42(0x00, 0x00);
  else if (c == "dtc1")   udsClearDtc(0x7E1);
  else if (c == "dtc3")   udsClearDtc(0x7E3);
  else if (c == "dtc5")   udsClearDtc(0x7E5);
}

// ============================================================
//  Конфиг: SPIFFS /cc.cfg — текстовый, простые строки key=value
// ============================================================
void cfgSave() {
  File f = SPIFFS.open("/cc.cfg", FILE_WRITE);
  if (!f) return;
  f.printf("fmt=%u\nslot=%u\npkt=%u\nperiod=%lu\n",
           g_fmt, g_slotOn, g_pktOn, (unsigned long)g_period);
  f.close();
}

void cfgLoad() {
  if (!SPIFFS.exists("/cc.cfg")) return;   // дефолты уже стоят
  File f = SPIFFS.open("/cc.cfg", FILE_READ);
  if (!f) return;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    int eq = line.indexOf('=');
    if (eq < 0) continue;
    String k = line.substring(0, eq);
    String v = line.substring(eq + 1);
    if      (k == "fmt")    g_fmt = (uint8_t)v.toInt() & 1;
    else if (k == "slot")   g_slotOn = v.toInt() ? 1 : 0;
    else if (k == "pkt")    g_pktOn = v.toInt() ? 1 : 0;
    else if (k == "period") { uint32_t p = (uint32_t)v.toInt(); if (p >= 20 && p <= 2000) g_period = p; }
  }
  f.close();
}

// ============================================================
//  Лог: ОЗУ-буфер 16 КБ -> SPIFFS при заполнении или остановке
// ============================================================
bool logFilter(uint16_t id) {
  if (g_stack == 0) return true;
  if (id == CRUISE_ID || id == 0x35D || id == 0x02DE ||
      id == 0x0551 || id == 0x0555 ||
      id == UDS_TX_ID || id == UDS_RX_ID) return true;
  if (id >= 0x4A4 && id <= 0x4AE) return true;
  return false;
}

void logFrame(uint32_t t, bool tx, uint16_t id, uint8_t dlc, const uint8_t *d) {
  TapeEnt &e = g_tape[g_tapePos];
  e.t = t; e.tx = tx; e.id = id; e.dlc = dlc;
  for (uint8_t i = 0; i < 8; i++) e.d[i] = d[i];
  g_tapePos = (g_tapePos + 1) % TAPE_N;
  if (g_tapeCnt < TAPE_N) g_tapeCnt++;

  if (!g_rec || !logFilter(id)) return;

  char line[128];
  int n = snprintf(line, sizeof(line), "%lu,%s,%03X,%d",
                   (unsigned long)t, tx ? "TX" : "RX", id, dlc);
  for (uint8_t i = 0; i < dlc && n > 0; i++)
    n += snprintf(line + n, sizeof(line) - n, ",%02X", d[i]);
  if (n > 0 && n < (int)sizeof(line) - 1) {
    line[n++] = '\n'; line[n] = '\0';
    if (g_logLen + (size_t)n <= LOGBUF_SZ) {
      memcpy(g_logBuf + g_logLen, line, (size_t)n);
      g_logLen += (size_t)n;
    }
  }
  if (g_logLen > LOGBUF_SZ - 4096) logFlush();   // заполнился 12 КБ — сброс
}

void logFlush() {
  if (g_logLen && g_logFile) {
    g_logFile.write(g_logBuf, g_logLen);
    g_logLen = 0;
  }
  uint32_t freeB = SPIFFS.totalBytes() - SPIFFS.usedBytes();
  if (freeB < 65536 && g_rec) {
    g_rec = false;
    g_logFile.close();
    g_logOverflow = true;
  }
}

void recStart() {
  if (g_rec) return;
  SPIFFS.remove("/log.csv");
  g_logFile = SPIFFS.open("/log.csv", FILE_WRITE);
  g_logLen = 0; g_logCount = 0; g_logOverflow = false;
  g_rec = (bool)g_logFile;
  if (g_logFile) logFlush();
}

void recStop() {
  if (!g_rec) return;
  g_rec = false;
  logFlush();
  g_logFile.close();
}

// ============================================================
//  Веб-страница
// ============================================================
const char PAGE_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Гранта CAN — CC 2.10</title><style>
:root{--bg:#0b0f14;--card:#131a22;--line:#22303e;--tx:#e8eef5;--dim:#8aa0b4;--yel:#ffd54a;--grn:#3ddc84;--red:#ff5252}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--tx);font:15px/1.45 system-ui,sans-serif}
.wrap{max-width:760px;margin:0 auto;padding:16px}
h1{font-size:22px;margin:8px 0 4px}
.badge{display:inline-block;background:var(--yel);color:#111;border-radius:6px;padding:2px 8px;font-weight:700;font-size:13px;vertical-align:middle}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:14px;margin:14px 0}
h2{font-size:16px;margin:0 0 10px;color:var(--yel)}
.row{display:flex;flex-wrap:wrap;gap:8px;align-items:center}
button{background:#1d2833;border:1px solid var(--line);color:var(--tx);border-radius:8px;padding:9px 14px;font-size:14px;cursor:pointer}
button:active{background:#27384a}
button.grn{border-color:var(--grn);color:var(--grn)}
button.red{border-color:var(--red);color:var(--red)}
.lamp{display:inline-flex;align-items:center;gap:6px;border:1px solid var(--line);border-radius:8px;padding:6px 10px;font-size:13px;color:var(--dim)}
.lamp b{width:10px;height:10px;border-radius:50%;background:#333;display:inline-block}
.lamp.on{color:var(--tx)}.lamp.on b{background:var(--grn);box-shadow:0 0 6px var(--grn)}
.mono{font-family:ui-monospace,Menlo,Consolas,monospace;font-size:13px;color:var(--dim)}
select,input,button.sml{background:#1d2833;color:var(--tx);border:1px solid var(--line);border-radius:8px;padding:8px}
input[type=file]{padding:6px}
.sml{padding:6px 10px;font-size:13px}
.tape{max-height:220px;overflow:auto;background:#0e141b;border:1px solid var(--line);border-radius:8px;padding:8px;font-family:ui-monospace,Menlo,Consolas,monospace;font-size:12px;white-space:pre}
.foot{color:var(--dim);font-size:12px;text-align:center;margin:20px 0}
.note{color:var(--dim);font-size:13px;margin:6px 0}
</style></head><body><div class="wrap">
<h1>Гранта CAN <span class="badge">CC 2.10</span></h1>

<div class="card"><h2>Пакеты (события клавиш)</h2>
<div class="row">
<span><b>Клавиша A (0x0A)</b></span>
<button onclick="pkt('ap')">Нажать</button>
<button onclick="pkt('ar')">Отпустить</button>
</div>
<div class="row" style="margin-top:8px">
<span><b>Клавиша B (0x0D)</b></span>
<button onclick="pkt('bp')">Нажать</button>
<button onclick="pkt('br')">Отпустить</button>
</div>
<div class="row" style="margin-top:8px">
<span><b>42 07 =</b></span>
<input type="text" id="k42v" size="4" value="00" class="sml">
<button onclick="pkt('k42')">Послать</button>
</div>
<div class="row" style="margin-top:8px">
<button onclick="pkt('e3')">Событие E3</button>
</div>
<div class="mono" style="margin-top:10px" id="pktinfo">пакетов: 0 &middot; последний: &mdash;</div>
<div class="note">0x06 FF = нажатие, 0x00 00 = отпускание. Какая из клавиш CC, а какая SL — определяем тестом по лампам.</div>
</div>

<div class="card"><h2>Слот 0x4A2 (ламповый канал, формат A)</h2>
<div class="row">
<span>d1 =</span>
<button onclick="btn('d01')">01</button>
<button onclick="btn('d02')">02</button>
<button onclick="btn('d04')">04</button>
<button onclick="btn('d08')">08</button>
<button onclick="btn('d10')">10</button>
<button onclick="btn('d20')">20</button>
<button onclick="btn('zero')" style="border-color:#888">00</button>
<button id="fmtb" onclick="fmtTgl()">Формат: A</button>
</div>
<div class="mono" style="margin-top:8px" id="lasttx">TX 0x4A2: &mdash;</div>
</div>

<div class="card"><h2>Состояние (0x35D)</h2>
<div class="row">
<span class="lamp" id="l40"><b></b>бит 0x40</span>
<span class="lamp" id="l80"><b></b>бит 0x80</span>
<span class="lamp" id="lB"><b></b>STOP (0x10)</span>
</div>
<div class="row" style="margin-top:10px">
<span>d4: <span class="mono" id="d4">00</span></span>
<span>d5: <span class="mono" id="d5">00</span></span>
<span>Уставка: <span class="mono" id="spd">&mdash;</span></span>
<span>Ответов ЭБУ: <span class="mono" id="resp">0</span></span>
<span>Эхо: <span class="mono" id="echo">0</span></span>
</div>
<div class="note">Цвета ламп пока не разведены: биты 0x40/0x80 — кандидаты на «круиз жёлтый», «круиз зелёный» и «SL». Смотри, какая физическая лампа реагирует.</div>
</div>

<div class="card"><h2>Конфиг</h2>
<div class="row">
<button id="slotb" onclick="cfg('slot')">Слот: ВКЛ</button>
<button id="pktb" onclick="cfg('pkt')">Пакет: ВКЛ</button>
<span>Период слота, мс:</span>
<input type="text" id="perv" size="5" class="sml">
<button onclick="cfgPeriod()">Задать</button>
</div>
</div>

<div class="card"><h2>Запись</h2>
<div class="row">
<button id="recb" class="grn" data-on="0" onclick="recTgl()">Старт</button>
<select id="stk"><option value="0">Полный стек</option><option value="1">Только круизные кадры</option></select>
<button onclick="clearLog()">Очистить</button>
<button onclick="location.href='/log.csv'">Скачать CSV</button>
</div>
<div class="mono" style="margin-top:8px" id="recinfo">записей: 0</div>
<div class="row" style="margin-top:10px"><span>Лента:</span>
<button class="red" onclick="clearTape()">Очистить ленту</button></div>
<div class="tape" id="tape">&mdash;</div>
</div>

<div class="card"><h2>OTA &mdash; обновление прошивки</h2>
<form method="POST" action="/ota" enctype="multipart/form-data" onsubmit="otaWait()">
<div class="row"><input type="file" name="firmware" accept=".bin" required>
<button class="grn">Загрузить .bin</button></div>
</form>
<div class="mono" style="margin-top:8px" id="otamsg">После успешной загрузки плата перезагрузится сама.</div>
</div>

<div class="card"><h2>Диагностика (UDS)</h2>
<div class="row">
<button onclick="uds('sess')">Сеанс: открыть</button>
<button onclick="uds('vin')">Читать VIN</button>
<button onclick="uds('reset')">ECU Reset</button>
</div>
<div class="row" style="margin-top:8px">
<button onclick="uds('ioa_on')">IO 0x000A вкл</button>
<button onclick="uds('ioa_off')">IO 0x000A выкл</button>
<button onclick="uds('iod_on')">IO 0x000D вкл</button>
<button onclick="uds('iod_off')">IO 0x000D выкл</button>
</div>
<div class="row" style="margin-top:8px">
<button onclick="uds('io42_1')">IO 0x0042 = 07 00</button>
<button onclick="uds('io42_0')">IO 0x0042 = 00 00</button>
</div>
<div class="row" style="margin-top:8px">
<span>Очистить DTC:</span>
<button onclick="uds('dtc1')">7E1</button>
<button onclick="uds('dtc3')">7E3</button>
<button onclick="uds('dtc5')">7E5</button>
</div>
<div class="mono" style="margin-top:10px" id="udsvin">VIN: &mdash;</div>
<div class="mono" id="udsst">UDS: ожидание</div>
</div>

<div class="foot">CC 2.10 &middot; ESP32 &middot; TWAI 500 кбит/с</div>
</div>
<script>
function el(id){return document.getElementById(id);}
async function pkt(k){var q='/api/pkt?b='+k;var v=el('k42v').value;if(k=='k42')q+='&v='+v;try{await fetch(q);}catch(e){}}
async function btn(k){try{await fetch('/api/btn?b='+k);}catch(e){}}
async function uds(c){try{await fetch('/api/uds?c='+c);}catch(e){}}
async function fmtTgl(){try{await fetch('/api/fmt');}catch(e){}}
function cfg(k){try{fetch('/api/cfg?k='+k).then(st).catch(st);}catch(e){}}
function cfgPeriod(){fetch('/api/cfg?k=period&v='+el('perv').value).then(st).catch(st);}
function recTgl(){var b=el('recb');var go=(b.dataset.on=='1')?0:1;
 fetch('/api/rec?go='+go+'&stk='+el('stk').value).then(st).catch(st);}
function clearLog(){fetch('/api/rec/clear').then(st).catch(st);}
function clearTape(){fetch('/api/tape/clear').then(tape).catch(tape);}
function otaWait(){el('otamsg').textContent='Загрузка прошивки... не выключайте питание.';}
function setLamp(id,v){el(id).classList.toggle('on',!!v);}
async function st(){
 var s;try{s=await fetch('/api/state').then(function(r){return r.json();});}catch(e){return;}
 setLamp('l40',s.b40);setLamp('l80',s.b80);setLamp('lB',s.brake);
 el('d4').textContent=s.d4;el('d5').textContent=s.d5;
 el('spd').textContent=(s.spd>=0)?s.spd+' км/ч':'\u2014';
 el('resp').textContent=s.resp;
 el('echo').textContent=s.echo;
 el('fmtb').textContent='Формат: '+(s.fmt==0?'A (код в d1)':'B (DLL)');
 el('lasttx').textContent='TX 0x4A2: '+s.lastTx+(s.blocked?'  (вентили: шина неактивна)':'')+'  · RX: '+s.rx;
 el('pktinfo').textContent='пакетов: '+s.pktc+' \u00b7 последний: '+s.lastPkt;
 el('slotb').textContent='Слот: '+(s.slot?'ВКЛ':'выкл');
 el('pktb').textContent='Пакет: '+(s.pkt?'ВКЛ':'выкл');
 el('perv').placeholder=s.period;
 var b=el('recb');
 if(s.rec){b.textContent='Стоп';b.className='red';b.dataset.on='1';}
 else{b.textContent='Старт';b.className='grn';b.dataset.on='0';}
 el('recinfo').textContent='записей: '+s.cnt+' \u00b7 свободно: '+s.free+' КБ'+(s.ovf?' \u00b7 ЛОГ ПЕРЕПОЛНЕН, запись остановлена':'');
 el('udsst').textContent='UDS: '+s.udsSt+' \u00b7 запрос: '+s.udsReq+' \u00b7 ответ: '+s.udsRsp+(s.udsErr?' \u00b7 '+s.udsErr:'');
 el('udsvin').textContent='VIN: '+(s.vin||'\u2014');
}
async function tape(){
 var t;try{t=await fetch('/api/tape').then(function(r){return r.text();});}catch(e){return;}
 el('tape').textContent=t||'\u2014';
}
setInterval(st,1000);setInterval(tape,1500);st();tape();
</script></body></html>
)rawliteral";

// ============================================================
//  Обработчики веб-сервера
// ============================================================
void webSetup() {
  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", PAGE_HTML);
  });

  server.on("/api/state", []() {
    uint32_t freeB = SPIFFS.totalBytes() - SPIFFS.usedBytes();
    char blocked[2] = "0";
#if !BENCH_MODE
    blocked[0] = g_gatesBlocked ? '1' : '0';
#endif
    char d4s[4], d5s[4];
    snprintf(d4s, sizeof(d4s), "%02X", g_stD4);
    snprintf(d5s, sizeof(d5s), "%02X", g_stD5);
    char buf[800];
    snprintf(buf, sizeof(buf),
      "{\"b40\":%d,\"b80\":%d,\"brake\":%d,\"d4\":\"%s\",\"d5\":\"%s\",\"spd\":%d,\"resp\":%lu,\"fmt\":%u,"
      "\"echo\":%lu,\"lastTx\":\"%s\",\"blocked\":%s,\"rx\":%lu,\"rec\":%d,\"cnt\":%lu,\"free\":%lu,\"ovf\":%d,"
      "\"pktc\":%lu,\"lastPkt\":\"%s\",\"slot\":%d,\"pkt\":%d,\"period\":%lu,"
      "\"udsSt\":\"%s\",\"udsReq\":\"%s\",\"udsRsp\":\"%s\",\"udsErr\":\"%s\",\"vin\":\"%s\"}",
      g_bit40 ? 1 : 0, g_bit80 ? 1 : 0, g_brake ? 1 : 0,
      d4s, d5s, g_setSpeed, (unsigned long)g_ecuResp,
      (unsigned)g_fmt, (unsigned long)g_echoCnt,
      g_lastTx, blocked, (unsigned long)g_rxCount, g_rec ? 1 : 0,
      (unsigned long)g_logCount, (unsigned long)(freeB / 1024), g_logOverflow ? 1 : 0,
      (unsigned long)g_pktCount, g_lastPkt, g_slotOn ? 1 : 0, g_pktOn ? 1 : 0,
      (unsigned long)g_period,
      udsStateName(), udsLastReq, udsLastRsp, udsErr, udsVin);
    server.send(200, "application/json", buf);
  });

  server.on("/api/fmt", []() {
    g_fmt = (g_fmt == 0) ? 1 : 0;
    if (g_fmt == 0) g_counter = 0;
    cfgSave();
    server.send(200, "text/plain", g_fmt ? "B" : "A");
  });

  server.on("/api/cfg", []() {
    String k = server.hasArg("k") ? server.arg("k") : "";
    if (k == "slot")   { g_slotOn = g_slotOn ? 0 : 1; }
    else if (k == "pkt") { g_pktOn = g_pktOn ? 0 : 1; }
    else if (k == "period" && server.hasArg("v")) {
      uint32_t p = (uint32_t)server.arg("v").toInt();
      if (p >= 20 && p <= 2000) g_period = p;
    }
    cfgSave();
    server.send(200, "text/plain", "ok");
  });

  server.on("/api/pkt", []() {
    if (!g_pktOn) { server.send(200, "text/plain", "packet off"); return; }
    if (server.hasArg("b")) {
      String b = server.arg("b");
      uint8_t dyn = server.hasArg("v") ? (uint8_t)strtol(server.arg("v").c_str(), 0, 16) : 0;
      if      (b == "ap")  pktSendEvent(EVT_A_PRESS, dyn);
      else if (b == "ar")  pktSendEvent(EVT_A_REL, dyn);
      else if (b == "bp")  pktSendEvent(EVT_B_PRESS, dyn);
      else if (b == "br")  pktSendEvent(EVT_B_REL, dyn);
      else if (b == "k42") pktSendEvent(EVT_42, dyn);
      else if (b == "e3")  pktSendEvent(EVT_E3, dyn);
    }
    server.send(200, "text/plain", "ok");
  });

  server.on("/api/btn", []() {
    if (server.hasArg("b")) {
      String b = server.arg("b");
      uint8_t code = 0;
      if      (b == "d01") code = D1_CODE_01;
      else if (b == "d02") code = D1_CODE_02;
      else if (b == "d04") code = D1_CODE_04;
      else if (b == "d08") code = D1_CODE_08;
      else if (b == "d10") code = D1_CODE_10;
      else if (b == "d20") code = D1_CODE_20;
      if (b == "zero") {
        g_d1 = 0; g_d1Since = 0;
        server.send(200, "text/plain", "ok");
        return;
      }
      if (code) {
        g_d1 = code;
        g_d1Since = millis();
        g_permission = true;
      }
    }
    server.send(200, "text/plain", "ok");
  });

  server.on("/api/rec", []() {
    int go = server.hasArg("go") ? server.arg("go").toInt() : -1;
    if (server.hasArg("stk")) g_stack = server.arg("stk").toInt() ? 1 : 0;
    if (go == 1) recStart();
    else if (go == 0) recStop();
    server.send(200, "text/plain", "ok");
  });

  server.on("/api/rec/clear", []() {
    bool wasRec = g_rec;
    recStop();
    SPIFFS.remove("/log.csv");
    g_logCount = 0; g_logOverflow = false;
    if (wasRec) recStart();
    server.send(200, "text/plain", "ok");
  });

  server.on("/api/tape", []() {
    String out;
    out.reserve(TAPE_N * 48);
    for (uint8_t i = 0; i < g_tapeCnt; i++) {
      uint8_t idx = (g_tapePos + TAPE_N - g_tapeCnt + i) % TAPE_N;
      TapeEnt &e = g_tape[idx];
      char line[64];
      snprintf(line, sizeof(line), "%02u:%02u.%03u %s %03X %u",
               (unsigned)((e.t / 60000) % 100), (unsigned)((e.t / 1000) % 60),
               (unsigned)(e.t % 1000), e.tx ? "TX" : "RX", e.id, e.dlc);
      out += line;
      for (uint8_t j = 0; j < e.dlc; j++) {
        char b[4];
        snprintf(b, sizeof(b), " %02X", e.d[j]);
        out += b;
      }
      out += "\n";
    }
    server.send(200, "text/plain", out);
  });

  server.on("/api/tape/clear", []() {
    g_tapePos = 0; g_tapeCnt = 0;
    server.send(200, "text/plain", "ok");
  });

  server.on("/log.csv", HTTP_GET, []() {
    if (!SPIFFS.exists("/log.csv")) { server.send(404, "text/plain", "log empty"); return; }
    File f = SPIFFS.open("/log.csv", FILE_READ);
    server.sendHeader("Content-Disposition", "attachment; filename=granta_log.csv");
    server.streamFile(f, "text/csv");
    f.close();
  });

  server.on("/ota", HTTP_POST, []() {
    server.sendHeader("Connection", "close");
    server.send(200, "text/plain", Update.hasError() ? "FAIL" : "OK");
    delay(500);
    ESP.restart();
  }, []() {
    HTTPUpload &up = server.upload();
    if (up.status == UPLOAD_FILE_START) {
      Serial.printf("OTA: %s\n", up.filename.c_str());
      if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);
    } else if (up.status == UPLOAD_FILE_WRITE) {
      if (Update.write(up.buf, up.currentSize) != up.currentSize) Update.printError(Serial);
    } else if (up.status == UPLOAD_FILE_END) {
      if (Update.end(true)) Serial.printf("OTA ok: %u байт\n", (unsigned)up.totalSize);
      else Update.printError(Serial);
    }
  });

  server.onNotFound([]() { server.send(404, "text/plain", "not found"); });
}

// ============================================================
//  setup() / loop()
// ============================================================
void setup() {
  Serial.begin(115200);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("AP %s, IP 192.168.4.1\n", AP_SSID);

  SPIFFS.begin(true);
  cfgLoad();
  Serial.printf("Конфиг: fmt=%u slot=%u pkt=%u period=%lu\n",
                g_fmt, g_slotOn, g_pktOn, (unsigned long)g_period);

  twai_general_config_t gcfg =
    TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  gcfg.rx_queue_len = 256;
  twai_timing_config_t tcfg = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t fcfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  esp_err_t e1 = twai_driver_install(&gcfg, &tcfg, &fcfg);
  esp_err_t e2 = (e1 == ESP_OK) ? twai_start() : e1;
  if (e1 == ESP_OK && e2 == ESP_OK)
    Serial.println("TWAI ok, 500 кбит/с");
  else
    Serial.printf("TWAI: ошибка (install=%s, start=%s)\n",
                  esp_err_to_name(e1), esp_err_to_name(e2));

  webSetup();
  server.begin();
  Serial.println("CC 2.10 запущена");
}

void loop() {
  server.handleClient();

  twai_message_t msg;
  while (twai_receive(&msg, 0) == ESP_OK) {
    onCanFrame(msg.identifier, msg.data_length_code, msg.data, false);
  }
  static uint32_t tRxInfo = 0;
  if (millis() - tRxInfo > 5000) {
    tRxInfo = millis();
    Serial.printf("[CAN] принято кадров: %lu\n", (unsigned long)g_rxCount);
  }

  cruiseScheduler();
  udsService();

  // страховка: несохраненный хвост лога не старше 30 с
  static uint32_t tFlush = 0;
  if (g_rec && millis() - tFlush > 30000) {
    tFlush = millis();
    logFlush();
  }
}
