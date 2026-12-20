/*
  Granta CAN — CC 2.9 (сборка 2.9.1)
  2.9.1 — ИСПРАВЛЕНА ОШИБКА CI: 'canSend' was not declared in this scope.
          Добавлен блок явных предварительных объявлений вверху файла —
          теперь порядок функций не зависит от авто-прототипов Arduino.
  2.9 — настоящие ДВУХКАДРОВЫЕ пакеты DLL (16 байтов -> два кадра 0x4A2
        с паузой 500 мкс, CRC = 0x10000 - сумма первых 14 байтов);
        тумблеры Слот/Пакет/Ядро на веб-странице; период слота настраиваемый;
        веб-конфиг сохраняется в SPIFFS (/cc.cfg) и переживает перезагрузку;
        лог в ОЗУ (16 КБ), запись на SPIFFS только при заполнении или Стоп;
        кнопки переименованы по мануалу: CC, SL, OK, SET+, SET-, MENU;
        лампа FIX (гипотеза: биты 0x01/0x02 байта d4 кадра 0x35D).

  По умолчанию (всё рабочее сразу): формат A, Слот ВКЛ (100 мс), Пакет ВКЛ.
  Плата: ESP32. Partition Scheme с OTA-разделом (например, "Default 4MB with spiffs").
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
#define PKT_RETRY_MS       300     // шлюз DLL: ретрай пакета
#define PKT_TIMEOUT_MS     1000    // шлюз DLL: снятие по тайм-ауту
#define PKT_MAX_RETRY      3

// Раскладка кнопок — код в d1 (формат A). Имена по мануалу Гранта ФЛ:
#define BIT_CC_ON   0x01   // CC    — тумблер круиза (повторное — выкл)
#define BIT_SL_ON   0x02   // SL    — тумблер ограничителя (повторное — выкл)
#define BIT_OK      0x04   // OK    — отмена активного режима
#define BIT_SET_P   0x08   // SET+  — фиксация скорости / +
#define BIT_SET_M   0x10   // SET-  — минус скорости (порядок 10/20 — гипотеза)
#define BIT_MENU    0x20   // MENU  — меню (порядок 10/20 — гипотеза)

// Идентификаторы UDS-канала (нужны до RX-диспетчера)
#ifndef UDS_TX_ID
#define UDS_TX_ID 0x7E0
#endif
#ifndef UDS_RX_ID
#define UDS_RX_ID 0x7E8
#endif

// ============================================================
//  ПРЕДВАРИТЕЛЬНЫЕ ОБЪЯВЛЕНИЯ (фикс ошибки CI 'canSend' not declared)
// ============================================================
bool canSend(uint32_t id, const uint8_t *d, uint8_t len);
void onCanFrame(uint32_t id, uint8_t len, const uint8_t *d, bool isTx);
void logFrame(uint32_t t, bool tx, uint16_t id, uint8_t dlc, const uint8_t *d);
void logFlush();
void recStart();
void recStop();
void webSetup();
void cruiseScheduler();
void pktSend(uint8_t eventIdx);
void pktTick();
void mmcUdsOnCan(const uint8_t *d, uint8_t len);
void cfgLoad();
void cfgSave();
extern bool     g_rec;
extern uint8_t  g_stack;
extern File     g_logFile;
extern uint32_t g_logCount;
extern bool     g_logOverflow;

WebServer server(80);

// ---------- Статус от ЭБУ (RX) ----------
bool     g_cruiseOn = false, g_slOn = false, g_brake = false, g_fixOn = false;
uint8_t  g_stD4 = 0;        // копия d4 кадра 0x35D
uint8_t  g_stD5 = 0;
int      g_setSpeed = -1;   // уставка из 0x0555 (d1 - 0x28)
uint32_t tLast35D = 0, tLast2DE = 0, tLastCruiseTx = 0;
uint32_t g_ecuResp = 0;
char     g_lastTx[80] = "-";
uint32_t g_rxCount = 0;
bool     g_gatesBlocked = false;

// ---------- Круизный кадр 0x4A2 ----------
uint8_t  g_btnMask = 0;
uint8_t  g_counter = 0;
bool     g_permission = false;
uint8_t  g_fmt = 0;             // 0 = A (рабочий), 1 = B (DLL)
uint8_t  g_lastTxBytes[8] = {0};
uint32_t g_echoCnt = 0;
uint32_t g_btnSince = 0;

// ---------- Конфиг (SPIFFS /cc.cfg) ----------
bool     g_slotOn = true;       // ламповый поток 4A2
bool     g_pktOn  = true;       // пакетный уровень DLL
uint16_t g_period = 100;        // период слота, мс

// ---------- Пакетный уровень (порт mmc_can.dll) ----------
// Пакет 16 байтов: [00 00 00 00][07][тип][длина][тело 7 байтов][CRC_hi CRC_lo]
// На шину уходит ДВУМЯ кадрами 0x4A2: pkt[0..7] и pkt[8..15], пауза 500 мкс.
uint8_t  g_pkt[16];
bool     g_pktActive = false;
uint8_t  g_pktEvent = 0;
uint32_t g_pktT = 0;
uint8_t  g_pktRetries = 0;
uint32_t g_pktCnt = 0;
char     g_pktInfo[48] = "-";

// Тела пакетов по событиям (из дампа DLL, слоты ea18..ea58):
// FA1 CC, FA2 SL, FA3 OK, FA4 SET+, FA5 SET-, FA6 MENU.
// Байт 11 пакета у FA5 (0x42-канал) — динамика DAT_10026c10, по умолчанию 00.
const uint8_t PKT_TYPE[6]  = {0xE0, 0xE0, 0xE0, 0xE0, 0xE0, 0xE3};
const uint8_t PKT_LEN[6]   = {0x05, 0x05, 0x05, 0x05, 0x05, 0x04};
const uint8_t PKT_BODY[6][7] = {
  {0x2F, 0x00, 0x0A, 0x06, 0xFF, 0xAA, 0xAA},  // FA1 CC
  {0x2F, 0x00, 0x0A, 0x00, 0x00, 0xAA, 0xAA},  // FA2 SL
  {0x2F, 0x00, 0x0D, 0x06, 0xFF, 0xAA, 0xAA},  // FA3 OK
  {0x2F, 0x00, 0x0D, 0x00, 0x00, 0xAA, 0xAA},  // FA4 SET+
  {0x2F, 0x00, 0x42, 0x07, 0x00, 0xAA, 0xAA},  // FA5 SET- (байт динамики = 00)
  {0x14, 0xFF, 0xFF, 0xFF, 0xAA, 0xAA, 0xAA},  // FA6 MENU (E3)
};

void pktBuild(uint8_t ev) {
  memset(g_pkt, 0, 16);
  g_pkt[4] = 0x07;
  g_pkt[5] = PKT_TYPE[ev];
  g_pkt[6] = PKT_LEN[ev];
  memcpy(&g_pkt[7], PKT_BODY[ev], 7);
  uint32_t s = 0;
  for (uint8_t i = 0; i < 14; i++) s += g_pkt[i];
  uint16_t c = (uint16_t)(0x10000u - s);
  g_pkt[14] = (uint8_t)(c >> 8);
  g_pkt[15] = (uint8_t)(c & 0xFF);
  snprintf(g_pktInfo, sizeof(g_pktInfo), "E%02X crc=%02X%02X", PKT_TYPE[ev], g_pkt[14], g_pkt[15]);
}

void pktSend(uint8_t ev) {
  pktBuild(ev);
  g_pktEvent = ev;
  g_pktT = millis();
  g_pktRetries = 1;
  g_pktActive = true;
  g_pktCnt++;
  if (canSend(CRUISE_ID, g_pkt, 8)) {
    delayMicroseconds(500);                     // пауза как в DLL
    canSend(CRUISE_ID, g_pkt + 8, 8);
  }
}

void pktTick() {
  if (!g_pktActive) return;
  uint32_t now = millis();
  if (now - g_pktT >= PKT_RETRY_MS) {
    if (g_pktRetries >= PKT_MAX_RETRY || now - g_pktT > PKT_TIMEOUT_MS) {
      g_pktActive = false;
      return;
    }
    g_pktRetries++;
    g_pktT = now;
    if (canSend(CRUISE_ID, g_pkt, 8)) {
      delayMicroseconds(500);
      canSend(CRUISE_ID, g_pkt + 8, 8);
    }
  }
}

// ============================================================
//  Защитный байт кадра 0x4A2 (формат B) — алгоритм из дампа DLL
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

bool canSend(uint32_t id, const uint8_t *d, uint8_t len) {
  twai_message_t m;
  m.identifier = id;
  m.extd = 0; m.rtr = 0;
  m.data_length_code = len;
  for (uint8_t i = 0; i < 8; i++) m.data[i] = (i < len) ? d[i] : 0;
  bool ok = twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK;
  if (ok) logFrame(millis(), true, (uint16_t)id, len, d);
  return ok;
}

// Отправка круизного слота
void cruiseSendNow() {
  uint8_t d[8] = {0};
  if (g_fmt == 0) {
    d[1] = g_btnMask;               // формат A: код кнопки в d1
  } else {
    uint8_t stat = g_stD5 & 0x0F;
    uint8_t b1 = stat | (g_counter << 4);
    d[0] = g_btnMask;
    d[1] = b1;
    d[2] = mmcChecksum(g_btnMask, b1);
  }
  if (canSend(CRUISE_ID, d, 8)) {
    snprintf(g_lastTx, sizeof(g_lastTx), "%02X %02X %02X %02X %02X %02X %02X %02X",
             d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
    memcpy(g_lastTxBytes, d, 8);
    tLastCruiseTx = millis();
    if (g_fmt == 1) {
      g_counter = (g_counter + 1) & 0x0F;
      g_btnMask = 0;
    }
  }
}

// Планировщик слота 0x4A2 (тумблер Слот на странице)
void cruiseScheduler() {
  if (!g_slotOn) return;
  uint32_t now = millis();
  if (now - tLastCruiseTx < g_period) return;

#if BENCH_MODE
  if (g_btnMask) cruiseSendNow();
  g_gatesBlocked = false;
#else
  bool live = (now - tLast2DE) < LIVENESS_TIMEOUT;
  bool gateOk = g_permission && (!GATES_ENABLE || (live && (g_stD4 & 0xC0)));
  g_gatesBlocked = (g_btnMask != 0) && !gateOk;
  if (!gateOk) return;
  cruiseSendNow();
#endif

  // формат A: аналог пачки до 20 повторов (700 мс) — держим кнопку в потоке,
  // гасим по тайм-ауту 15 с или по ответу ЭБУ (см. onCanFrame)
  if (g_fmt == 0 && g_btnMask && g_btnSince && now - g_btnSince > 15000) {
    g_btnMask = 0;
    g_btnSince = 0;
  }
}

// ============================================================
//  RX-диспетчер
// ============================================================
void onCanFrame(uint32_t id, uint8_t len, const uint8_t *d, bool isTx) {
  uint32_t now = millis();
  logFrame(now, isTx, (uint16_t)id, len, d);
  if (isTx) return;

  switch (id) {
    case 0x35D:
      tLast35D = now;
      g_stD4 = d[4];
      g_stD5 = d[5];
      g_cruiseOn = d[4] & 0x40;   // жёлтая — круиз включён
      g_slOn     = d[4] & 0x80;   // оранжевая — SL
      g_brake    = d[4] & 0x10;
      g_fixOn    = d[4] & 0x03;   // гипотеза: зелёная FIX — биты 0x01/0x02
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
        if (g_fmt == 0) { g_btnMask = 0; g_btnSince = 0; }
      }
    } break;

    case UDS_RX_ID:
      mmcUdsOnCan(d, len);
      break;

    default:
      break;
  }
}

// ============================================================
//  UDS-клиент (без изменений от 2.7)
// ============================================================
// UDS_TX_ID / UDS_RX_ID определены выше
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

void udsSendFC() {
  uint8_t f[8] = {0x30, 0x00, 0x00, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA};
  canSend(UDS_TX_ID, f, 8);
}

void mmcUdsOnCan(const uint8_t *d, uint8_t len) {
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
    udsSendFC();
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

void udsOpenSession() { uint8_t p[] = {0x10, 0x01}; udsSendTo(UDS_TX_ID, p, 2); udsState = UDS_SESS_OPENING; udsErr[0] = 0; }
void udsReadVin()     { uint8_t p[] = {0x22, 0x00, 0x90}; udsVin[0] = 0; udsWantVin = true; udsSendTo(UDS_TX_ID, p, 3); udsState = UDS_VIN_WAIT; }
void udsEcuReset()    { uint8_t p[] = {0x11, 0x01}; udsSendTo(UDS_TX_ID, p, 2); udsState = UDS_IDLE; }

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
//  Конфиг: SPIFFS /cc.cfg — формат "k=v" построчно
// ============================================================
void cfgLoad() {
  if (!SPIFFS.exists("/cc.cfg")) return;
  File f = SPIFFS.open("/cc.cfg", FILE_READ);
  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    int eq = line.indexOf('=');
    if (eq <= 0) continue;
    String k = line.substring(0, eq);
    int v = line.substring(eq + 1).toInt();
    if      (k == "fmt")   g_fmt    = v ? 1 : 0;
    else if (k == "stk")   g_stack  = v ? 1 : 0;
    else if (k == "slot")  g_slotOn = v != 0;
    else if (k == "pkt")   g_pktOn  = v != 0;
    else if (k == "per")   g_period = constrain(v, 20, 2000);
  }
  f.close();
}

void cfgSave() {
  File f = SPIFFS.open("/cc.cfg", FILE_WRITE);
  if (!f) return;
  f.printf("fmt=%u\nstk=%u\nslot=%d\npkt=%d\nper=%u\n",
           g_fmt, g_stack, g_slotOn ? 1 : 0, g_pktOn ? 1 : 0, g_period);
  f.close();
}

// ============================================================
//  Лог: ОЗУ-буфер 16 КБ + SPIFFS (запись при заполнении или Стоп)
// ============================================================
bool     g_rec = false;
uint8_t  g_stack = 0;
File     g_logFile;
uint32_t g_logCount = 0;
bool     g_logOverflow = false;
#define LOG_BUF_N 16384
uint8_t  g_logBuf[LOG_BUF_N];
size_t   g_logLen = 0;

#define TAPE_N 64
struct TapeEnt { uint32_t t; bool tx; uint16_t id; uint8_t dlc; uint8_t d[8]; };
TapeEnt  g_tape[TAPE_N];
uint8_t  g_tapePos = 0, g_tapeCnt = 0;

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
    if (g_logLen + (size_t)n <= LOG_BUF_N) {
      memcpy(g_logBuf + g_logLen, line, (size_t)n);
      g_logLen += (size_t)n;
      g_logCount++;
    }
  }
  if (g_logLen > LOG_BUF_N - 512) logFlush();   // записываем только при заполнении
}

void logFlush() {
  if (g_logLen && g_logFile) {
    g_logFile.write(g_logBuf, g_logLen);
    g_logLen = 0;
  }
  if (g_logFile) {
    uint32_t freeB = SPIFFS.totalBytes() - SPIFFS.usedBytes();
    if (freeB < 65536 && g_rec) {
      g_rec = false;
      g_logFile.close();
      g_logOverflow = true;
    }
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
<title>Гранта CAN — CC 2.9</title><style>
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
button.act{border-color:var(--yel);color:var(--yel)}
.lamp{display:inline-flex;align-items:center;gap:6px;border:1px solid var(--line);border-radius:8px;padding:6px 10px;font-size:13px;color:var(--dim)}
.lamp b{width:10px;height:10px;border-radius:50%;background:#333;display:inline-block}
.lamp.on{color:var(--tx)}.lamp.on b{background:var(--grn);box-shadow:0 0 6px var(--grn)}
.mono{font-family:ui-monospace,Menlo,Consolas,monospace;font-size:13px;color:var(--dim)}
select,input[type=text],input[type=file]{background:#1d2833;color:var(--tx);border:1px solid var(--line);border-radius:8px;padding:8px}
.tape{max-height:220px;overflow:auto;background:#0e141b;border:1px solid var(--line);border-radius:8px;padding:8px;font-family:ui-monospace,Menlo,Consolas,monospace;font-size:12px;white-space:pre}
.foot{color:var(--dim);font-size:12px;text-align:center;margin:20px 0}
</style></head><body><div class="wrap">
<h1>Гранта CAN <span class="badge">CC 2.9</span></h1>

<div class="card"><h2>Панель круиза</h2>
<div class="row">
<button onclick="btn('ccon')">CC</button>
<button onclick="btn('slon')">SL</button>
<button onclick="btn('off')">OK</button>
<button onclick="btn('set')">SET+</button>
<button onclick="btn('plus')">SET&minus;</button>
<button onclick="btn('minus')">MENU</button>
<button onclick="btn('zero')" style="border-color:#888">СБРОС d1</button>
<button id="fmtb" onclick="fmtTgl()">Формат: A</button>
</div>
<div class="row" style="margin-top:10px">
<button id="slotb" onclick="cfgSet('slot')">Слот: ВКЛ</button>
<button id="pktb" onclick="cfgSet('pkt')">Пакет: ВКЛ</button>
<span>Период слота, мс: <input type="text" id="per" size="5"> <button onclick="cfgPer()">OK</button></span>
</div>
<div class="row" style="margin-top:10px">
<span class="lamp" id="lC"><b></b>Cruise on</span>
<span class="lamp" id="lS"><b></b>SL</span>
<span class="lamp" id="lB"><b></b>STOP</span>
<span class="lamp" id="lF"><b></b>FIX</span>
</div>
<div class="row" style="margin-top:10px">
<span>Режим (d5): <span class="mono" id="mode">0</span></span>
<span>Уставка: <span class="mono" id="spd">&mdash;</span></span>
<span>Ответов ЭБУ: <span class="mono" id="resp">0</span></span>
<span>Эхо: <span class="mono" id="echo">0</span></span>
</div>
<div class="mono" style="margin-top:8px" id="lasttx">TX 0x4A2: &mdash;</div>
<div class="mono" id="pktinfo">Пакет: &mdash;</div>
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

<div class="foot">CC 2.9 &middot; ESP32 &middot; TWAI 500 кбит/с &middot; пакеты DLL двухкадровые, CRC по сумме</div>
</div>
<script>
function el(id){return document.getElementById(id);}
async function btn(k){try{await fetch('/api/btn?b='+k);}catch(e){}}
async function uds(c){try{await fetch('/api/uds?c='+c);}catch(e){}}
async function fmtTgl(){try{await fetch('/api/fmt');}catch(e){}}
async function cfgSet(k){try{await fetch('/api/cfg?k='+k);}catch(e){}}
function cfgPer(){fetch('/api/cfg?per='+el('per').value).then(st).catch(st);}
function recTgl(){var b=el('recb');var go=(b.dataset.on=='1')?0:1;
 fetch('/api/rec?go='+go+'&stk='+el('stk').value).then(st).catch(st);}
function clearLog(){fetch('/api/rec/clear').then(st).catch(st);}
function clearTape(){fetch('/api/tape/clear').then(tape).catch(tape);}
function otaWait(){el('otamsg').textContent='Загрузка прошивки... не выключайте питание.';}
function setLamp(id,v){el(id).classList.toggle('on',!!v);}
async function st(){
 var s;try{s=await fetch('/api/state').then(function(r){return r.json();});}catch(e){return;}
 setLamp('lC',s.cruiseOn);setLamp('lS',s.slOn);setLamp('lB',s.brake);setLamp('lF',s.fix);
 el('mode').textContent=s.d5;
 el('spd').textContent=(s.spd>=0)?s.spd+' км/ч':'\u2014';
 el('resp').textContent=s.resp;
 el('echo').textContent=s.echo;
 el('fmtb').textContent='Формат: '+(s.fmt==0?'A (кнопка в d1)':'B (DLL)');
 el('slotb').textContent='Слот: '+(s.slot?'ВКЛ':'выкл');
 el('slotb').className=s.slot?'act':'';
 el('pktb').textContent='Пакет: '+(s.pkt?'ВКЛ':'выкл');
 el('pktb').className=s.pkt?'act':'';
 el('lasttx').textContent='TX 0x4A2: '+s.lastTx+(s.blocked?'  (вентили: шина неактивна)':'')+'  · RX: '+s.rx;
 el('pktinfo').textContent='Пакет: '+s.pktInfo+'  · послано: '+s.pktCnt;
 var b=el('recb');
 if(s.rec){b.textContent='Стоп';b.className='red';b.dataset.on='1';}
 else{b.textContent='Старт';b.className='grn';b.dataset.on='0';}
 el('recinfo').textContent='записей: '+s.cnt+' · свободно: '+s.free+' КБ'+(s.ovf?' · ЛОГ ПЕРЕПОЛНЕН, запись остановлена':'');
 el('udsst').textContent='UDS: '+s.udsSt+' · запрос: '+s.udsReq+' · ответ: '+s.udsRsp+(s.udsErr?' · '+s.udsErr:'');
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
    char buf[760];
    snprintf(buf, sizeof(buf),
      "{\"cruiseOn\":%d,\"slOn\":%d,\"brake\":%d,\"fix\":%d,\"d5\":%u,\"spd\":%d,\"resp\":%lu,\"fmt\":%u,\"echo\":%lu,"
      "\"lastTx\":\"%s\",\"blocked\":%s,\"rx\":%lu,\"rec\":%d,\"cnt\":%lu,\"free\":%lu,\"ovf\":%d,"
      "\"slot\":%d,\"pkt\":%d,\"per\":%u,\"pktCnt\":%lu,\"pktInfo\":\"%s\","
      "\"udsSt\":\"%s\",\"udsReq\":\"%s\",\"udsRsp\":\"%s\",\"udsErr\":\"%s\",\"vin\":\"%s\"}",
      g_cruiseOn ? 1 : 0, g_slOn ? 1 : 0, g_brake ? 1 : 0, g_fixOn ? 1 : 0,
      g_stD5 & 0x0F, g_setSpeed, (unsigned long)g_ecuResp,
      (unsigned)g_fmt, (unsigned long)g_echoCnt,
      g_lastTx, blocked, (unsigned long)g_rxCount, g_rec ? 1 : 0,
      (unsigned long)g_logCount, (unsigned long)(freeB / 1024), g_logOverflow ? 1 : 0,
      g_slotOn ? 1 : 0, g_pktOn ? 1 : 0, g_period,
      (unsigned long)g_pktCnt, g_pktInfo,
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
    if (server.hasArg("k")) {
      String k = server.arg("k");
      if      (k == "slot") g_slotOn = !g_slotOn;
      else if (k == "pkt")  g_pktOn  = !g_pktOn;
      cfgSave();
    }
    if (server.hasArg("per")) {
      int v = server.arg("per").toInt();
      if (v >= 20 && v <= 2000) { g_period = v; cfgSave(); }
    }
    server.send(200, "text/plain", "ok");
  });

  server.on("/api/btn", []() {
    if (server.hasArg("b")) {
      String b = server.arg("b");
      uint8_t bit = 0;
      uint8_t ev = 0xFF;
      if      (b == "ccon")  { bit = BIT_CC_ON; ev = 0; }
      else if (b == "slon")  { bit = BIT_SL_ON; ev = 1; }
      else if (b == "off")   { bit = BIT_OK;    ev = 2; }
      else if (b == "set")   { bit = BIT_SET_P; ev = 3; }
      else if (b == "plus")  { bit = BIT_SET_M; ev = 4; }
      else if (b == "minus") { bit = BIT_MENU;  ev = 5; }
      if (b == "zero") {
        g_btnMask = 0;
        g_btnSince = 0;
        server.send(200, "text/plain", "ok");
        return;
      }
      if (bit) {
        g_btnMask = bit;            // replace-семантика: чистый код кнопки
        g_btnSince = millis();
        g_permission = true;
        if (g_pktOn && ev != 0xFF) pktSend(ev);   // пакет DLL: два кадра
      }
    }
    server.send(200, "text/plain", "ok");
  });

  server.on("/api/rec", []() {
    int go = server.hasArg("go") ? server.arg("go").toInt() : -1;
    if (server.hasArg("stk")) {
      g_stack = server.arg("stk").toInt() ? 1 : 0;
      cfgSave();
    }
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
  Serial.printf("Конфиг: fmt=%u stk=%u slot=%d pkt=%d per=%u\n",
                g_fmt, g_stack, g_slotOn, g_pktOn, g_period);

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
  Serial.println("CC 2.9 запущена");
}

void loop() {
  server.handleClient();

  twai_message_t msg;
  while (twai_receive(&msg, 0) == ESP_OK) {
    g_rxCount++;
    onCanFrame(msg.identifier, msg.data_length_code, msg.data, false);
  }
  static uint32_t tRxInfo = 0;
  if (millis() - tRxInfo > 5000) {
    tRxInfo = millis();
    Serial.printf("[CAN] принято кадров: %lu\n", (unsigned long)g_rxCount);
  }

  cruiseScheduler();
  pktTick();
  udsService();
}
