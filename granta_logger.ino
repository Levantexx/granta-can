/*
  Granta CAN — CC 2.8
  2.8 — ВЕБ-КОНФИГ: все экспериментальные параметры переключаются со страницы
        и хранятся в SPIFFS (/cc.cfg), переживают перезагрузку:
          * формат кадра 0x4A2 (A/B);
          * стек записи (полный / круизный);
          * ПАКЕТ — пакетный уровень DLL (вкл/выкл с веб-страницы);
          * период слота 0x4A2 (поле ввода, 20..2000 мс);
          * ЯДРО MMC — mmc_core.h включается флагом, пересборка не нужна.
        Лог: буфер 16 КБ в ОЗУ, сброс в SPIFFS при заполнении/остановке —
        убраны 2-секундные принудительные сбросы (источник ступоров по 3 с).
  2.7 — REPLACE-семантика нажатий: каждое нажатие пишет в d1 ЧИСТЫЙ код кнопки,
        без накопления; кнопка СБРОС (btn('zero')) — d1 в 00 (аналог отпускания).
        ЭБУ трактует биты d1 как УРОВЕНЬ: лампа горит, пока бит есть в слоте.
  2.6 — формат кадра 0x4A2 переключается с веб-страницы:
    Формат A (по умолчанию, РАБОЧИЙ — лампы Cruise on/SL загорались в v31.9.4):
      d0 = 0, код кнопки в d1 (state), d2 = 0 — без счётчика и контрольной суммы,
      маска держится в потоке до реакции ЭБУ или 15 с;
    Формат B (DLL): маска в d0, (статус|счётчик<<4) в d1, защитный байт 0xF1 в d2,
      маска сбрасывается после отправки — как в mmc_can.dll. Доказанно не работает.
  2.5 — эхо-фильтр 0x4A2 (свои кадры != ответ ЭБУ, слот не закрывается);
        TX-кадры пишутся в лог; планировщик не сжигает слот при закрытых вентилях.
  2.4 — rx_queue_len 256, сброс лога по заполнению буфера.
*/

#include <WiFi.h>
#include <WebServer.h>
#include <SPIFFS.h>
#include <driver/twai.h>
#include <Update.h>

// ---------- MMC Core (порт mmc_can.dll) ----------
// Файл mmc_core.h лежит рядом со скетчем. Компилируется ВСЕГДА;
// включается флагом "Ядро MMC" с веб-страницы (g_core), сохраняется в /cc.cfg.
// Пока в mmc_core.h стоят TODO_DUMP (ID 0x000), адаптер mmcCanSend такие кадры
// на шину не пускает — шина остаётся чистой до заполнения шаблонов из дампа.
#include "mmc_core.h"

// ---------- Сеть ----------
const char* AP_SSID = "CANGR";
const char* AP_PASS = "granta2026";

// ---------- CAN ----------
#define CAN_TX_PIN  GPIO_NUM_16
#define CAN_RX_PIN  GPIO_NUM_17
#define CAN_BAUD    500000

// ---------- Круиз: параметры из mmc_can.dll ----------
#define CRUISE_ID          0x4A2
#define LIVENESS_TIMEOUT   2000    // тайм-аут живости 0x02DE, мс
#define GATES_ENABLE       0       // 1 — вентили DLL; 0 — слать всегда
#define BENCH_MODE         0       // 1 — стенд без ЭБУ: одна посылка на нажатие
#define BATCH_TIMEOUT_MS   15000   // формат A: кап пачки (аналог 20 повторов)

// Гипотеза раскладки битов маски кнопок — подтверждена лампами (лог 8):
//   01 = CC ON (лампа 0x40), 02 = SL (лампа 0x80), 04 = OFF (гасит активную),
//   08 = SET, 10 = +5, 20 = -5 — скорость не проверена на ходу.
#define BIT_CC_ON   0x01
#define BIT_SL_ON   0x02
#define BIT_OFF     0x04
#define BIT_SET     0x08
#define BIT_PLUS    0x10
#define BIT_MINUS   0x20

WebServer server(80);

// ---------- Статус от ЭБУ (RX) ----------
bool     g_cruiseOn = false, g_slOn = false, g_brake = false;
uint8_t  g_stD4 = 0;        // копия d4 кадра 0x35D
uint8_t  g_stD5 = 0;        // d5 -> статусный нибл 0x4A2 (гипотеза ad4 -> ad9)
int      g_setSpeed = -1;   // уставка из 0x0555 (d1 - 0x28)
uint32_t tLast35D = 0, tLast2DE = 0, tLastCruiseTx = 0;
uint32_t g_ecuResp = 0;
char     g_lastTx[80] = "-";
uint32_t g_rxCount = 0;     // всего принятых кадров (диагностика RX)
bool     g_gatesBlocked = false;

// ---------- Круизный кадр 0x4A2 ----------
uint8_t  g_btnMask = 0;     // маска текущего нажатия (код кнопки)
uint8_t  g_counter = 0;     // счётчик mod 16 (формат B)
bool     g_permission = false; // аналог DAT_10027abc: сбрасывается ответом ЭБУ
uint8_t  g_fmt = 0;         // формат кадра 0x4A2: 0 = A (рабочий v31.9.4), 1 = B (DLL)
uint8_t  g_lastTxBytes[8] = {0}; // последний отправленный 4A2 — для отсечения эха
uint32_t g_echoCnt = 0;     // счётчик эха 0x4A2 (свои кадры, вернувшиеся в RX)
uint32_t g_btnSince = 0;    // момент нажатия кнопки (формат A: тайм-аут пачки)

// ---------- ВЕБ-КОНФИГ (CC 2.8) ----------
uint32_t g_periodMs = 100;  // период слота 0x4A2 — задаётся с веб-страницы
bool     g_pkt  = false;    // ПАКЕТ: пакетный уровень DLL вкл/выкл
bool     g_core = false;    // ЯДРО MMC: фазовый автомат вместо cruiseScheduler

// ---------- Лог ----------
// CC 2.8: буфер в ОЗУ 16 КБ, сброс на SPIFFS при заполнении (~14 КБ) или стопе
// записи. Принудительный сброс раз в 2 с убран — он давал ступоры loop по 3 с.
bool     g_rec = false;
uint8_t  g_stack = 0;       // 0 = полный стек, 1 = только круизные кадры
File     g_logFile;
uint32_t g_logCount = 0;
bool     g_logOverflow = false;
#define LOG_BUF      16384
#define LOG_FLUSH_AT 14000
char     g_logBuf[LOG_BUF];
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

// ---------- предварительные объявления ----------
void onCanFrame(uint32_t id, uint8_t len, const uint8_t *d, bool isTx);
void logFrame(uint32_t t, bool tx, uint16_t id, uint8_t dlc, const uint8_t *d);
void logFlush();
void recStart();
void recStop();
void webSetup();
void mmcUdsOnCan(const uint8_t *d, uint8_t len);
void cfgSave();
void cfgLoad();

// ============================================================
//  ВЕБ-КОНФИГ: файл /cc.cfg в SPIFFS (CC 2.8)
// ============================================================
void cfgSave() {
  File f = SPIFFS.open("/cc.cfg", FILE_WRITE);
  if (!f) return;
  f.printf("fmt=%u\n",   g_fmt);
  f.printf("stack=%u\n", g_stack);
  f.printf("pkt=%u\n",   g_pkt ? 1 : 0);
  f.printf("core=%u\n",  g_core ? 1 : 0);
  f.printf("per=%lu\n",  (unsigned long)g_periodMs);
  f.close();
}

void cfgLoad() {
  if (!SPIFFS.exists("/cc.cfg")) return;
  File f = SPIFFS.open("/cc.cfg", FILE_READ);
  if (!f) return;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    int eq = line.indexOf('=');
    if (eq <= 0) continue;
    String k = line.substring(0, eq), v = line.substring(eq + 1);
    if      (k == "fmt")   g_fmt = v.toInt() ? 1 : 0;
    else if (k == "stack") g_stack = v.toInt() ? 1 : 0;
    else if (k == "pkt")   g_pkt = v.toInt() != 0;
    else if (k == "core")  g_core = v.toInt() != 0;
    else if (k == "per")   {
      long p = v.toInt();
      if (p >= 20 && p <= 2000) g_periodMs = (uint32_t)p;
    }
  }
  f.close();
}

// ============================================================
//  Защитный байт кадра 0x4A2 — алгоритм вычитан из дампа DLL:
//  старт 0xF1; бит7 маски -> ^0xC0 (даёт 0x31); далее ^0x60,^0x30,
//  ^0x18,^0x0C,^0x06,^0x03,^0x01 по битам маски;
//  по байту (статус | счётчик<<4): ^0xC9,^0xEA,^0x75,^0xB4;
//  по статусу: бит1 -> ^0x98, бит0 -> ^0x4C.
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
  if (ok) logFrame(millis(), true, (uint16_t)id, len, d); // TX в лог
  return ok;
}

// ---------- Адаптер MMC Core ----------
// Отправитель для mmc_core.h. Кадры с ID 0x000 (незаполненные TODO_DUMP)
// на шину не уходят — только предупреждение в Serial.
void mmcCanSend(uint32_t id, const uint8_t *data, uint8_t dlc) {
  if (id == 0x000) {
    static bool warned = false;
    if (!warned) {
      Serial.println("[MMC] слот с ID 0x000 пропущен — заполни TODO_DUMP в mmc_core.h");
      warned = true;
    }
    return;
  }
  if (!canSend(id, data, dlc)) return;
  if (id == CRUISE_ID) {
    snprintf(g_lastTx, sizeof(g_lastTx), "%02X %02X %02X %02X %02X %02X %02X %02X",
             data[0], data[1], data[2], data[3], data[4], data[5], data[6], data[7]);
    memcpy(g_lastTxBytes, data, 8);   // эхо-фильтр видит и кадры ядра
    tLastCruiseTx = millis();
  }
}

// бит маски 0x01..0x80 -> индекс 0..7
static uint8_t mmcBitIndex(uint8_t bit) {
  for (uint8_t i = 0; i < 8; i++) if (bit == (1u << i)) return i;
  return 0xFF;
}

// ============================================================
//  ПАКЕТНЫЙ УРОВЕНЬ mmc_can.dll (порт v31.9.4, тумблер "Пакет")
//  16-байтовый пакет DLL: [00 00 00 00][07][type][тело 8 байт][CRC_hi][CRC_lo].
//  На шину уходит ТОЛЬКО полезная нагрузка (байты 6..13) кадром 0x4A2 DLC=8;
//  CRC = 0x10000 - сумма первых 14 байтов — внутренний контроль MMC.
//  ВНИМАНИЕ (из 31.9.2): CRC шаблонов E1/E3/E5 с формулой не сходится —
//  сверить по дампу DLL. Динамический байт 11 (payload[5]) пишется только
//  в шаблон 0x42.
//  Шлюз "один запрос": ретрай 300 мс, снятие по ЛЮБОМУ принятому кадру
//  (кроме своего эха 4A2) или тайм-аут 1000 мс. На живой шине (35D/2DE идут
//  постоянно) это фактически ОДНА посылка на нажатие — как в DLL.
// ============================================================
uint8_t  g_pktBuf[16];
bool     g_pktGwOn = false;
uint32_t g_pktGwStart = 0, g_pktGwLast = 0;
uint32_t g_pktCnt = 0;
char     g_lastPkt[48] = "-";

uint16_t pktCrc(const uint8_t *p) {
  uint32_t s = 0;
  for (uint8_t i = 0; i < 14; i++) s += p[i];
  return (uint16_t)(0x10000u - (s & 0xFFFF));
}

void pktBuild(uint8_t type, const uint8_t *body) {
  memset(g_pktBuf, 0, sizeof(g_pktBuf));
  g_pktBuf[4] = 0x07;
  g_pktBuf[5] = type;
  for (uint8_t i = 0; i < 8; i++) g_pktBuf[6 + i] = body[i];
  uint16_t c = pktCrc(g_pktBuf);
  g_pktBuf[14] = (uint8_t)(c >> 8);
  g_pktBuf[15] = (uint8_t)(c & 0xFF);
}

void pktSend() {
  // на шину — только payload (байты 6..13 пакета), кадром 0x4A2 DLC=8
  if (canSend(CRUISE_ID, g_pktBuf + 6, 8)) {
    g_pktCnt++;
    snprintf(g_lastTx, sizeof(g_lastTx), "%02X %02X %02X %02X %02X %02X %02X %02X",
             g_pktBuf[6], g_pktBuf[7], g_pktBuf[8], g_pktBuf[9],
             g_pktBuf[10], g_pktBuf[11], g_pktBuf[12], g_pktBuf[13]);
    memcpy(g_lastTxBytes, g_pktBuf + 6, 8);   // свой кадр — для эхо-фильтра
    tLastCruiseTx = millis();
    snprintf(g_lastPkt, sizeof(g_lastPkt), "E0 tx=%lu crc=%02X%02X",
             (unsigned long)g_pktCnt, g_pktBuf[14], g_pktBuf[15]);
  }
}

void pktGwStart(uint8_t type, const uint8_t *body) {
  pktBuild(type, body);
  g_pktGwOn = true;
  g_pktGwStart = g_pktGwLast = millis();
  pktSend();
}

void pktScheduler() {
  if (!g_pktGwOn) return;
  uint32_t now = millis();
  if (now - g_pktGwLast < 300) return;          // ретрай 300 мс
  if (now - g_pktGwStart > 1000) {              // тайм-аут 1000 мс
    g_pktGwOn = false;
    return;
  }
  g_pktGwLast = now;
  pktSend();
}

// Код кнопки 0x01..0x20 -> событие 0xFA1..0xFA6 (порядок как в v31.9.2).
// Тело пакета события — ГИПОТЕЗА (параметр 0x0A + номер события).
void pktButtonEvent(uint8_t bit) {
  uint8_t idx = mmcBitIndex(bit);
  if (idx >= 6) return;
  uint16_t ev = 0xFA1 + idx;
  uint8_t body[8] = {0x0A, (uint8_t)(ev & 0xFF), (uint8_t)(ev >> 8), 0, 0, 0, 0, 0};
  pktGwStart(0xE0, body);
}

// Отправка круизного слота: формат A — код кнопки в d1, формат B — DLL.
void cruiseSendNow() {
  uint8_t d[8] = {0};
  if (g_fmt == 0) {
    // Формат A — рабочий формат v31.9.4: код кнопки в d1, d0 и d2 нули.
    d[1] = g_btnMask;
  } else {
    // Формат B — формат DLL: маска, статус|счётчик, защитный байт 0xF1.
    uint8_t stat = g_stD5 & 0x0F;
    uint8_t b1 = stat | (g_counter << 4);
    d[0] = g_btnMask;
    d[1] = b1;
    d[2] = mmcChecksum(g_btnMask, b1);
  }
  if (canSend(CRUISE_ID, d, 8)) {
    snprintf(g_lastTx, sizeof(g_lastTx), "%02X %02X %02X %02X %02X %02X %02X %02X",
             d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
    memcpy(g_lastTxBytes, d, 8);   // для отсечения эха
    tLastCruiseTx = millis();
    if (g_fmt == 1) {
      g_counter = (g_counter + 1) & 0x0F;
      g_btnMask = 0;             // DLL: маска очищается после отправки
    }
    // Формат A: маску держим до реакции ЭБУ или тайм-аута — см. cruiseScheduler
  }
}

// Планировщик слота 0x4A2: вентили как в DLL — живость 0x02DE (2000 мс)
// и допуск по битам 0xC0 в d4 статуса 0x35D.
void cruiseScheduler() {
  uint32_t now = millis();
  if (now - tLastCruiseTx < g_periodMs) return; // период задаётся с веб-страницы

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

  // Формат A: держим кнопку в потоке, пока ЭБУ не ответит или не выйдет кап.
  if (g_fmt == 0 && g_btnMask && g_btnSince && now - g_btnSince > BATCH_TIMEOUT_MS) {
    g_btnMask = 0;
    g_btnSince = 0;
  }
}

// ============================================================
//  RX-диспетчер — по таблице из дампа DLL
// ============================================================
void onCanFrame(uint32_t id, uint8_t len, const uint8_t *d, bool isTx) {
  uint32_t now = millis();
  logFrame(now, isTx, (uint16_t)id, len, d);
  if (isTx) return;
  mmcOnRxFrame(id, d, len);      // живость шины для MMC Core

  switch (id) {
    case 0x35D:
      tLast35D = now;
      g_stD4 = d[4];
      g_stD5 = d[5];
      mmcSetStatus(d[5] & 0x0F);   // статусный нибл для кадра 0x4A2
      g_cruiseOn = d[4] & 0x40;   // карта v24: 0x40 - круиз (жёлтая)
      g_slOn     = d[4] & 0x80;   // 0x80 - SL (оранжевая) — подтверждено логом 8
      g_brake    = d[4] & 0x10;   // тормоз: бит 0x10 байта d4 (карта v31.10)
      break;

    case 0x02DE:                  // живость шины
      tLast2DE = now;
      break;

    case 0x0555: {                // уставка скорости, поле d1 - 0x28
      int v = (int)d[1] - 0x28;
      if (v >= 0 && v < 400) g_setSpeed = v;
    } break;

    case 0x0551:                  // сессия: поля d1/d2/d3/d4 — действий нет
      break;

    case 0x4A2: {                 // ответ ЭБУ на наш круизный кадр
      // эхо: побайтное совпадение ИЛИ приём сразу после нашей передачи
      // (страховка от гонки, когда между TX и эхом уходит другой кадр)
      bool isEcho = (memcmp(d, g_lastTxBytes, 8) == 0) || (now - tLastCruiseTx < 10);
      if (isEcho) {
        g_echoCnt++;
        break;
      }
      g_ecuResp++;
      g_permission = false;     // настоящий ответ ЭБУ: DAT_10027abc сбрасывается
      if (g_fmt == 0) { g_btnMask = 0; g_btnSince = 0; } // пачка формата A завершена
      if (g_pktGwOn) g_pktGwOn = false;                  // снятие шлюза пакета
    } break;

    case UDS_RX_ID:
      mmcUdsOnCan(d, len);
      break;

    default:
      // снятие шлюза пакета по любому принятому кадру (v31.9.4).
      // На живой шине (2DE каждые 10 мс) это срабатывает сразу после
      // первой посылки — фактически один пакет на нажатие.
      if (g_pktGwOn) g_pktGwOn = false;
      break;                      // 0x4A4..0x4AE и прочие — только в лог
  }
}

// ============================================================
//  UDS-клиент: шаблоны слотов e9c8..ea88 из дампа DLL.
//  Транспорт: ISO-TP, Single Frame / First Frame / Consecutive.
//  Заполнение свободных байтов — 0xAA, как в шаблонах DLL.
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

void udsSendFC() {
  uint8_t f[8] = {0x30, 0x00, 0x00, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA};
  canSend(UDS_TX_ID, f, 8);
}

void mmcUdsOnCan(const uint8_t *d, uint8_t len) {
  uint8_t pci = d[0] >> 4;
  uint8_t n   = d[0] & 0x0F;

  if (pci == 0) {                              // Single Frame
    if (n >= 1 && d[1] == 0x7F) {              // негативный ответ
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
  } else if (pci == 1) {                       // First Frame
    udsRxTotal = ((uint16_t)(d[0] & 0x0F) << 8) | d[1];
    udsRxGot = 0; udsRxSn = 1; udsRxActive = true;
    for (uint8_t i = 0; i < 6 && udsRxGot < udsRxTotal && udsRxGot < sizeof(udsRxBuf); i++)
      udsRxBuf[udsRxGot++] = d[2 + i];
    udsSendFC();
    snprintf(udsLastRsp, sizeof(udsLastRsp), "FF, всего %u байт", udsRxTotal);
    udsErr[0] = 0;
  } else if (pci == 2 && udsRxActive) {        // Consecutive Frame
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
        udsVin[k] = 0;                          // ответ: 62 00 90 + VIN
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

// ---------- Команды UDS (кнопки веб-страницы) ----------
void udsOpenSession() {
  uint8_t p[] = {0x10, 0x01};                       // слот e9c8
  udsSendTo(UDS_TX_ID, p, 2);
  udsState = UDS_SESS_OPENING;
  udsErr[0] = 0;
}

void udsReadVin() {
  uint8_t p[] = {0x22, 0x00, 0x90};                 // слот e9d8: DID 0x0090 = VIN
  udsVin[0] = 0;
  udsWantVin = true;
  udsSendTo(UDS_TX_ID, p, 3);
  udsState = UDS_VIN_WAIT;
}

void udsEcuReset() {
  uint8_t p[] = {0x11, 0x01};                       // слот ea08
  udsSendTo(UDS_TX_ID, p, 2);
  udsState = UDS_IDLE;
}

void udsIoSwitch(uint8_t didLo, bool on) {          // слоты ea18..ea48
  uint8_t p[] = {0x2F, 0x00, didLo, (uint8_t)(on ? 0x06 : 0x00), (uint8_t)(on ? 0xFF : 0x00)};
  udsSendTo(UDS_TX_ID, p, 5);
}

void udsIo42(uint8_t hi, uint8_t lo) {              // слот ea58: значение 07 00 / 00 00
  uint8_t p[] = {0x2F, 0x00, 0x42, hi, lo};
  udsSendTo(UDS_TX_ID, p, 5);
}

void udsClearDtc(uint32_t ecu) {                    // слоты ea68..ea88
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
//  Лог: SPIFFS (файл /log.csv) + лента в ОЗУ для просмотра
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
  // лента в ОЗУ — всегда, для просмотра на странице
  TapeEnt &e = g_tape[g_tapePos];
  e.t = t; e.tx = tx; e.id = id; e.dlc = dlc;
  for (uint8_t i = 0; i < 8; i++) e.d[i] = d[i];
  g_tapePos = (g_tapePos + 1) % TAPE_N;
  if (g_tapeCnt < TAPE_N) g_tapeCnt++;

  if (!g_rec || !logFilter(id)) return;

  // строку собираем в отдельном буфере: усечение snprintf не портит g_logLen
  char line[128];
  int n = snprintf(line, sizeof(line), "%lu,%s,%03X,%d",
                   (unsigned long)t, tx ? "TX" : "RX", id, dlc);
  for (uint8_t i = 0; i < dlc && n > 0; i++)
    n += snprintf(line + n, sizeof(line) - n, ",%02X", d[i]);
  if (n > 0 && n < (int)sizeof(line) - 1) {
    line[n++] = '\n'; line[n] = '\0';
    if (g_logLen + (size_t)n > LOG_FLUSH_AT) logFlush(); // сброс только при заполнении
    if (g_logLen + (size_t)n <= sizeof(g_logBuf)) {
      memcpy(g_logBuf + g_logLen, line, (size_t)n);
      g_logLen += (size_t)n;
    }
  }
}

void logFlush() {
  if (g_logLen && g_logFile) {
    g_logFile.write((uint8_t*)g_logBuf, g_logLen);
    g_logLen = 0;
  }
  uint32_t freeB = SPIFFS.totalBytes() - SPIFFS.usedBytes();
  if (freeB < 65536 && g_rec) {          // меньше 64 КБ свободно — стоп
    g_rec = false;
    g_logFile.close();
    g_logOverflow = true;
  }
}

void recStart() {
  if (g_rec) return;
  SPIFFS.remove("/log.csv");             // новая сессия — с чистого файла
  g_logFile = SPIFFS.open("/log.csv", FILE_WRITE);
  g_logLen = 0; g_logCount = 0; g_logOverflow = false;
  g_rec = (bool)g_logFile;
  if (g_logFile) logFlush();             // создать файл на диске сразу
}

void recStop() {
  if (!g_rec) return;
  g_rec = false;
  logFlush();
  g_logFile.close();
}

// ============================================================
//  Веб-страница — по утверждённому мокапу v3
// ============================================================
const char PAGE_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Гранта CAN — CC 2.8</title><style>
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
button.act{border-color:var(--grn);color:var(--grn)}
.lamp{display:inline-flex;align-items:center;gap:6px;border:1px solid var(--line);border-radius:8px;padding:6px 10px;font-size:13px;color:var(--dim)}
.lamp b{width:10px;height:10px;border-radius:50%;background:#333;display:inline-block}
.lamp.on{color:var(--tx)}.lamp.on b{background:var(--grn);box-shadow:0 0 6px var(--grn)}
.mono{font-family:ui-monospace,Menlo,Consolas,monospace;font-size:13px;color:var(--dim)}
select,input[type=file],input[type=number]{background:#1d2833;color:var(--tx);border:1px solid var(--line);border-radius:8px;padding:8px}
.tape{max-height:220px;overflow:auto;background:#0e141b;border:1px solid var(--line);border-radius:8px;padding:8px;font-family:ui-monospace,Menlo,Consolas,monospace;font-size:12px;white-space:pre}
.foot{color:var(--dim);font-size:12px;text-align:center;margin:20px 0}
</style></head><body><div class="wrap">
<h1>Гранта CAN <span class="badge">CC 2.8</span></h1>

<div class="card"><h2>Панель круиза (MMC)</h2>
<div class="row">
<button onclick="btn('ccon')">CC ON</button>
<button onclick="btn('slon')">SL ON</button>
<button onclick="btn('off')">OFF</button>
<button onclick="btn('set')">SET</button>
<button onclick="btn('plus')">+5</button>
<button onclick="btn('minus')">&minus;5</button>
<button onclick="btn('zero')" style="border-color:#888">СБРОС d1</button>
<button id="fmtb" onclick="fmtTgl()">Формат: A</button>
</div>
<div class="row" style="margin-top:10px">
<button id="pktb" onclick="cfgSet('pkt')">Пакет: выкл</button>
<button id="coreb" onclick="cfgSet('core')">Ядро MMC: выкл</button>
<span>Период слота: <input type="number" id="per" min="20" max="2000" value="100" style="width:80px"> мс
<button onclick="cfgSet('per')">Задать</button></span>
</div>
<div class="row" style="margin-top:10px">
<span class="lamp" id="lC"><b></b>Cruise on</span>
<span class="lamp" id="lS"><b></b>SL</span>
<span class="lamp" id="lB"><b></b>STOP</span>
</div>
<div class="row" style="margin-top:10px">
<span>Режим (d5): <span class="mono" id="mode">0</span></span>
<span>Уставка: <span class="mono" id="spd">&mdash;</span></span>
<span>Ответов ЭБУ: <span class="mono" id="resp">0</span></span>
<span>Эхо: <span class="mono" id="echo">0</span></span>
<span>Пакетов: <span class="mono" id="pktn">0</span></span>
</div>
<div class="mono" style="margin-top:8px" id="lasttx">TX 0x4A2: &mdash;</div>
<div class="mono" id="lastpkt">Пакет: &mdash;</div>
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

<div class="foot">Диагностика (UDS) — как пользоваться
Как это работает. Модуль общается с ЭБУ по CAN на адресах 0x7E0 (запросы) и 0x7E8 (ответы), как это делает оригинальная DLL. Каждая команда оборачивается в ISO-TP: короткие уходят одним кадром (02 10 01 — «2 байта, сервис 10 01»), VIN принимается многофреймово — первый кадр, наш Flow Control 30 00 00, потом пакеты по номерам. Ответы проверяются: положительные разбираются, отрицательные (7F xx yy) показываются с кодом ошибки NRC. Кнопки не работают, пока сеанс не открыт — это как в реальной диагностике.

Кнопки секции по порядку
«Сеанс: открыть» — шлёт 10 01 (DiagnosticSessionControl). С этого начинается всё: сеанс живёт до ECU Reset или тайм-аута 3 с.
«Читать VIN» — шлёт 22 00 90, принимает 17 байт в многофреймовом режиме и показывает VIN строкой.
IO: DID 0x000A — вкл / выкл — шлёт 2F 00 0A 06 FF и 2F 00 0A 00 00. Если после «вкл» в байте d4 кадра 0x35D вспыхивает 0x80 или 0x40 — круиз активируется через диагностику, и стратегия эмуляции меняется.
IO: DID 0x000D — вкл / выкл — то же на второй канал (2F 00 0D…).
IO: DID 0x0042 — задать 07 00 / 00 00 — канал с динамическим значением (кандидат уставка скорости из DAT_10026c10).
ECU Reset — 11 01, закрывает сеанс штатно, как делает DLL.
Очистить DTC: 7E1 / 7E3 / 7E5 — три кнопки 14 FF FF FF на разные ЭБУ. Осторожно: сотрёт ошибки из памяти блоков.
Статусная строка — последний запрос и последний ответ в hex + текстовое состояние. Это же дублируется в ленте записи, если стек «только круизные кадры» не отфильтровал 0x7E0.
Порядок типового теста: открыть сеанс → читать VIN (проверка живого канала) → IO 0x000A вкл → смотреть панель круиза и 0x35D → IO 0x000A выкл → ECU Reset. Всё это при заведённом двигателе и зажигании.
</div>

<div class="foot">CC 2.8 &middot; ESP32 &middot; TWAI 500 кбит/с &middot; конфиг в SPIFFS</div>
</div>
<script>
function el(id){return document.getElementById(id);}
async function btn(k){try{await fetch('/api/btn?b='+k);}catch(e){}}
async function uds(c){try{await fetch('/api/uds?c='+c);}catch(e){}}
async function fmtTgl(){try{await fetch('/api/fmt');}catch(e){} st();}
async function cfgSet(k){
 try{
  if(k=='per'){ await fetch('/api/cfg?per='+el('per').value); }
  else{ var b=el(k+'b'); var v=(b.dataset.on=='1')?0:1; await fetch('/api/cfg?'+k+'='+v); }
 }catch(e){}
 st();
}
function recTgl(){var b=el('recb');var go=(b.dataset.on=='1')?0:1;
 fetch('/api/rec?go='+go+'&stk='+el('stk').value).then(st).catch(st);}
function clearLog(){fetch('/api/rec/clear').then(st).catch(st);}
function clearTape(){fetch('/api/tape/clear').then(tape).catch(tape);}
function otaWait(){el('otamsg').textContent='Загрузка прошивки... не выключайте питание.';}
function setLamp(id,v){el(id).classList.toggle('on',!!v);}
function setTgl(id,on,txt){var b=el(id);b.textContent=txt;
 b.dataset.on=on?'1':'0';b.classList.toggle('act',!!on);}
async function st(){
 var s;try{s=await fetch('/api/state').then(function(r){return r.json();});}catch(e){return;}
 setLamp('lC',s.cruiseOn);setLamp('lS',s.slOn);setLamp('lB',s.brake);
 el('mode').textContent=s.d5;
 el('spd').textContent=(s.spd>=0)?s.spd+' км/ч':'\u2014';
 el('resp').textContent=s.resp;
 el('echo').textContent=s.echo;
 el('pktn').textContent=s.pktcnt;
 el('fmtb').textContent='Формат: '+(s.fmt==0?'A (кнопка в d1)':'B (DLL)');
 setTgl('pktb',s.pkt,'Пакет: '+(s.pkt?'ВКЛ':'выкл'));
 setTgl('coreb',s.core,'Ядро MMC: '+(s.core?'ВКЛ':'выкл'));
 var perEl=el('per');
 if(document.activeElement!==perEl) perEl.value=s.per;
 el('lasttx').textContent='TX 0x4A2: '+s.lastTx+(s.blocked?'  (вентили: шина неактивна)':'')+'  · RX: '+s.rx+'  · MMC: '+s.mmc;
 el('lastpkt').textContent='Пакет: '+s.lastpkt;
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
    const char* mmcSt = g_core ? mmcPhaseName() : "off (cruiseScheduler)";
    uint32_t freeB = SPIFFS.totalBytes() - SPIFFS.usedBytes();
    char blocked[2] = "0";
#if !BENCH_MODE
    blocked[0] = g_gatesBlocked ? '1' : '0';
#endif
    char buf[900];
    snprintf(buf, sizeof(buf),
      "{\"cruiseOn\":%d,\"slOn\":%d,\"brake\":%d,\"d5\":%u,\"spd\":%d,\"resp\":%lu,\"fmt\":%u,\"echo\":%lu,"
      "\"lastTx\":\"%s\",\"blocked\":%s,\"rx\":%lu,\"rec\":%d,\"cnt\":%lu,\"free\":%lu,\"ovf\":%d,"
      "\"udsSt\":\"%s\",\"udsReq\":\"%s\",\"udsRsp\":\"%s\",\"udsErr\":\"%s\",\"vin\":\"%s\",\"mmc\":\"%s\","
      "\"pkt\":%d,\"core\":%d,\"per\":%lu,\"pktcnt\":%lu,\"lastpkt\":\"%s\"}",
      g_cruiseOn ? 1 : 0, g_slOn ? 1 : 0, g_brake ? 1 : 0,
      g_stD5 & 0x0F, g_setSpeed, (unsigned long)g_ecuResp,
      (unsigned)g_fmt, (unsigned long)g_echoCnt,
      g_lastTx, blocked, (unsigned long)g_rxCount, g_rec ? 1 : 0,
      (unsigned long)g_logCount, (unsigned long)(freeB / 1024), g_logOverflow ? 1 : 0,
      udsStateName(), udsLastReq, udsLastRsp, udsErr, udsVin, mmcSt,
      g_pkt ? 1 : 0, g_core ? 1 : 0, (unsigned long)g_periodMs,
      (unsigned long)g_pktCnt, g_lastPkt);
    server.send(200, "application/json", buf);
  });

  // ВЕБ-КОНФИГ (CC 2.8): любое изменение сохраняется в /cc.cfg
  server.on("/api/cfg", []() {
    if (server.hasArg("fmt"))  g_fmt = server.arg("fmt").toInt() ? 1 : 0;
    if (server.hasArg("stk"))  g_stack = server.arg("stk").toInt() ? 1 : 0;
    if (server.hasArg("pkt"))  g_pkt = server.arg("pkt").toInt() != 0;
    if (server.hasArg("core")) g_core = server.arg("core").toInt() != 0;
    if (server.hasArg("per")) {
      long p = server.arg("per").toInt();
      if (p >= 20 && p <= 2000) g_periodMs = (uint32_t)p;
    }
    cfgSave();
    server.send(200, "text/plain", "ok");
  });

  server.on("/api/fmt", []() {
    g_fmt = (g_fmt == 0) ? 1 : 0;
    if (g_fmt == 0) g_counter = 0;
    cfgSave();
    server.send(200, "text/plain", g_fmt ? "B" : "A");
  });

  server.on("/api/btn", []() {
    if (server.hasArg("b")) {
      String b = server.arg("b");
      uint8_t bit = 0;
      if      (b == "ccon")  bit = BIT_CC_ON;
      else if (b == "slon")  bit = BIT_SL_ON;
      else if (b == "off")   bit = BIT_OFF;
      else if (b == "set")   bit = BIT_SET;
      else if (b == "plus")  bit = BIT_PLUS;
      else if (b == "minus") bit = BIT_MINUS;
      if (b == "zero") {           // СБРОС — d1 в 00 (аналог отпускания кнопки)
        g_btnMask = 0;
        g_btnSince = 0;
        server.send(200, "text/plain", "ok");
        return;
      }
      if (bit) {
        g_btnMask = bit;            // чистый код кнопки, без накопления бит
        g_btnSince = millis();      // формат A: старт пачки повторов
        g_permission = true;        // как в DLL: нажатие активирует слот
        if (g_pkt) pktButtonEvent(bit);          // пакетный уровень: событие 0xFA1..0xFA6
        mmcRequestSession();                     // сеанс по требованию (ядро)
        uint8_t idx = mmcBitIndex(bit);
        if (idx != 0xFF) mmcPublishButton(idx);  // маска кнопки в MMC Core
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

  SPIFFS.begin(true);   // true = форматировать при первом запуске
  cfgLoad();            // CC 2.8: конфиг с веб-страницы переживает перезагрузку
  Serial.printf("Конфиг: fmt=%u stack=%u pkt=%d core=%d per=%lu мс\n",
                g_fmt, g_stack, g_pkt ? 1 : 0, g_core ? 1 : 0, (unsigned long)g_periodMs);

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

  mmcCoreBegin();   // ядро инициализируется всегда; работает только при g_core=1

  webSetup();
  server.begin();
  Serial.println("CC 2.8 запущена — все параметры переключаются с веб-страницы");
}

void loop() {
  server.handleClient();

  // приём CAN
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

  // планировщики: переключение с веб-страницы, без пересборки
  if (g_core) mmcCoreLoop();   // фазовый автомат MMC: сердцебиение / сеанс / слоты
  else        cruiseScheduler();
  pktScheduler();              // пакетный уровень DLL (если шлюз активен)
  udsService();

  // CC 2.8: периодического сброса лога НЕТ — буфер 16 КБ в ОЗУ,
  // пишется на SPIFFS только при заполнении или остановке записи
}
