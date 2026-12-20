#ifndef MMC_CORE_H
#define MMC_CORE_H

// =====================================================================
//  MMC CORE v1.1 — порт логики mmc_can.dll (Lada Granta FL)
//  Источник: чекпоинт v31.10; правки v1.1 по живому логу granta_log (8).
//
//  ЧТО ИЗМЕНИЛОСЬ ПРОТИВ v1.0 (причина: формат A доказан на шине):
//    * круизный кадр 0x4A2 по умолчанию строится в ФОРМАТЕ A:
//        d0 = 0, d1 = код кнопки (01 CC ON / 02 SL / 04 OFF / 08 SET /
//        10 +5 / 20 -5), d2 = 0, d3..d7 = 0.
//      ЭБУ подтверждённо реагирует на такой кадр лампами 35D:
//      0x01 -> d4=0x40 (Cruise on), 0x02 -> d4=0x80 (SL), 0x04 гасит.
//      Латентность 20..100 мс в обе стороны; лампа живёт ровно пока
//      бит присутствует в потоке (уровень, НЕ фронт).
//    * Формат B (DLL: маска в d0, статус|счётчик в d1, chk 0xF1) оставлен
//      под переключателем MMC_FMT=1 — в логе (8) доказан как мёртвый.
//    * СЕМАНТИКА УРОВНЯ: в формате A маска НЕ сбрасывается после отправки;
//      кнопка держится в потоке до mmcClearButtons()/mmcReleaseButton().
//      (В DLL сброс по фронту — оставлено только в формате B.)
//    * ЗАМЕНА вместо накопления: mmcPublishButton ставит чистый код
//      (в 2.7 это уже доказали — накопление 02->06->0E было багом).
//    * MMC_DIRECT_SESSION=1: запрос сеанса идёт сразу в SESSION без
//      рукопожатия — рабочий поток 4A2 в логах (7)(8) шёл без сердцебиения
//      и рукопожатия, ЭБУ их не требует. ID рукопожатия (TODO_DUMP) всё
//      ещё 0x000 — с прямыми нулями адаптер их и так не пускает.
//
//  Исходный порт: планировщик FUN_10006bd0, таблица шаблонов
//  0x1001e9c8..0x1001ea88 (12 слотов по 0x10); круизный кадр — слот e9e8.
//
//  ФОРМАТ ПАКЕТА DLL:
//    [0..5]  заголовок пакета (внутренний, на шину не уходит)
//    [6..13] полезная нагрузка CAN-кадра (DLC=8)  <-- эмулируем это
//    CRC16   = 0x10000 - Σ(14 байта)               (внутренний контроль MMC)
//  Весь модуль работает в координатах payload (байты 0..7 = байты 6..13 пакета).
// =====================================================================

#include <Arduino.h>

// ----------------------- КОНФИГУРАЦИЯ --------------------------------
// Формат круизного кадра 0x4A2:
//   0 = A (РАБОЧИЙ, доказан логом 8): d0=0, код кнопки в d1, без chk;
//   1 = B (порт DLL, мёртвый): маска в d0, chk 0xF1 в d2.
#define MMC_FMT 0

// 1 = запрос сеанса сразу переводит автомат в SESSION (без сердцебиения
// и рукопожатия). 0 = полный путь DLL (нужны TODO_DUMP ID рукопожатия).
#define MMC_DIRECT_SESSION 1

// ВНИМАНИЕ: ID и константные байты шаблонов нужно сверить с дампом
// (слоты 0x1001e9c8..0x1001ea88). Помечено TODO_DUMP.
static const uint32_t MMC_ID_CRUISE   = 0x4A2;  // круизный кадр (слот e9e8). TODO_DUMP: сверить
static const uint32_t MMC_ID_HS_REQ   = 0x000;  // рукопожатие, шаг 1 (слот e9c8). TODO_DUMP
static const uint32_t MMC_ID_HS_STEP2 = 0x000;  // рукопожатие, шаг 2 (слот e9d8). TODO_DUMP
static const uint32_t MMC_ID_HEARTBT  = 0x000;  // сердцебиение (пакет 02 01 ...). TODO_DUMP
static const uint32_t MMC_ID_EA08     = 0x000;  // слот ea08, 500 мс. TODO_DUMP

// Периоды (как в DLL)
static uint32_t MMC_PERIOD_CRUISE  = 100;   // DAT_10027ab4 — динамический период. TODO_DUMP
static const uint32_t MMC_PERIOD_HS_STEP2   = 300;
static const uint32_t MMC_PERIOD_CMD_FAST   = 300;
static const uint32_t MMC_PERIOD_CMD_SLOW   = 500;
static const uint32_t MMC_PERIOD_HEARTBEAT  = 1000;
static const uint32_t MMC_HS_TIMEOUT        = 3000;
static const uint32_t MMC_SESSION_SILENCE   = 2000;

// ----------------------- СОСТОЯНИЕ (зеркало DLL) ---------------------
enum MmcPhase : uint8_t {
  MMC_PHASE_OFF = 0,    // сеанса нет: сердцебиение раз в 1000 мс
  MMC_PHASE_HS_REQ,     // послали e9c8 (c44=1), ждём >=300 мс
  MMC_PHASE_HS_STEP2,   // послали e9d8 (c44->c40), ждём подтверждения
  MMC_PHASE_SESSION     // сеанс активен: полный планировщик
};

static MmcPhase  mmcPhase          = MMC_PHASE_OFF;
static uint8_t   mmcBtnMask        = 0;    // код кнопки в потоке (формат A — уровень)
static uint8_t   mmcStatus         = 0;    // *DAT_10027ad4: статус (бит0, бит1 — значимые)
static uint8_t   mmcCounter        = 0;    // DAT_100277c2: счётчик, mod 16 (только формат B)
static uint8_t   mmcSpeedTarget    = 0;    // DAT_10026c11 (слот ea08, байт 8) — кандидат: уставка
static uint8_t   mmcCmdDyn         = 0;    // DAT_10026c10 (слот ea58, байт 11)
static bool      mmcSessionReq     = false; // аналог изменения DAT_10027adb
static uint32_t  mmcTHeart         = 0;
static uint32_t  mmcTPhase         = 0;
static uint32_t  mmcTRxLast        = 0;
static uint32_t  mmcTCruise        = 0;
static uint32_t  mmcTEa08          = 0;
static uint32_t  mmcTFast          = 0;

// Телеметрия для веб-страницы скетча
static uint32_t  mmcTxCount        = 0;
static uint8_t   mmcLastPayload[8] = {0};
static uint8_t   mmcLastFrame[8]   = {0};

// Веса битов маски для защитного байта: 1,3,6,12,24,48,96,192
static const uint8_t MMC_BTN_WEIGHT[8] =
  {0x01, 0x03, 0x06, 0x0C, 0x18, 0x30, 0x60, 0xC0};

// ----------------------- ЗАЩИТНЫЙ БАЙТ (только формат B) -------------
// chk = 0xF1
//      ^ Σ(веса установленных битов маски)
//      ^ (байт1 & 0x02 ? 0x98 : 0)   — бит статуса 1
//      ^ (байт1 & 0x01 ? 0x4C : 0)   — бит статуса 0
//      ^ (байт1 & 0x80 ? 0xC9 : 0)   — счётчик, бит 3
//      ^ (байт1 & 0x40 ? 0xEA : 0)   — счётчик, бит 2
//      ^ (байт1 & 0x20 ? 0x75 : 0)   — счётчик, бит 1
//      ^ (байт1 & 0x10 ? 0xB4 : 0)   — счётчик, бит 0
static uint8_t mmcCheckByte(uint8_t mask, uint8_t statusByte) {
  uint8_t s = 0xF1;
  for (uint8_t i = 0; i < 8; i++)
    if (mask & (1u << i)) s ^= MMC_BTN_WEIGHT[i];
  if (statusByte & 0x02) s ^= 0x98;
  if (statusByte & 0x01) s ^= 0x4C;
  if (statusByte & 0x80) s ^= 0xC9;
  if (statusByte & 0x40) s ^= 0xEA;
  if (statusByte & 0x20) s ^= 0x75;
  if (statusByte & 0x10) s ^= 0xB4;
  return s;
}

// ----------------------- СБОРКА КРУИЗНОГО КАДРА ----------------------
// Формат A (MMC_FMT=0, рабочий):
//   d0 = 0; d1 = код кнопки; d2 = 0; d3..d7 = константы шаблона e9e8.
//   ЭБУ трактует d1 как УРОВЕНЬ: лампа горит, пока код в потоке.
//   Замечание по кодам: 0x01 (CC ON), 0x02 (SL), 0x04 (OFF), 0x08 (SET)
//   лежат в младшем ниббле d1; 0x10 (+5) и 0x20 (-5) попадают в старший —
//   в DLL-терминах это область счётчика, потому ламп от них и не было.
//   Коды скорости, вероятно, идут только пакетом (уровень 2 протокола).
// Формат B (MMC_FMT=1, порт DLL):
//   d0 = маска (сброс после отправки); d1 = (статус&0x0F)|(счётчик<<4);
//   d2 = защитный байт.
static uint8_t mmcCruiseConst[5] = {0x00, 0x00, 0x00, 0x00, 0x00};

static void mmcBuildCruisePayload(uint8_t *p) {
#if MMC_FMT == 0
  p[0] = 0;
  p[1] = mmcBtnMask;            // код кнопки, уровень в потоке
  p[2] = 0;
#else
  uint8_t b1 = (mmcStatus & 0x0F) | ((mmcCounter & 0x0F) << 4);
  p[0] = mmcBtnMask;
  p[1] = b1;
  p[2] = mmcCheckByte(mmcBtnMask, b1);
#endif
  p[3] = mmcCruiseConst[0];
  p[4] = mmcCruiseConst[1];
  p[5] = mmcCruiseConst[2];
  p[6] = mmcCruiseConst[3];
  p[7] = mmcCruiseConst[4];
}

// Сердцебиение: пакет 02 01 00 00 00 00 01 01 00 00 00 00 00 00 + CRC FF FB.
// На шину уходит payload[6..13] = 01 01 00 00 00 00 00 00.
static const uint8_t MMC_HEART_PAYLOAD[8] =
  {0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

// CRC пакета (внутренний формат MMC; для прямой эмуляции в ЭБУ не нужен,
// оставлено для полного соответствия 1:1 и отладки).
static uint16_t mmcPacketCrc(const uint8_t *payload14) {
  uint16_t sum = 0;
  for (uint8_t i = 0; i < 14; i++) sum += payload14[i];
  return (uint16_t)(0x10000u - sum);
}

// ----------------------- ШАБЛОНЫ ПЕРИОДИЧЕСКИХ СЛОТОВ ----------------
// Слоты ea08..ea88 из дампа. Заполнить байты по дампу (TODO_DUMP).
// ea08: период 500 мс, payload[2] (байт 8 пакета) = DAT_10026c11 (динамика)
// ea18/ea28/ea38/ea48: 300 мс, команды 0x0A / 0x0D / 0x42
// ea58: 300 мс, payload[5] (байт 11 пакета) = DAT_10026c10 (динамика)
// ea68/ea78/ea88: 300 мс
struct MmcSlot {
  uint32_t       id;
  uint32_t       period;
  const uint8_t *tpl;   // 8 байт payload шаблона
};

// TODO_DUMP: заменить нули на реальные payload из дамп-слотов
static const uint8_t MMC_TPL_EA08[8] = {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
static const uint8_t MMC_TPL_EA18[8] = {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
static const uint8_t MMC_TPL_EA28[8] = {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
static const uint8_t MMC_TPL_EA38[8] = {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
static const uint8_t MMC_TPL_EA48[8] = {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
static const uint8_t MMC_TPL_EA58[8] = {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
static const uint8_t MMC_TPL_EA68[8] = {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
static const uint8_t MMC_TPL_EA78[8] = {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
static const uint8_t MMC_TPL_EA88[8] = {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00};

static const MmcSlot MMC_SLOTS[] = {
  {0x000, MMC_PERIOD_CMD_SLOW, MMC_TPL_EA08}, // ea08 — 500 мс, TODO_DUMP id
  {0x000, MMC_PERIOD_CMD_FAST, MMC_TPL_EA18}, // ea18 — 300 мс, TODO_DUMP id
  {0x000, MMC_PERIOD_CMD_FAST, MMC_TPL_EA28}, // ea28 — 300 мс
  {0x000, MMC_PERIOD_CMD_FAST, MMC_TPL_EA38}, // ea38 — 300 мс
  {0x000, MMC_PERIOD_CMD_FAST, MMC_TPL_EA48}, // ea48 — 300 мс
  {0x000, MMC_PERIOD_CMD_FAST, MMC_TPL_EA58}, // ea58 — 300 мс
  {0x000, MMC_PERIOD_CMD_FAST, MMC_TPL_EA68}, // ea68 — 300 мс
  {0x000, MMC_PERIOD_CMD_FAST, MMC_TPL_EA78}, // ea78 — 300 мс
  {0x000, MMC_PERIOD_CMD_FAST, MMC_TPL_EA88}, // ea88 — 300 мс
};
static const uint8_t MMC_SLOT_COUNT = sizeof(MMC_SLOTS) / sizeof(MMC_SLOTS[0]);
static uint32_t mmcTSlots[16];

// ----------------------- ШЛЮЗ ОТПРАВКИ -------------------------------
// Подключите сюда свой отправитель TWAI/CAN из основного скетча:
//   void mmcCanSend(uint32_t id, const uint8_t* data, uint8_t dlc) { ... }
//ext
extern void mmcCanSend(uint32_t id, const uint8_t *data, uint8_t dlc);

static void mmcSendPayload(uint32_t id, const uint8_t *p) {
  mmcCanSend(id, p, 8);
  memcpy(mmcLastPayload, p, 8);
  mmcTxCount++;
}

// ----------------------- ФАЗОВЫЙ АВТОМАТ -----------------------------
void mmcRequestSession() {
#if MMC_DIRECT_SESSION
  // Рабочий поток 4A2 (логи 7 и 8) шёл без сердцебиения и рукопожатия —
  // ЭБУ реагирует на круизный слот сразу. Пока ID рукопожатия не
  // заполнены (TODO_DUMP), прямой сеанс — единственный живой путь.
  if (mmcPhase == MMC_PHASE_OFF) {
    uint32_t now = millis();
    mmcPhase = MMC_PHASE_SESSION;
    for (uint8_t i = 0; i < MMC_SLOT_COUNT; i++) mmcTSlots[i] = now;
    mmcTCruise = now; mmcTEa08 = now; mmcTFast = now;
    mmcTRxLast = now;
  }
#else
  mmcSessionReq = true;
#endif
}

// Вызывать из RX-обработчика, когда пришло подтверждение рукопожатия
// (ID/содержимое ответа — TODO_DUMP: в DLL флаг c40 ставится по ответу).
void mmcConfirmSession() {
  if (mmcPhase == MMC_PHASE_HS_STEP2) {
    mmcPhase = MMC_PHASE_SESSION;
    uint32_t now = millis();
    for (uint8_t i = 0; i < MMC_SLOT_COUNT; i++) mmcTSlots[i] = now;
    mmcTCruise = now; mmcTEa08 = now; mmcTFast = now;
    mmcTRxLast = now;
  }
}

// Входящие кадры с шины: протолкните сюда RX из основного скетча —
// модуль сам обновит mmcTRxLast (тишина 2000 мс закрывает сеанс).
void mmcOnRxFrame(uint32_t id, const uint8_t *data, uint8_t dlc) {
  (void)id; (void)dlc;
  mmcTRxLast = millis();
  if (data && dlc >= 8) memcpy(mmcLastFrame, data, 8);
}

// ----------------------- ПУБЛИЧНОЕ API -------------------------------
// Установить код кнопки в поток. bitIndex: 0..5 -> 01/02/04/08/10/20.
// Формат A: ЗАМЕНА (чистый код, без накопления) — как в CC 2.7;
//           маска держится уровнем до mmcClearButtons()/mmcReleaseButton().
// Формат B: накопление по DLL (|=), сброс после отправки.
void mmcPublishButton(uint8_t bitIndex) {
  if (bitIndex < 8) {
#if MMC_FMT == 0
    mmcBtnMask = (1u << bitIndex);
#else
    mmcBtnMask |= (1u << bitIndex);
#endif
  }
}

// Отпустить кнопку: убрать код из потока (формат A, уровень).
void mmcReleaseButton() { mmcBtnMask = 0; }

void mmcClearButtons() { mmcBtnMask = 0; }

void mmcSetStatus(uint8_t st)      { mmcStatus = st & 0x0F; }
void mmcSetSpeedTarget(uint8_t v)  { mmcSpeedTarget = v; }   // DAT_10026c11
void mmcSetCmdDyn(uint8_t v)       { mmcCmdDyn = v; }        // DAT_10026c10
void mmcSetCruisePeriod(uint32_t ms) { MMC_PERIOD_CRUISE = ms; } // DAT_10027ab4

const char* mmcPhaseName() {
  switch (mmcPhase) {
    case MMC_PHASE_OFF:      return "OFF (heartbeat)";
    case MMC_PHASE_HS_REQ:   return "HANDSHAKE REQ";
    case MMC_PHASE_HS_STEP2: return "HANDSHAKE STEP2";
    case MMC_PHASE_SESSION:  return "SESSION";
  }
  return "?";
}

// ----------------------- ГЛАВНЫЙ ЦИКЛ --------------------------------
// Вызывать из loop() основного скетча на каждой итерации.
void mmcCoreLoop() {
  uint32_t now = millis();

  switch (mmcPhase) {

    case MMC_PHASE_OFF:
      // Пока DAT_10027bbc == 0 — сердцебиение раз в 1000 мс
      if (now - mmcTHeart >= MMC_PERIOD_HEARTBEAT) {
        mmcTHeart = now;
        mmcSendPayload(MMC_ID_HEARTBT, MMC_HEART_PAYLOAD);
      }
      if (mmcSessionReq) {
        mmcSessionReq = false;
        // Шаг 1 рукопожатия: слот e9c8, ставит c44=1
        static const uint8_t hsReq[8] = {0,0,0,0,0,0,0,0}; // TODO_DUMP payload e9c8
        mmcSendPayload(MMC_ID_HS_REQ, hsReq);
        mmcTPhase = now;
        mmcPhase  = MMC_PHASE_HS_REQ;
      }
      break;

    case MMC_PHASE_HS_REQ:
      // Шаг 2 рукопожатия: слот e9d8, не раньше чем через 300 мс
      if (now - mmcTPhase >= MMC_PERIOD_HS_STEP2) {
        static const uint8_t hsStep2[8] = {0,0,0,0,0,0,0,0}; // TODO_DUMP payload e9d8
        mmcSendPayload(MMC_ID_HS_STEP2, hsStep2);
        mmcTPhase = now;
        mmcPhase  = MMC_PHASE_HS_STEP2;
      }
      if (now - mmcTPhase > MMC_HS_TIMEOUT) { mmcPhase = MMC_PHASE_OFF; }
      break;

    case MMC_PHASE_HS_STEP2:
      // Ждём подтверждения (mmcConfirmSession) либо тайм-аут 3000 мс
      if (now - mmcTPhase > MMC_HS_TIMEOUT) { mmcPhase = MMC_PHASE_OFF; }
      break;

    case MMC_PHASE_SESSION: {
      // Круизный слот e9e8: динамический период DAT_10027ab4
      if (now - mmcTCruise >= MMC_PERIOD_CRUISE) {
        mmcTCruise = now;
        uint8_t p[8];
        mmcBuildCruisePayload(p);
        mmcSendPayload(MMC_ID_CRUISE, p);
#if MMC_FMT == 0
        // Формат A: маска НЕ сбрасывается — кнопка держится уровнем,
        // пока её не сняли mmcClearButtons()/mmcReleaseButton().
        // Лампа гаснет, когда код уходит из потока (доказано логом 8).
#else
        mmcBtnMask = 0;                        // DLL: маска — событие «по фронту»
        mmcCounter = (mmcCounter + 1) & 0x0F;  // счётчик mod 16 после отправки
#endif
      }
      // Слот ea08: 500 мс, динамика в байте 2 (DAT_10026c11)
      if (now - mmcTEa08 >= MMC_PERIOD_CMD_SLOW) {
        mmcTEa08 = now;
        uint8_t p[8];
        memcpy(p, MMC_TPL_EA08, 8);
        p[2] = mmcSpeedTarget;
        mmcSendPayload(MMC_SLOTS[0].id, p);
      }
      // Слоты 300 мс
      if (now - mmcTFast >= MMC_PERIOD_CMD_FAST) {
        mmcTFast = now;
        for (uint8_t i = 1; i < MMC_SLOT_COUNT; i++) {
          if (now - mmcTSlots[i] < MMC_PERIOD_CMD_FAST) continue;
          mmcTSlots[i] = now;
          uint8_t p[8];
          memcpy(p, MMC_SLOTS[i].tpl, 8);
          if (i == 5) p[5] = mmcCmdDyn; // ea58: байт 11 пакета = DAT_10026c10
          mmcSendPayload(MMC_SLOTS[i].id, p);
        }
      }
      // Закрытие сеанса после 2000 мс тишины
      if (now - mmcTRxLast > MMC_SESSION_SILENCE) mmcPhase = MMC_PHASE_OFF;
      break;
    }
  }
}

void mmcCoreBegin() {
  mmcPhase = MMC_PHASE_OFF;
  mmcTHeart = 0;  // первый такт сердцебиения уйдёт сразу
}

#endif // MMC_CORE_H
