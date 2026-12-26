/*

 *  КРУИЗ ГРАНТА v2.2 ТЕСТ (mmc_core 2.2-cruiz-f11-test) — веб-интерфейс по

 *  утверждённому макету:

 *  кнопки круиза через ядро, журнал CAN с фильтрами,


 *  OTA с инструкцией.

 *

 * ------------------------------------------------------------------

 *  mmc_core 2.1-core — Lada Granta, круиз-контроль на ESP32-S3 N16R8

 *  ЯДРО v2.1 строго по спецификации v2 (mmc_can.dll 3.1.3.0)

 * ------------------------------------------------------------------

 *

 *  Роли:

 *   - ЯДРО (разделы ЯДРО-0..ЯДРО-8): логика по спецификации v2 — на шину идут

 *     только кадры, внутренние ячейки DLL не воспроизводятся. Круиз-кадр 0x4A2

 *     периодом 100 мс: payload[0]=ad8, payload[1]=(FSM<<4)|cnt,

 *     payload[2]=C(ad8)^h(payload[1]); h(X) и C(ad8) — по разделам 3 и 3.2

 *     спецификации; постобработка после send: cnt+1, ad8=0, гашение ABC.

 *     FSM кнопок SET/UP/DOWN по таблицам 0xFA1/0xFA2/0xFA3 (обработчики через

 *     очередь событий, не периодикой). RX: 0x035D payload[4] -> ada;

 *     0x4A2 (кнопки руля, RX) -> изменение кнопок гасит ABC.

 *   - СКЕТЧ (транспорт и веб): TWAI на пинах 16/17, AP "cangr", веб-страница,

 *     журнал LittleFS, OTA, лампы КК от 35D (байт 4), скорость от 1F9,

 *     пауза периодики.

 *   - РЕЗЕРВНЫЙ КАНАЛ (ЯДРО-9, спека разд. 6): UDS в 0x7E0 single frame
 *     с добивкой AA. При старте — 10 01 (DefaultSession); кнопки RCR —
 *     2F 000A 06FF вкл / 2F 000A 0000 выкл; кнопка RST — поток 11 01
 *     (ECUReset) периодом 500 мс, пока гейт ABC закрыт. Диагностика не
 *     подчиняется гейту ABC и ПАУЗЕ — уходит напрямую через canSend.

 *

 *  КНОПКИ ИДУТ ЧЕРЕЗ ЯДРО: нажатие на странице -> событие в очередь FSM

 *  (1=SET, 3=UP, 4=DOWN, 5=OFF) -> обработчики меняют FSM/ad8 ->

 *  планировщик кладёт их в круиз-кадр 0x4A2.

 *

 *  Что смотреть на странице для сверки с DLL:

 *   fsmc — состояние FSM кнопки (0 idle / 1 нажата / 2 отпущена);

 *   p1   — payload[1] круиз-кадра ((FSM<<4)|cnt);

 *   cnt  — счётчик отправленных кадров (мл. ниббл);

 *   ada  — байт статуса из 35D payload[4];

 *   ad8  — аккумулятор команд (0x80 UP, 0x40 DOWN, 0x08 пульс SET);

 *   строки [FSM] — события FSM (биты гаснут после каждой отправки).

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

// ================= СОСТОЯНИЕ СКЕТЧА (объявлено до ядра) =================
struct St {
  int   speed    = 0;
  uint8_t lampCc = 0;        // лампа КК: 0 выкл, 1 жёлтый (включен), 3 зелёный (активен)
  bool canSeen = false;      // получен хоть один кадр 35D от ECM
  bool  ccBlink = false;     // мигание: бит 1 кадра 35D (orange_lamp_blinking_flag)
  bool  recording  = false;
  bool  modeFull   = true;
  uint8_t fsm = 0;
  String lastErr = "";
  uint32_t txOk  = 0;        // TX: кадр принят шиной (есть ACK)
  uint32_t txErr = 0;        // TX: ошибка передачи (нет ACK/шины)
  uint32_t p35d  = 0;        // фактический период 35D, мс (EMA)
} st;


uint32_t txPauseUntil = 0;
uint32_t last35dMs    = 0;       // метка последнего 35D (для измерения периода)       // ПАУЗА периодики (кнопка ПАУЗА 20С)

// --- харденинг RX: счётчики качества приёма ---
uint32_t rxGarbageTotal = 0;   // всего отброшенных битых кадров
uint32_t rxGarbageRun   = 0;   // битых подряд (порог рестарта = 30)
uint32_t rxValidTotal   = 0;   // всего валидных кадров
uint32_t rxRestartCount = 0;   // перезапусков TWAI
bool busOffWas          = false;  // BUS-OFF: ведётся восстановление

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

// ############# ЯДРО v2.1 — ПО СПЕЦИФИКАЦИИ v2 (mmc_can.dll 3.1.3.0) #############
// Внутренние ячейки DLL НЕ воспроизводятся — только кадры на шине (спека, разд. 1).

// --- ЯДРО-0: хуки ---
static inline uint32_t mmc_millis(void) { return millis(); }
bool mmc_tx(uint32_t id, const uint8_t *data, uint8_t len);
bool mmc_rx(uint32_t *id, uint8_t *len, uint8_t *data);
void mmc_post_event(uint32_t arg);

// --- ЯДРО-1: шаблоны TX-кадров (таблица 0x1001E9C8..0x1001EA98) ---
static const uint8_t MMC_TPL_CRUISE[8]     = {0,0,0,0,0,0,0,0};          // 0x1001E9E8: 0x04A2

// --- ЯДРО-2: глобалы (карта переменных, приложение B; BSS-обнуление) ---
typedef struct { uint8_t abc, ad8, ada; } mmc_g;   // 0x10027ABC / AD8 / ADA
static mmc_g G = {0, 0, 0};
static uint8_t  mmc_fsm_state = 0;   // FSM кнопки SET, 0x100277C3 (0/1/2)
static uint8_t  mmc_cnt = 0;         // счётчик payload[1] (мл. ниббл), +1 после send
static uint32_t mmc_sched_last_token = 0; // 0x10027AB8: метка последней отправки
static uint8_t  rxLastP1 = 0xFF, rxLastP2 = 0xFF; // для RX 0x4A2

// --- ЯДРО-3: константы (период 0x64 из инициализатора 0x10003A64) ---
#define MMC_TOKEN_MS       100    // период отправки 0x4A2 (0x10027AB4)
#define MMC_CAN_ID_CRUISE  0x4A2
#define MMC_FSM_OFF 0
#define MMC_FSM_PRESSED 1
#define MMC_FSM_RELEASE 2

// --- ЯДРО-4: h(X) и C(ad8) (спека v2, разд. 3 и 3.2) ---
// h(X) — XOR-цепочка установленных битов (0x08 и 0x04 не влияют):
// 0x80->C9, 0x40->EA, 0x20->75, 0x10->B4, 0x02->98, 0x01->4C.
// Таблица 3.1 — та же функция на X = (FSM<<4)|cnt. Проверено: контрольная
// последовательность 45 C8 69 91 84 BD воспроизводится.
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
    if (ad8 & 0x08)          c |= 0x08;   // F1->F9, B1->B9
    return c;
}

// --- ЯДРО-5: обработчики кнопок FSM (спека v2, разд. 4) ---
// 0xFA1 SET (0x10003ECC): 0->[ABC]=1,FSM=1; 1/2 при ada&3==0 -> 2/0,
// при ada&3!=0 -> ad8^=0x08; >=3 -> 0. Каждая ветка с отправкой: ABC=1
// (иначе кадр не уйдёт — постобработка гасит ABC после каждого кадра).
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
// 0xFA2 UP (0x100030D4): только при FSM != 0 -> ad8 ^= 0x80.
// Гейт ABC обработчик НЕ открывает (спека 4.2 права отправки не имеет):
// кадр уйдёт, только если гейт уже открыт, как в DLL. Иначе команда
// копится в ad8 и уходит с ближайшим кадром (или гаснет постобработкой).
static void mmc_handler_up(void) {
    if (mmc_fsm_state == 0) return;
    G.ad8 ^= 0x80;
    mmc_post_event(3);
}
// 0xFA3 DOWN (0x1000312C): FSM 0 — ничего; FSM 1 и ada&3==0 -> ad8^=0x08
// (пульс SET); FSM 1 и ada&3!=0 -> ad8^=0x40; FSM >= 2 -> ad8^=0x40
static void mmc_handler_down(void) {
    if (mmc_fsm_state == 0) return;
    if (mmc_fsm_state == 1 && (G.ada & 3) == 0) G.ad8 ^= 0x08;
    else                                        G.ad8 ^= 0x40;
    // Гейт ABC не открываем — как в DLL (спека 4.3).
    mmc_post_event(4);
}
// Очередь: 1 = SET, 3 = UP, 4 = DOWN, 5 = OFF (OFF в спеке отсутствует —
// принудительный сброс FSM/ad8/ABC для веб-кнопки).
static void mmc_fsm_run(uint32_t arg) {
    switch (arg) {
    case 1: mmc_handler_set(); break;
    case 3: mmc_handler_up(); break;
    case 4: mmc_handler_down(); break;
    case 5: mmc_fsm_state = 0; G.ad8 = 0; G.abc = 0; mmc_post_event(arg); break;
    default: break;
    }
}

// --- ЯДРО-6: планировщик (сборщик 0x10007AFC, интервал 0x10027AB4/AB8) ---
static void mmc_scheduler_step(void) {
    uint32_t now = mmc_millis();
    if (now - mmc_sched_last_token >= MMC_TOKEN_MS) {
        mmc_sched_last_token = now;
        if (G.abc != 0) {
            uint8_t frame[8] = {0,0,0,0,0,0,0,0};
            uint8_t p1 = (uint8_t)((mmc_fsm_state << 4) | (mmc_cnt & 0x0F));
            frame[0] = G.ad8;
            frame[1] = p1;
            frame[2] = (uint8_t)(mmc_c_const(G.ad8) ^ mmc_h(p1));
            // payload[3..7] = 0 (шаблон 0x1001E9E8)
            mmc_tx(MMC_CAN_ID_CRUISE, frame, 8);
            // постобработка после send (спека v2, разд. 3)
            mmc_cnt = (uint8_t)((mmc_cnt + 1) & 0x0F);
            G.ad8   = 0;
            if (mmc_fsm_state != 0 && (G.ada & 0xC0) == 0) G.abc = 0;
        }
    }
}

// --- ЯДРО-7: RX (спека v2, разд. 5 — только два ID, нужные для круиза) ---
// 0x035D: payload[4] -> ada; 0x04A2: изменение кнопок руля -> ABC = 0.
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

// --- ЯДРО-8: инициализация и главный цикл ядра ---
static void mmc_core_init(void) {
    mmc_fsm_state = 0; G.ad8 = 0; G.ada = 0; G.abc = 0; mmc_cnt = 0;
    mmc_sched_last_token = 0;
}
static void mmc_core_tick(void) {
    mmc_rx_dispatch();
    mmc_scheduler_step();
}

// ###################### КОНЕЦ ЯДРА / СКЕТЧ-ТРАНСПОРТ #####################

// ================= CAN =================
static const uint32_t ID_LAMPS   = 0x35D;
static const uint32_t ID_EXTRA   = 0x4A2;
static const uint32_t ID_SPEED   = 0x1F9;
static const uint32_t ID_DIAG_RESP = 0x7E8;

// ответ 7E8 парсим всегда: positive 0x50 / NRC 0x7F — это и есть рукопожатие UDS
uint8_t  udsResp[8]     = {0};
uint8_t  udsRespLen     = 0;
uint32_t udsRespCount   = 0;

bool canSend(uint32_t id, const uint8_t* d, uint8_t len) {
    if (len == 0) return false;
    twai_message_t m = {};
    m.identifier = id;
    m.extd = 0;
    m.data_length_code = len;
    memcpy(m.data, d, len);
    if (twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK) {
        st.txOk++;
        logFrame("TX", id, d, len);
        return true;
    }
    st.txErr++;
    st.lastErr = "Ошибка передачи CAN";
    return false;
}

bool isCruiseId(uint32_t id) {
  return (id == ID_LAMPS || id == ID_EXTRA);
}

String hex8(uint8_t b) {
  char buf[3];
  sprintf(buf, "%02X", b);
  return String(buf);
}

// --- ЯДРО-9: резервный канал активации (спека v2, разд. 6) ---
// Сборщики UDS в 0x7E0 (0x100082D0..0x100081A8): ISO-TP single frame,
// длина = число байтов UDS-запроса, добивка AA. 10 01 — DefaultSession
// при старте (обход из DLL); 2F 000A 06FF/0000 — RoutineControl вкл/выкл;
// 11 01 — ECUReset потоком 500 мс, пока гейт ABC закрыт (0x10007CF0,
// период 500 мс из спеки). Диагностика гейт ABC и ПАУЗУ не проверяет.
static const uint32_t MMC_CAN_ID_DIAG = 0x7E0;
bool diagRstStream  = false;   // флаг потока 11 01 (кнопка RST)
uint32_t diagRstLast = 0;      // метка последнего 11 01
bool diagSessionSent = false;  // 10 01 при старте отправлен

static void diagSend(const uint8_t* uds, uint8_t n, const char* tag) {
    uint8_t f[8] = {0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA};
    f[0] = n;
    memcpy(&f[1], uds, n);
    canSend(MMC_CAN_ID_DIAG, f, 8);
    char line[80];
    snprintf(line, sizeof(line), "[UDS] %s: %02X %02X %02X %02X %02X",
             tag, uds[0], uds[1], uds[2], uds[3], uds[4]);
    logMsg(String(line));
}
static void diagSessionOn(void) {          // 10 01 DefaultSession (старт)
    if (diagSessionSent) return;
    const uint8_t uds[2] = {0x10, 0x01};
    diagSend(uds, 2, "10 01");
    diagSessionSent = true;
}
static void diagRcrOn(void) {              // 2F 000A 06FF — вкл
    const uint8_t uds[5] = {0x2F, 0x00, 0x0A, 0x06, 0xFF};
    diagSend(uds, 5, "2F 000A 06FF ВКЛ");
}
static void diagRcrOff(void) {             // 2F 000A 0000 — выкл
    const uint8_t uds[5] = {0x2F, 0x00, 0x0A, 0x00, 0x00};
    diagSend(uds, 5, "2F 000A 0000 ВЫКЛ");
}
static void diagTick(void) {               // поток 11 01: 500 мс, гейт закрыт
    if (!diagRstStream || G.abc != 0) return;
    if (millis() - diagRstLast < 500) return;
    diagRstLast = millis();
    const uint8_t uds[2] = {0x11, 0x01};
    diagSend(uds, 2, "11 01");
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


// лампы КК: кадр 0x35D от ECM (период 200 мс по DBC), байт 4:
// бит 0 green_lamp_flag (активен), бит 6 cruise_orange_lamp_on (включен);
// бит 1 orange_lamp_blinking_flag — мигание прибора, повторяем как есть.
void lampUpdate(const uint8_t *d) {
    uint8_t b = d[4];
    st.canSeen = true;
    st.lampCc = (b & 0x01) ? 3 : ((b & 0x40) ? 1 : 0);
    st.ccBlink = (b & 0x02) != 0;
    static uint8_t prevLamp = 0xFF;
    if (b != prevLamp) {
        prevLamp = b;
        logMsg(String("КП: лампы КК 35D байт4=0x") + hex8(b));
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

  if (isCruiseId(rx.identifier)) {
    // круиз-кадры (4A2/35D) — ВСЕГДА в RAM-журнал, даже без записи:
    // иначе RX виден только при активной записи. Файл пишет fileLogAppend,
    // он сам проверяет st.recording — без записи в файл не попадёт.
    logFrame("RX", rx.identifier, rx.data, rx.data_length_code);
  } else if (st.recording && st.modeFull) {
    logFrame("RX", rx.identifier, rx.data, rx.data_length_code);
  }

  if (rx.identifier == ID_LAMPS && rx.data_length_code >= 5) {
    // фактический период 35D (EMA) — спор «200 мс по DBC против железа»
    uint32_t now = millis();
    if (last35dMs != 0) {
      uint32_t dt = now - last35dMs;
      if (dt < 2000) st.p35d = st.p35d ? (st.p35d * 7 + dt) / 8 : dt;
    }
    last35dMs = now;
    lampUpdate(rx.data);             // 35D байт 4 — лампы КК
  } else if (rx.identifier == ID_SPEED && rx.data_length_code >= 4) {
    st.speed = ((rx.data[2] << 8) | rx.data[3]) / 100;   // 1F9: 0.01 км/ч
  }

  // ответ 7E8: сохраняем и всегда логируем — так видно positive/NRC
  if (rx.identifier == ID_DIAG_RESP && rx.data_length_code >= 1) {
    udsRespLen = rx.data_length_code;
    memcpy(udsResp, rx.data, udsRespLen);
    udsRespCount++;
    logFrame("UDS", rx.identifier, rx.data, rx.data_length_code);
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

// имя состояния TWAI для журнала и теста T1
// (TWAI_STATE_BUSY в ESP-IDF не существует — только 4 состояния ниже)
String twaiStateName(uint32_t s) {
  switch (s) {
    case TWAI_STATE_STOPPED:    return "STOPPED";
    case TWAI_STATE_RUNNING:    return "RUNNING";
    case TWAI_STATE_BUS_OFF:    return "BUS_OFF";
    case TWAI_STATE_RECOVERING: return "RECOVERING";
    default:                    return "BUSY";
  }
}

// лёгкое восстановление после BUS-OFF: драйвер сам с шины не вернётся
void canBusOffCheck() {
  twai_status_info_t s;
  if (twai_get_status_info(&s) != ESP_OK) return;
  if (s.state == TWAI_STATE_BUS_OFF) {
    if (!busOffWas) {
      busOffWas = true;
      twai_initiate_recovery();      // ждём 129 рецессивных битов тишины
      logMsg("[RX] BUS-OFF: запущено восстановление драйвера");
    }
  } else if (busOffWas && s.state == TWAI_STATE_STOPPED) {
    busOffWas = false;
    if (twai_start() == ESP_OK) {
      rxRestartCount++;
      logMsg(String("[RX] BUS-OFF: шина восстановлена, №") + rxRestartCount);
    } else
      st.lastErr = "TWAI: не удалось запустить шину после BUS-OFF";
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


// ================= ТЕСТОВЫЙ ПРОГОН T1..T8 =================
// Стадии от банальных к ответам ЭБУ, итоги в журнал тегами [T1]..[T8].
// Тесты шлют через canSend напрямую: ядро при этом живёт как жило,
// гейт ABC тесты не проверяют. Лампы на стадиях T4-T7 наблюдаем глазами.
enum { TST_IDLE = 0, TST_T1, TST_T2, TST_T3, TST_T4, TST_T5, TST_T6, TST_T7, TST_T8 };

static const char* TST_NAMES[] = { "-", "T1 шина", "T2 петля", "T3 ACK",
  "T4 одиночный", "T5 поток", "T6 payload[0]", "T7 периодика", "T8 UDS" };

// T6: варианты payload[0] — эмпирическая проверка «фаза = payload[0]»
static const uint8_t T6_VARIANTS[] = { 0x00,0x01,0x02,0x04,0x08,0x40,0x80,
                                       0x61,0x62,0x64,0x68 };
// T7: периоды по 15 кадров
static const uint16_t T7_PERIODS[] = { 50, 100, 200, 500 };

struct TestCtl {
  int      stage = 0;     // 0 = неактивен
  int      step  = 0;
  int      idx   = 0;     // счётчик кадров/вариантов
  uint32_t tNext = 0;     // когда выполнять следующий шаг
  uint32_t tMark = 0;     // метка (счётчик RX / счётчик ответов 7E8)
  String   stat  = "--";  // статус стадии
};
static TestCtl tst;

static void buildSpecFrame(uint8_t ad8v, uint8_t p1, uint8_t* f) {
  for (int i = 0; i < 8; i++) f[i] = 0;
  f[0] = ad8v;
  f[1] = p1;
  f[2] = (uint8_t)(mmc_c_const(ad8v) ^ mmc_h(p1));   // спека: C(ad8)^h(p1)
}

static void testLog(const String& s) {
  logMsg(String("[") + (tst.stage ? TST_NAMES[tst.stage] : "ТЕСТ") + "] " + s);
}

// переустановка TWAI в другой режим (петля T2: NO_ACK + SELF-флаг)
static bool twaiReinstallMode(twai_mode_t mode) {
  twai_driver_uninstall();
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, mode);
  twai_timing_config_t  t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t  f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  return twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK;
}

void testStart() {
  if (tst.stage) testStop();
  tst = TestCtl();
  tst.stage = TST_T1;
  tst.tNext = millis() + 3000;
  testLog("прогон запущен, стадия T1: статус шины и период 35D");
}

void testStop() {
  if (!tst.stage) return;
  if (tst.stage == TST_T2) twaiReinstallMode(TWAI_MODE_NORMAL);
  tst.stage = 0;
  tst.stat = "остановлен";
  testLog("прогон остановлен");
}

static void testTick() {
  if (tst.stage == 0) return;
  if ((int32_t)(millis() - tst.tNext) < 0) return;
  uint8_t f[8];

  switch (tst.stage) {


  case TST_T1: {   // статус шины, счётчики, период 35D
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
    } else {
      testLog("не удалось получить статус TWAI");
    }
    tst.stage = TST_T2;
    tst.step = 0;
    tst.tNext = millis() + 150;
    break;
  }

  case TST_T2: {   // петля TX/RX: NO_ACK + TWAI_MSG_FLAG_SELF, без ЭБУ
    if (tst.step == 0) {
      tst.step = 1;
      tst.tMark = rxValidTotal;
      if (!twaiReinstallMode(TWAI_MODE_NO_ACK)) {
        testLog("FAIL: не переустановить TWAI в NO_ACK");
        tst.stage = 0; tst.stat = "T2 FAIL"; break;
      }
      buildSpecFrame(0, 0x01, f);
      twai_message_t m = {};
      m.identifier = MMC_CAN_ID_CRUISE;
      m.data_length_code = 8;
      memcpy(m.data, f, 8);
      m.flags = TWAI_MSG_FLAG_SELF;   // самоприём: узел получает собственный кадр
      if (twai_transmit(&m, pdMS_TO_TICKS(50)) != ESP_OK) {
        testLog("FAIL: петлевой кадр не отправился");
        twaiReinstallMode(TWAI_MODE_NORMAL);
        tst.stage = 0; tst.stat = "T2 FAIL"; break;
      }
      testLog("петлевой кадр отправлен (NO_ACK+SELF), жду эхо 200 мс");
      tst.tNext = millis() + 200;
    } else {
      uint32_t got = rxValidTotal - tst.tMark;
      testLog(got ? "PASS: эхо вернулось — TX/RX драйвера исправны (без ЭБУ)"
                  : "FAIL: эхо не вернулось за 200 мс");
      tst.stat = got ? "T2 PASS" : "T2 FAIL";
      twaiReinstallMode(TWAI_MODE_NORMAL);
      tst.stage = TST_T3; tst.step = 0; tst.tNext = millis() + 150;
    }
    break;
  }

  case TST_T3: {   // ACK: есть ли на шине слушатель
    buildSpecFrame(0, 0x02, f);
    bool ok = canSend(MMC_CAN_ID_CRUISE, f, 8);
    if (tst.step == 0) {
      tst.step = 1;
      tst.tNext = millis() + 100;
      if (!ok) {
        testLog("FAIL: передача не удалась — нет ACK (нет слушателя или терминатора)");
        tst.stage = 0; tst.stat = "T3 FAIL";
      }
    } else {
      testLog(ok ? "PASS: ACK получен — шина слышит нас"
                 : "FAIL: вторая передача не удалась (нет ACK)");
      tst.stat = ok ? "T3 PASS" : "T3 FAIL";
      tst.stage = TST_T4; tst.step = 0; tst.tNext = millis() + 300;
    }
    break;
  }

  case TST_T4: {   // одиночный 4A2 (тест B): вспышка + гашение до таймаута
    if (tst.step == 0) {
      tst.step = 1;
      buildSpecFrame(0, 0x03, f);
      canSend(MMC_CAN_ID_CRUISE, f, 8);
      testLog("одиночный 4A2 отправлен — смотрите лампы: вспышка, гашение не позже таймаута");
      tst.tNext = millis() + 7000;
      tst.stat = "T4 наблюдение";
    } else {
      testLog("T4 завершён: оцените вспышку по лампам");
      tst.stage = TST_T5; tst.step = 0; tst.idx = 0; tst.tNext = millis() + 200;
    }
    break;
  }

  case TST_T5: {   // поток 100 мс x30 (тест C)
    if (tst.idx < 30) {
      buildSpecFrame(0, (uint8_t)tst.idx, f);
      canSend(MMC_CAN_ID_CRUISE, f, 8);
      tst.idx++;
      tst.tNext = millis() + 100;
    } else {
      testLog("поток 100 мс x30 завершён — смотрите лампы (устойчивое или мигание)");
      tst.stat = "T5 PASS";
      tst.stage = TST_T6; tst.step = 0; tst.idx = 0; tst.tNext = millis() + 1000;
    }
    break;
  }

  case TST_T6: {   // перебор payload[0] по 2 с
    if (tst.idx < (int)(sizeof(T6_VARIANTS))) {
      uint8_t v = T6_VARIANTS[tst.idx];
      buildSpecFrame(v, (uint8_t)(tst.idx & 0x0F), f);
      canSend(MMC_CAN_ID_CRUISE, f, 8);
     
      String msg = "состояние=" + twaiStateName(s.state)
               + " txErr=" + String(s.tx_error_counter)
               + " rxErr=" + String(s.rx_error_counter)
               + " txLost=" + String(s.tx_failed_count)
               + " arbLost=" + String(s.arb_lost_count)
               + " txOk=" + String(st.txOk)
               + " txFail=" + String(st.txErr);
      testLog(msg);


      
    } else {
      testLog("T6 завершён: какие значения payload[0] дали какие лампы — сверяем с прошивкой");
      tst.stage = TST_T7; tst.step = 0; tst.idx = 0; tst.tNext = millis() + 500;
    }
    break;
  }

  case TST_T7: {   // периодика 50/100/200/500 мс по 15 кадров
    if (tst.step < 4) {
      if (tst.idx < 15) {
        buildSpecFrame(0, (uint8_t)tst.idx, f);
        canSend(MMC_CAN_ID_CRUISE, f, 8);
        tst.idx++;
        tst.tNext = millis() + T7_PERIODS[tst.step];
      } else {
        testLog(String("серия ") + (unsigned)T7_PERIODS[tst.step] + " мс x15 завершена");
        tst.step++; tst.idx = 0; tst.tNext = millis() + 1000;
      }
    } else {
      testLog("периодика проверена: граница устойчивого горения = фактический тик таймаута");
      tst.stat = "T7 PASS";
      tst.stage = TST_T8; tst.step = 0; tst.tNext = millis() + 500;
    }
    break;
  }

  case TST_T8: {   // UDS 10 01 -> 7E8: положительный ответ или NRC
    if (tst.step == 0) {
      tst.step = 1;
      tst.tMark = udsRespCount;
      const uint8_t uds[2] = { 0x10, 0x01 };
      for (int i = 0; i < 8; i++) f[i] = 0xAA;
      f[0] = 2;
      memcpy(&f[1], uds, 2);
      canSend(MMC_CAN_ID_DIAG, f, 8);
      testLog("UDS 10 01 отправлен в 7E0 — жду ответ 7E8 до 2 с");
      tst.tNext = millis() + 2000;
      tst.stat = "T8 жду ответ";
    } else {
      if (udsRespCount != tst.tMark) {
        String rp = "ответ 7E8:";
        for (int i = 0; i < udsRespLen; i++) rp += " " + hex8(udsResp[i]);
        if (udsResp[0] == 0x50)      rp += " -> positive (сессия принята)";
        else if (udsResp[0] == 0x7F) rp += String(" -> NRC 0x") + hex8(udsRespLen >= 4 ? udsResp[3] : 0x00);
        else                         rp += " -> нестандартный ответ";
        testLog(rp);
        tst.stat = "T8 ответ";
      } else {
        testLog("ответа 7E8 нет за 2 с — ECM молчит (проверить 10 03/security)");
        tst.stat = "T8 тишина";
      }
      tst.stage = 0;
      testLog("прогон завершён");
    }
    break;
  }

  default: break;
  }
}

// ================= ВЕБ (Круиз Гранта v2.0) =================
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
button{background:#2a2a2a;color:#eee;border:1px solid #555;border-radius:8px;
 padding:12px 6px;font-size:15px;font-weight:bold;cursor:pointer;min-height:46px}
button:active{background:#3a5a3a}
button.act{background:#2ecc71;color:#111;border-color:#2ecc71}
button.danger{border-color:#a33;color:#faa}
.lamps{display:flex;gap:18px;margin-top:8px;justify-content:center}
.lampwrap{display:flex;flex-direction:column;align-items:center;gap:4px}
.lamp{width:64px;height:40px;border-radius:8px;border:2px solid #555;background:#222;
 color:#ddd;font-weight:bold;font-size:18px;display:flex;align-items:center;justify-content:center}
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
#log{background:#0d0d0d;border-radius:8px;padding:8px;margin-top:8px;font-family:monospace;
font-size:12px;line-height:1.5;height:220px;overflow-y:auto;white-space:pre-wrap;color:lime}
.err{color:#ff5555;font-weight:bold;min-height:18px;font-size:13px;margin-top:6px}
input{background:#111;color:#eee;border:1px solid #444;border-radius:6px;padding:6px;font-size:13px}
</style></head><body>

<h1>Круиз Гранта <span class="pill">%VER%</span></h1>

<div class="card">
 <h2>Статус</h2>
 <div class="status">
  <span>CAN: <b id="sess">--</b></span>
  <span>скорость: <b id="spd">0</b> км/ч</span>
  <span>RX валидных: <b id="rxv">0</b></span>
  <span>мусорных: <b id="rxg">0</b></span>
  <span>рестартов: <b id="rxr">0</b></span>
  <span>TX ok: <b id="txo">0</b></span>
  <span>TX err: <b id="txe">0</b></span>
  <span>35D период: <b id="p35d">--</b></span>
 </div>
 <div class="lamps">
  <div class="lampwrap"><div class="lamp" id="lampQ">?</div><div class="lamlbl">нет данных CAN</div></div>
  <div class="lampwrap"><div class="lamp" id="lampCc">CC</div><div class="lamlbl" id="lblCc">круиз-контроль</div></div>
 </div>
 <div class="err" id="err"></div>
 <div class="note">Лампы — от кадра 35D ECM (байт 4): жёлтая — включен, зелёная — активен, мигание — флаг прибора.</div>
</div>

<div class="card">
 <h2>Круиз-контроль — кнопки (FSM 0xFA1/0xFA2/0xFA3)</h2>
 <div class="grid">
  <button class="danger" onclick="b('OFF')">OFF</button>
  <button onclick="b('SET')">CC · SET</button>
  <button onclick="b('UP')">UP (RES+)</button>
  <button onclick="b('DOWN')">DOWN (SET-)</button>
 </div>

</div>

<div class="card">
 <h2>Резервный канал UDS 0x7E0 (спека разд. 6)</h2>
 <div class="grid">
  <button onclick="b('RCRON')">RCR вкл (2F 000A 06FF)</button>
  <button onclick="b('RCROFF')">RCR выкл (2F 000A 0000)</button>
  <button id="btnRst" onclick="b('RST')">Поток 11 01</button>
 </div>
 <div class="note">RoutineControl — второй известный вход в круиз. Поток 11 01 (ECUReset, 500 мс) идёт, пока гейт ABC закрыт. При старте автоматически уходит 10 01 (DefaultSession).</div>
</div>

<div class="card">
 <h2>ТЕСТОВЫЙ ПРОГОН T1–T8</h2>
 <div class="row">
  <button class="act" onclick="b('TSTART')">ЗАПУСТИТЬ ПРОГОН</button>
  <button class="danger" onclick="b('TSTOP')">СТОП ТЕСТА</button>
 </div>
 <div class="status">
  <span>стадия: <b id="tsn">--</b></span>
  <span>итог: <b id="tst">--</b></span>
 </div>
 <div class="sub" style="margin-top:6px">T1 статус шины и период 35D · T2 петля TX/RX (без ЭБУ) · T3 ACK · T4 одиночный 4A2 · T5 поток 100 мс ×30 · T6 перебор payload[0] по 2 с · T7 периодика 50/100/200/500 мс · T8 UDS 10 01 → 7E8. Итоги пишутся в журнал тегами [T1]..[T8]; лампы на T4–T7 наблюдайте глазами.</div>
</div>

<div class="card">
 <h2>Журнал CAN</h2>
 <div class="row">
  <button id="fAll"  class="act" onclick="setFlt('all')">ВСЁ</button>
  <button id="f4a2"  onclick="setFlt('4a2')">4A2</button>
  <button id="f35d"  onclick="setFlt('35d')">35D</button>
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
 <h2>RAW TX — произвольный кадр</h2>
 <div class="row">
  <input id="rawid" size="6" placeholder="4A2">
  <input id="rawd" size="26" placeholder="00 00 00 00 00 00 00 00">
  <button class="act" onclick="rawTx()">ОТПРАВИТЬ</button>
 </div>
 <div class="sub" style="margin-top:6px">ID — hex, байты — hex через пробел, до 8. Шлёт напрямую, минуя ядро и гейт ABC.</div>
</div>

<div class="card">
 <h2>OTA-прошивка</h2>
 <form method="POST" action="/ota" enctype="multipart/form-data" class="row">
  <input type="file" name="firmware" accept=".bin">
  <button type="submit" class="act">ПРОШИТЬ</button>
 </form>
</div>

<div class="card">
 <h2>Состояние кнопок (для сверки с DLL)</h2>
 <div class="status">
  <span>fsmc: <b id="fsmc">0</b></span>
  <span>ad8: <b id="ad8">0x0</b></span>
  <span>p1: <b id="p1">0x00</b></span>
  <span>cnt: <b id="cnt">0</b></span>
  <span>ada: <b id="ada">0x00</b></span>
  <span>abc: <b id="abc">0</b></span>

 </div>
 <div class="sub" style="margin-top:6px">fsmc — состояние FSM кнопки
(0 idle / 1 нажата / 2 отпущена); p1 — payload[1] круиз-кадра
((FSM<<4)|cnt); cnt — счётчик отправленных кадров (мл. ниббл); ada —
статус из 35D payload[4]; ad8 — аккумулятор команд; строки [FSM] в
журнале — события FSM.</div>

</div>

<script>
var flt='all', lastTail='';
function b(x){fetch('/btn?b='+x).then(r=>r.json()).then(refresh)}
function rec(x){fetch('/rec?act='+x).then(r=>r.json()).then(refresh)}
function setFlt(x){flt=x;['all','4a2','35d'].forEach(function(k){
 document.getElementById(k=='all'?'fAll':'f'+k).className=(flt==k?'act':'');});
 applyLog();}
function applyLog(){
 var out='';
 var ls=lastTail.split('\n');
 for(var i=0;i<ls.length;i++){
  var L=ls[i]; if(!L) continue;
  var show=(flt=='all');
  if(!show){ if(flt=='4a2') show=L.indexOf('4A2:')>=0;
   else if(flt=='35d') show=L.indexOf('35D:')>=0;
}
  if(show) out+=L+'\n';
 }
 document.getElementById('log').textContent=out;
 var el=document.getElementById('log'); el.scrollTop=el.scrollHeight;
}
function rawTx(){
 var id=document.getElementById('rawid').value.trim();
 var d=document.getElementById('rawd').value.trim();
 fetch('/rawtx?id='+encodeURIComponent(id)+'&d='+encodeURIComponent(d))
  .then(function(r){return r.json()}).then(refresh).catch(function(){});
}
function refresh(j){
 document.getElementById('sess').textContent=j.can?'есть':'--';
 document.getElementById('spd').textContent=j.spd;
 document.getElementById('rxv').textContent=j.rxv;
 document.getElementById('rxg').textContent=j.rxg;
 document.getElementById('rxr').textContent=j.rxr;
  var q=document.getElementById('lampQ'),eC=document.getElementById('lampCc');
 var lC=document.getElementById('lblCc');
 if(!j.can){q.style.opacity=.25;eC.className='lamp';
  lC.textContent='круиз-контроль';}
 else{q.style.opacity=1;
  eC.className='lamp'+(j.cc==1?' yel':j.cc==3?' grn':'')+(j.ccb?' blink':'');
  lC.textContent=j.cc==3?'круиз: активен':j.cc==1?'круиз: включен':'круиз-контроль';}
 document.getElementById('fsmc').textContent=j.fsmc;
 document.getElementById('p1').textContent=j.p1;
 document.getElementById('cnt').textContent=j.cnt;
 document.getElementById('ada').textContent=j.ada;
 document.getElementById('ad8').textContent=j.ad8;
 document.getElementById('abc').textContent=j.abc;
 document.getElementById('err').textContent=j.err;
 document.getElementById('recs').textContent=j.rec?'ЗАПИСЬ':'ВЫКЛ';
 document.getElementById('mode').textContent=j.mode?'ПОЛНЫЙ ДАМП':'ТОЛЬКО КРУИЗ';
 document.getElementById('mFull').className=j.mode?'act':'';
 document.getElementById('mCr').className=j.mode?'':'act';
 document.getElementById('mem').textContent=j.mem;
 document.getElementById('memt').textContent=j.memt;
 document.getElementById('btnRst').className=j.rst?'act':'';
 document.getElementById('txo').textContent=j.txo;
 document.getElementById('txe').textContent=j.txe;
 document.getElementById('p35d').textContent=j.p35d?j.p35d+' мс':'--';
 document.getElementById('tsn').textContent=j.tsn;
 document.getElementById('tst').textContent=j.tst;
  lastTail=j.tail; applyLog();
}
setInterval(function(){fetch('/api').then(function(r){return r.json()}).then(refresh).catch(function(){})},1000);
fetch('/api').then(function(r){return r.json()}).then(refresh);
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
  out += "\"rst\":" + String(diagRstStream ? 1 : 0) + ",",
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

void handleBtn() {
  String b = server.arg("b");
  if (b == "SET") {
    fsmQPush(1);                       // SET -> событие 1 (обработчик 0xFA1)
    logMsg("[КНОПКА] SET -> событие 1");
  } else if (b == "UP") {
    fsmQPush(3);                       // UP -> событие 3 (обработчик 0xFA2)
    logMsg("[КНОПКА] UP (RES+) -> событие 3");
  } else if (b == "DOWN") {
    fsmQPush(4);                       // DOWN -> событие 4 (обработчик 0xFA3)
    logMsg("[КНОПКА] DOWN (SET-) -> событие 4");
  } else if (b == "OFF") {
    st.fsm = 0;
    fsmQPush(5);                       // OFF -> событие 5 (форс-сброс FSM/ad8/ABC)
    logMsg("[КНОПКА] OFF -> событие 5");
  } else if (b == "RCRON") {
    diagRcrOn();                       // RoutineControl 2F 000A 06FF — вкл
  } else if (b == "RCROFF") {
    diagRcrOff();                      // RoutineControl 2F 000A 0000 — выкл
  } else if (b == "RST") {
    diagRstStream = !diagRstStream;    // поток 11 01 (500 мс, пока ABC=0)
    logMsg(diagRstStream ? "[UDS] поток 11 01 ВКЛ (500 мс, пока гейт ABC закрыт)"
                         : "[UDS] поток 11 01 ВЫКЛ");
  } else if (b == "TSTART") {
    testStart();                       // запуск тестового прогона T1..T8
  } else if (b == "TSTOP") {
    testStop();                        // стоп теста (T2 вернёт драйвер в NORMAL)
  }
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

// RAW TX: произвольный кадр в шину, минуя ядро и гейт ABC
void handleRawTx() {
  String idS = server.arg("id");
  String dS  = server.arg("d");
  uint32_t id = (uint32_t)strtoul(idS.c_str(), NULL, 16);
  uint8_t d[8] = { 0,0,0,0,0,0,0,0 };
  uint8_t len = 0;
  int pos = 0;
  while (len < 8 && pos < (int)dS.length()) {
    while (pos < (int)dS.length() && dS.charAt(pos) == ' ') pos++;
    if (pos >= (int)dS.length()) break;
    String tok = dS.substring(pos, pos + 2);
    d[len++] = (uint8_t)strtoul(tok.c_str(), NULL, 16);
    pos += 2;
  }
  if (id >= 0x100 && id <= 0x7FF && len > 0) {
    if (canSend(id, d, len))
      logMsg("[RAW] отправлен ID " + idS + " (" + String((unsigned)len) + " байт)");
    else
      st.lastErr = "RAW: ошибка передачи";
  } else {
    st.lastErr = "RAW: ID или данные некорректны";
    logMsg("[RAW] отклонено: ID=" + idS + " байтов=" + String((unsigned)len));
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
  server.on("/rec", HTTP_GET, handleRec);
  server.on("/rawtx", HTTP_GET, handleRawTx);
  server.on("/log", HTTP_GET, handleLogDownload);
  server.on("/ota", HTTP_GET, handleOtaGet);
  server.on("/ota", HTTP_POST, []() {
    server.send(200, "text/html; charset=utf-8",
      "<p>Прошивка принята, плата перезагружается...</p>");
  }, handleOtaUpload);
  server.begin();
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
    logMsg(String("mmc_core ") + FW_VERSION + " запущен, AP " AP_SSID);
  } else
    st.lastErr = "Ошибка инициализации TWAI";

  mmc_core_init();                   // ядро: BSS-обнуление по спецификации
  setupWeb();
  diagSessionOn();                   // 10 01 в 07E0 — диагностический обход при старте
}

void loop() {
  canTask();                         // шина -> журнал/разбор/очередь ядра
  canBusOffCheck();                  // BUS-OFF: восстановление драйвера
  mmc_core_tick();                   // ядро: RX-диспетчер, планировщик
  diagTick();                        // резервный канал: поток 11 01 при ABC=0
  testTick();                        // тестовый прогон T1..T8 (если активен)

  // FSM кнопки: события из очереди (1=SET, 3=UP, 4=DOWN, 5=OFF)
  uint32_t ev;
  if (fsmQPop(ev)) mmc_fsm_run(ev);

  if (st.recording && flushBuf.length() > 0 && millis() - lastFlush >= FLUSH_INTERVAL) {
    lastFlush = millis();
    flushLog();
  }
  server.handleClient();
}
