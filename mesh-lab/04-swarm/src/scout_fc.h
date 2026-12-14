// Разведчик: обмен с полётным контроллером Betaflight по MSP v1.
// Читаем телеметрию и шлём стики (MSP_SET_RAW_RC) для режима MSP OVERRIDE.
//
// Провода (WROVER -> SpeedyBee F405 V3): GPIO26 (RX) <- T6, GPIO27 (TX) -> R6, GND -> G.
// На полётном контроллере UART6 включён как MSP, 115200.
//
// Раз в kPollMs отправляем по очереди один запрос из kOrder (статус, высота, каналы, моторы, углы, батарея). Ответы разбираем
// побайтно в loop() — ничего не ждём и не блокируем меш.
#pragma once
#include <Arduino.h>
#if defined(ESP8266)
#include <SoftwareSerial.h>
#endif

// Сколько миллисекунд прошло от метки t до now. Метка может оказаться ПОЗЖЕ now: loop() берёт now в начале
// прохода, а пакет, разобранный в том же проходе, ставит метку millis() — на 1–2 мс позже. Тогда «now − t»
// в беззнаковых давало ~49 дней, и мёртвый выключатель дизармил дрон при живой связи (2026-11-30, дрон 02).
inline uint32_t since(uint32_t now, uint32_t t) {
    const int32_t d = static_cast<int32_t>(now - t);
    return d > 0 ? static_cast<uint32_t>(d) : 0;
}

namespace fc {

#if defined(ESP8266)
// Лазерный дрон: NodeMCU -> DAKEFPV F722, UART1 (MSP, 57600). Свободного аппаратного UART у ESP8266 нет
// (UART0 — это USB), поэтому программный, как в прошивке лазера: D7 (GPIO13) <- T1, D6 (GPIO12) -> R1.
constexpr int kRxPin = 13;
constexpr int kTxPin = 12;
constexpr uint32_t kBaud = 57600;
SoftwareSerial port;
#else
constexpr int kRxPin = 26;
constexpr int kTxPin = 27;
constexpr uint32_t kBaud = 115200;
HardwareSerial& port = Serial2;
#endif
constexpr uint32_t kPollMs = 20;                    // 50 запросов в секунду (см. kOrder): ~2,4 КБ/с вместе со стиками — при 57600 запас вдвое
constexpr uint32_t kStaleMs = 1000;                 // нет ответов дольше — считаем, что связи с ПК нет
constexpr uint32_t kSwapMs = 3000;                  // столько молчит — пробуем поменять RX и TX местами

constexpr uint8_t kMspStatusEx = 150;
constexpr uint8_t kMspAttitude = 108;
constexpr uint8_t kMspAnalog = 110;
constexpr uint8_t kMspAltitude = 109;               // высота (см) и вертикальная скорость (см/с) по барометру
constexpr uint8_t kMspMotor = 104;                 // выход на моторы, 1000..2000 — по нему узнаём реальный газ зависания
constexpr uint8_t kMspRawImu = 102;                 // ускорения (2048 = 1 g) — защита от отрыва при газе на земле
constexpr uint8_t kMspDebug = 254;                  // debug[0..7]; при debug_mode = BARO: [2] температура (0,01 °C), [3] сырой барометр (см)
// Наша сборка Betaflight (laser-fc/msp-position.patch): оценка позиции, по которой летит POS HOLD.
// int16 север, восток (см от точки арма), int16 скорость север, восток (см/с), u8 флаги (1 — позиция есть,
// 2 — заармлен, 4 — режим POS HOLD), u8 доверие 0..100. Считается только в арме.
constexpr uint8_t kMspPosition = 199;
#ifndef RANGEFINDER_ALT
#define RANGEFINDER_ALT 0
#endif
constexpr uint8_t kMspGpsRescue = 135;              // настройки автопилота; байты 12–13 — ap_hover_throttle (проверено на 2026.6.2)
constexpr uint32_t kCfgPollMs = 2000;
constexpr uint8_t kMspRc = 105;                     // итоговые каналы (после override) — видно тумблеры пилота
constexpr uint8_t kMspSetRawRc = 200;               // стики от нас; Betaflight берёт их только в режиме MSP OVERRIDE
constexpr uint32_t kRcOutMs = 20;                   // 50 Гц; без кадров 300 мс Betaflight сам вернёт каналы пульту
constexpr uint8_t kMspSetArmingDisabled = 99;      // 1 — запретить арм и дизармить, если заармлен; 0 — снять запрет
constexpr uint32_t kBlockRepeatMs = 500;

struct Telemetry {
    bool armed = false;
    uint32_t arming_disable = 0;                    // биты причин, почему армиться нельзя
    int16_t roll = 0, pitch = 0;                    // 0,1°
    int16_t yaw = 0;                                // °
    uint16_t vbat_mv = 0;
    uint16_t rssi = 0;                              // 0..1023
    int32_t alt_cm = 0;                             // высота по барометру от точки арма
    int16_t vario_cms = 0;
    uint16_t rc[8] = {};
    uint16_t hover_cfg = 0;                         // ap_hover_throttle из полётника (0 — ещё не прочитали)
    int16_t baro_cm = 0;                            // сырой барометр (без фильтра Betaflight), см — нужен debug_mode = BARO
    int16_t baro_temp = 0;                          // температура барометра, 0,01 °C
    int16_t acc[3] = {};                            // ускорение по осям платы, 2048 = 1 g
    uint32_t acc_ms = 0;                            // когда пришло
    int16_t pos_n = 0, pos_e = 0, vel_n = 0, vel_e = 0;   // позиция Betaflight: см, см/с (север, восток)
    uint8_t pos_flags = 0, pos_trust = 0;
    uint32_t pos_ms = 0;                            // когда пришла
    uint16_t motor_avg = 0;                         // среднее по моторам, 1000..2000 (0 — моторы стоят/нет данных)                            // каналы: roll, pitch, yaw, throttle, aux1..aux4
    uint32_t alt_ms = 0;                            // когда пришла последняя высота
    uint32_t last_ms = 0;                           // когда пришёл последний правильный ответ
    uint32_t answers = 0, errors = 0;
};

Telemetry tm;

namespace detail {
enum Step : uint8_t { kHeader1, kHeader2, kDir, kSize, kCmd, kPayload, kCrc };
Step step = kHeader1;
uint8_t size = 0, cmd = 0, crc = 0, got = 0;
uint8_t buf[64];
// 20 слотов по 20 мс = 400 мс: ускорение каждые 40 мс; высота, сырой барометр, углы — каждые 200 мс (углы — для
// блокировки лазера по наклону); статус, моторы, батарея, каналы — раз в 400 мс.
#if RANGEFINDER_ALT
// Лазерный (2026-12-14): по кругу «позиция, ускорение, остальное» — позиция и ускорение каждые 60 мс (ускорению
// защита газа на земле велит быть не старше 150 мс); высота и углы — каждые 180 мс; статус, моторы, батарея,
// каналы — раз в 720 мс.
const uint8_t kOrder[] = {kMspPosition, kMspRawImu, kMspAltitude, kMspPosition, kMspRawImu, kMspAttitude,
                          kMspPosition, kMspRawImu, kMspStatusEx, kMspPosition, kMspRawImu, kMspAltitude,
                          kMspPosition, kMspRawImu, kMspAttitude, kMspPosition, kMspRawImu, kMspMotor,
                          kMspPosition, kMspRawImu, kMspAltitude, kMspPosition, kMspRawImu, kMspAttitude,
                          kMspPosition, kMspRawImu, kMspAnalog, kMspPosition, kMspRawImu, kMspAltitude,
                          kMspPosition, kMspRawImu, kMspAttitude, kMspPosition, kMspRawImu, kMspRc};
#else
const uint8_t kOrder[] = {kMspStatusEx, kMspRawImu, kMspAltitude, kMspRawImu, kMspDebug, kMspRawImu, kMspAttitude, kMspRawImu,
                          kMspMotor, kMspRawImu, kMspAttitude, kMspRawImu, kMspAltitude, kMspRawImu, kMspDebug, kMspRawImu,
                          kMspAnalog, kMspRawImu, kMspRc, kMspRawImu};
#endif
uint8_t next = 0;
uint32_t last_poll = 0, last_cfg = 0;
uint8_t rescue_raw[32] = {}; uint8_t rescue_n = 0; uint16_t rescue_seq = 0;   // последний ответ 135 целиком
bool swapped = false;                               // провода RX/TX перепутаны — работаем на обменённых пинах
uint32_t last_swap = 0;

void open() {
    port.end();
#if defined(ESP8266)
    port.begin(kBaud, SWSERIAL_8N1, swapped ? kTxPin : kRxPin, swapped ? kRxPin : kTxPin, false, 128);
#else
    port.begin(kBaud, SERIAL_8N1, swapped ? kTxPin : kRxPin, swapped ? kRxPin : kTxPin);
#endif
}

uint16_t u16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | p[1] << 8); }
uint32_t u32(const uint8_t* p) { return u16(p) | static_cast<uint32_t>(u16(p + 2)) << 16; }

void request(uint8_t c) {
    const uint8_t frame[] = {'$', 'M', '<', 0, c, c};   // размер 0, crc = 0 ^ c
    port.write(frame, sizeof(frame));
}

void handle(uint8_t c, const uint8_t* p, uint8_t n, uint32_t now) {
    switch (c) {
    case kMspStatusEx: {
        // cycleTime u16, i2cErr u16, sensors u16, flightModeFlags u32, pidProfile u8, sysLoad u16,
        // profileCount u8, rateProfile u8, extraFlagBytes u8, [extra], disableCount u8, disableFlags u32
        if (n < 16) return;
        tm.armed = (u32(p + 6) & 1) != 0;           // бит 0 — режим ARM (он всегда первый в списке режимов)
        const uint8_t extra = p[15];
        const uint8_t at = 16 + extra + 1;
        if (n >= at + 4) tm.arming_disable = u32(p + at);
        break;
    }
    case kMspAttitude:
        if (n < 6) return;
        tm.roll = static_cast<int16_t>(u16(p));
        tm.pitch = static_cast<int16_t>(u16(p + 2));
        tm.yaw = static_cast<int16_t>(u16(p + 4));
        break;
    case kMspAltitude:
        if (n < 6) return;
        tm.alt_cm = static_cast<int32_t>(u32(p));
        tm.vario_cms = static_cast<int16_t>(u16(p + 4));
        tm.alt_ms = now;
        break;
    case kMspRawImu:
        if (n < 6) return;
        for (uint8_t i = 0; i < 3; ++i) tm.acc[i] = static_cast<int16_t>(u16(p + 2 * i));
        tm.acc_ms = now;
        break;
    case kMspGpsRescue:
        if (n < 14) return;
        tm.hover_cfg = u16(p + 12);
        rescue_n = min<uint8_t>(n, sizeof(rescue_raw));
        memcpy(rescue_raw, p, rescue_n);
        ++rescue_seq;
        break;
    case kMspDebug:
        if (n < 8) return;
        tm.baro_temp = static_cast<int16_t>(u16(p + 4));
        tm.baro_cm = static_cast<int16_t>(u16(p + 6));
        break;
    case kMspPosition:
        if (n < 10) return;
        tm.pos_n = static_cast<int16_t>(u16(p));
        tm.pos_e = static_cast<int16_t>(u16(p + 2));
        tm.vel_n = static_cast<int16_t>(u16(p + 4));
        tm.vel_e = static_cast<int16_t>(u16(p + 6));
        tm.pos_flags = p[8];
        tm.pos_trust = p[9];
        tm.pos_ms = now;
        break;
    case kMspRc:
        for (uint8_t i = 0; i < 8 && 2 * i + 1 < n; ++i) tm.rc[i] = u16(p + 2 * i);
        break;
    case kMspMotor: {
        uint32_t sum = 0; uint8_t k = 0;
        for (uint8_t i = 0; i < 8 && 2 * i + 1 < n; ++i) {
            const uint16_t m = u16(p + 2 * i);
            if (m) { sum += m; ++k; }                // 0 — мотора нет
        }
        tm.motor_avg = k ? static_cast<uint16_t>(sum / k) : 0;
        break;
    }
    case kMspAnalog:
        // vbat u8 (0,1 В), mAh u16, rssi u16, amperage i16, voltage u16 (0,01 В, API 1.41+)
        if (n < 9) return;
        tm.rssi = u16(p + 3);
        tm.vbat_mv = static_cast<uint16_t>(u16(p + 7) * 10);
        break;
    default:
        return;
    }
    tm.last_ms = now;
    ++tm.answers;
}

void feed(uint8_t b, uint32_t now) {
    switch (step) {
    case kHeader1: if (b == '$') step = kHeader2; break;
    case kHeader2: step = b == 'M' ? kDir : kHeader1; break;
    case kDir:
        if (b == '>') step = kSize;
        else { if (b == '!') ++tm.errors; step = kHeader1; }   // '!' — контроллер не знает команду
        break;
    case kSize:
        size = b; crc = b; got = 0;
        step = size <= sizeof(buf) ? kCmd : kHeader1;
        break;
    case kCmd: cmd = b; crc ^= b; step = size ? kPayload : kCrc; break;
    case kPayload:
        buf[got++] = b; crc ^= b;
        if (got == size) step = kCrc;
        break;
    case kCrc:
        if (b == crc) handle(cmd, buf, size, now); else ++tm.errors;
        step = kHeader1;
        break;
    }
}
}  // namespace detail

// Диагностика проводов: UART в покое держит свою передачу (TX) в «1». Подтягиваем наши пины к земле и
// читаем: HIGH — провод к TX контроллера на месте; LOW — провода нет (или это вход RX контроллера).
void probeWires() {
#if !defined(ESP8266)                               // у ESP8266 нет подтяжки к земле на этих пинах
    for (int pin : {kRxPin, kTxPin}) pinMode(pin, INPUT_PULLDOWN);
    delay(5);
    Serial.printf("FC wire probe: GPIO%d=%s GPIO%d=%s (HIGH = wire to FC TX present)\n",
                  kRxPin, digitalRead(kRxPin) ? "HIGH" : "LOW", kTxPin, digitalRead(kTxPin) ? "HIGH" : "LOW");
#endif
}

void begin() { probeWires(); detail::open(); }

bool alive(uint32_t now);

// ESTOP. Запрет снимает только тот же порт (UART6), который его поставил, — Betaflight
// ведёт его по «дескриптору» порта. Пока ESTOP активен, повторяем запрет: если контроллер
// перезагрузился, запрет вернётся. При старте ESP ничего не шлём: снять блокировку
// может только оператор (RESUME).
bool block_wanted = false;
uint8_t release_left = 0;                           // сколько раз ещё отправить «снять запрет»
uint32_t last_block_send = 0;

void sendArmingDisabled(bool disable) {
    const uint8_t v = disable ? 1 : 0;
    const uint8_t frame[] = {'$', 'M', '<', 1, kMspSetArmingDisabled, v,
                             static_cast<uint8_t>(1 ^ kMspSetArmingDisabled ^ v)};
    port.write(frame, sizeof(frame));
}

void estop() {
    block_wanted = true; release_left = 0;
    sendArmingDisabled(true);
    last_block_send = millis();
    Serial.println("FC ESTOP -> MSP_SET_ARMING_DISABLED 1 (disarm)");
}

void release() {
    block_wanted = false; release_left = 3;
    Serial.println("FC RESUME -> MSP_SET_ARMING_DISABLED 0");
}

void poll(uint32_t now) {
    if (now - last_block_send >= kBlockRepeatMs && (block_wanted || release_left)) {
        last_block_send = now;
        sendArmingDisabled(block_wanted);
        if (!block_wanted) --release_left;
    }
    // Ответов ещё не было ни разу — возможно, RX и TX перепаяны наоборот: пробуем другой вариант.
    // После первого ответа провода считаем проверенными и больше не переключаем.
    if (!tm.answers && now - detail::last_swap >= kSwapMs) {
        detail::last_swap = now;
        detail::swapped = !detail::swapped;
        detail::open();
        Serial.printf("FC no answers -> trying RX=GPIO%d TX=GPIO%d\n",
                      detail::swapped ? kTxPin : kRxPin, detail::swapped ? kRxPin : kTxPin);
    }
    while (port.available()) detail::feed(static_cast<uint8_t>(port.read()), now);
    if (now - detail::last_cfg >= kCfgPollMs) {     // редко: настройка меняется только из CLI
        detail::last_cfg = now;
        detail::request(kMspGpsRescue);
    } else if (now - detail::last_poll >= kPollMs) {
        detail::last_poll = now;
        detail::request(detail::kOrder[detail::next]);
        detail::next = (detail::next + 1) % sizeof(detail::kOrder);
    }
}

bool alive(uint32_t now) { return tm.answers && now - tm.last_ms < kStaleMs; }

// ap_hover_throttle по мешу, без провода (2026-12-01). MSP_SET_GPS_RESCUE (225) читает ту же раскладку, что
// отдаёт MSP_GPS_RESCUE (135) — msp.c 2026.6.2, — поэтому шлём последний ответ 135, заменив байты 12–13,
// читаем обратно и, если совпало, сохраняем (MSP_EEPROM_WRITE 250; Betaflight делает это только без арма).
// Betaflight берёт hoverThrottle при включении ALTHOLD — новое значение действует сразу.
constexpr uint8_t kMspSetGpsRescue = 225, kMspEepromWrite = 250;
void sendFrame(uint8_t c, const uint8_t* p, uint8_t n) {
    uint8_t crc = n ^ c;
    const uint8_t head[] = {'$', 'M', '<', n, c};
    port.write(head, sizeof(head));
    for (uint8_t i = 0; i < n; ++i) crc ^= p[i];
    if (n) port.write(p, n);
    port.write(&crc, 1);
}
bool waitRescue(uint16_t seq0, uint32_t ms) {
    const uint32_t t0 = millis();
    while (millis() - t0 < ms) {
        while (port.available()) detail::feed(static_cast<uint8_t>(port.read()), millis());
        if (detail::rescue_seq != seq0) return true;
        yield();
    }
    return false;
}
bool setHover(uint16_t v) {
    if (!alive(millis()) || tm.armed || detail::rescue_n < 14 || v < 1100 || v > 1700) return false;
    uint8_t buf[32];
    const uint8_t n = detail::rescue_n;
    memcpy(buf, detail::rescue_raw, n);
    buf[12] = v & 0xFF; buf[13] = v >> 8;
    sendFrame(kMspSetGpsRescue, buf, n);
    delay(30);
    const uint16_t seq0 = detail::rescue_seq;
    detail::request(kMspGpsRescue);
    if (!waitRescue(seq0, 200) || tm.hover_cfg != v) {
        Serial.printf("FC set ap_hover_throttle %u: readback %u -> FAIL\n", v, tm.hover_cfg);
        return false;
    }
    sendFrame(kMspEepromWrite, nullptr, 0);
    Serial.printf("FC ap_hover_throttle = %u, saved\n", v);
    return true;
}

// Стики для MSP OVERRIDE. Порядок — «сырые» каналы приёмника (rcmap AETR): 0 roll, 1 pitch,
// 2 throttle, 3 yaw, дальше AUX. Маска override = 15 (первые четыре), AUX Betaflight берёт с пульта.
// С 2026-11-27 приёмник отключён (feature RX_MSP): ВСЕ каналы, включая тумблеры, задаёт ESP.
// aux1 — ARM (>1700), aux2 — ANGLE (>1300, только в полёте; на земле ACRO), aux3 — ALTHOLD + MSP OVERRIDE (>1700),
// aux4 — POS HOLD на лазерном дроне (с 2026-12-11, с раскрутки); на разведчике — BEEPER.
struct Sticks {
    uint16_t roll = 1500, pitch = 1500, throttle = 1000, yaw = 1500;
    uint16_t aux1 = 1000, aux2 = 1800, aux3 = 1000, aux4 = 1000;
};
Sticks out;
uint32_t last_rc_out = 0;

void sendRc(uint32_t now) {
    if (now - last_rc_out < kRcOutMs) return;
    last_rc_out = now;
    const uint16_t ch[8] = {out.roll, out.pitch, out.throttle, out.yaw, out.aux1, out.aux2, out.aux3, out.aux4};
    uint8_t frame[6 + sizeof(ch)] = {'$', 'M', '<', sizeof(ch), kMspSetRawRc};
    uint8_t crc = sizeof(ch) ^ kMspSetRawRc;
    for (size_t i = 0; i < 8; ++i) {
        frame[5 + 2 * i] = ch[i] & 0xFF;
        frame[6 + 2 * i] = ch[i] >> 8;
    }
    for (size_t i = 5; i < 5 + sizeof(ch); ++i) crc ^= frame[i];
    frame[5 + sizeof(ch)] = crc;
    port.write(frame, sizeof(frame));
}

bool overrideSwitchOn() { return tm.rc[6] > 1700; }   // AUX3 (как его видит Betaflight): ALTHOLD включён

}  // namespace fc
