// Melfield v2 MSP v1 transport for DAKEFPVF722 (NodeMCU ESP8266 SoftSerial 57600 or ESP32 HW UART2 115200).
// Supports extended MSP_MELFIELD_POSITION (199, 18B), MSP_MELFIELD_DIAG (198, 16B),
// and direct MSP_MELFIELD_SET_TARGET (197, 12B) — eliminating all RC stick fighting.
#pragma once
#include <Arduino.h>
#if defined(ESP8266)
#include <SoftwareSerial.h>
#endif
#include <cstring>
#include "melfield_protocol.h"

inline uint32_t since(uint32_t now, uint32_t t) {
    const int32_t d = static_cast<int32_t>(now - t);
    return d > 0 ? static_cast<uint32_t>(d) : 0;
}

namespace fc {

#if defined(ESP8266)
constexpr int kRxPin = 13;          // D7 <- T1
constexpr int kTxPin = 12;          // D6 -> R1
constexpr uint32_t kBaud = 57600;
SoftwareSerial port;
#else
constexpr int kRxPin = 26;          // GPIO26 <- FC TX
constexpr int kTxPin = 27;          // GPIO27 -> FC RX
constexpr uint32_t kBaud = 115200;
HardwareSerial& port = Serial2;
#endif

constexpr uint32_t kPollMs = 20;
constexpr uint32_t kStaleMs = 1000;
constexpr uint32_t kSwapMs = 3000;
constexpr uint32_t kCfgPollMs = 2000;
constexpr uint32_t kRcOutMs = 20;   // 50 Hz RC override refresh
constexpr uint32_t kBlockRepeatMs = 500;

constexpr uint8_t kMspStatusEx = 150;
constexpr uint8_t kMspAttitude = 108;
constexpr uint8_t kMspAnalog = 110;
constexpr uint8_t kMspAltitude = 109;
constexpr uint8_t kMspMotor = 104;
constexpr uint8_t kMspRawImu = 102;
constexpr uint8_t kMspDebug = 254;
constexpr uint8_t kMspGpsRescue = 135;
constexpr uint8_t kMspRc = 105;
constexpr uint8_t kMspSetRawRc = 200;
constexpr uint8_t kMspSetArmingDisabled = 99;
constexpr uint8_t kMspSetGpsRescue = 225;
constexpr uint8_t kMspEepromWrite = 250;

// Melfield v2 MSP IDs (197..199, guaranteed free in Betaflight 2026.6.2)
constexpr uint8_t kMspSetTarget = MSP_MELFIELD_SET_TARGET;  // 197
constexpr uint8_t kMspDiag      = MSP_MELFIELD_DIAG;        // 198
constexpr uint8_t kMspPosition  = MSP_MELFIELD_POSITION;    // 199

struct Telemetry {
    bool armed = false;
    uint32_t arming_disable = 0;
    int16_t roll = 0, pitch = 0;          // 0.1 deg
    int16_t yaw = 0;                      // deg
    uint16_t vbat_mv = 0;
    uint16_t rssi = 0;
    int32_t alt_cm = 0;
    int16_t vario_cms = 0;
    uint16_t rc[8] = {};
    uint16_t hover_cfg = 0;
    int16_t baro_cm = 0, baro_temp = 0;
    int16_t acc[3] = {};
    uint32_t acc_ms = 0;

    // Extended MSP 199 (Melfield v2)
    int16_t pos_n = 0, pos_e = 0, vel_n = 0, vel_e = 0;
    uint8_t pos_flags = 0, pos_trust = 0;
    int16_t agl_cm = 0, vel_u_cms = 0;
    uint8_t fc_phase = MF_PHASE_IDLE;
    uint8_t flow_quality = 0;
    uint16_t hover_thr_pwm = 1405;
    bool has_v2_pos = false;
    uint32_t pos_ms = 0;

    // MSP 198 diagnostics
    int16_t acc_bias_n = 0, acc_bias_e = 0, acc_bias_u = 0;
    int16_t rf_raw_cm = -1;
    uint16_t flow_dt_ms = 0, flow_reject_cnt = 0;
    int16_t pos_err_cm = 0;
    uint8_t preflight_mask = 0;
    uint32_t diag_ms = 0;

    uint16_t motor_avg = 0;
    uint32_t alt_ms = 0;
    uint32_t last_ms = 0;
    uint32_t answers = 0, errors = 0;
};

Telemetry tm;

namespace detail {
enum Step : uint8_t { kHeader1, kHeader2, kDir, kSize, kCmd, kPayload, kCrc };
Step step = kHeader1;
uint8_t size = 0, cmd = 0, crc = 0, got = 0;
uint8_t buf[64];

// Prioritized polling: MSP 199 packs pos, vel, agl, vario, phase, flow_q, hover_pwm in 18B!
// Polled at ~16.7 Hz (every 60 ms) even over 57600 baud SoftwareSerial!
const uint8_t kOrder[] = {
    kMspPosition, kMspAttitude, kMspRawImu,
    kMspPosition, kMspStatusEx, kMspMotor,
    kMspPosition, kMspAttitude, kMspDiag,
    kMspPosition, kMspAnalog,   kMspRc,
};
uint8_t next = 0;
uint32_t last_poll = 0, last_cfg = 0;
uint8_t rescue_raw[32] = {};
uint8_t rescue_n = 0;
uint16_t rescue_seq = 0;
bool swapped = false;
uint32_t last_swap = 0;

inline void open() {
    port.end();
#if defined(ESP8266)
    port.begin(kBaud, SWSERIAL_8N1, swapped ? kTxPin : kRxPin, swapped ? kRxPin : kTxPin, false, 128);
#else
    port.begin(kBaud, SERIAL_8N1, swapped ? kTxPin : kRxPin, swapped ? kRxPin : kTxPin);
#endif
}

inline uint16_t u16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
inline uint32_t u32(const uint8_t* p) { return u16(p) | (static_cast<uint32_t>(u16(p + 2)) << 16); }

inline void request(uint8_t c) {
    const uint8_t frame[] = {'$', 'M', '<', 0, c, c};
    port.write(frame, sizeof(frame));
}

inline void handle(uint8_t c, const uint8_t* p, uint8_t n, uint32_t now) {
    switch (c) {
    case kMspStatusEx: {
        if (n < 16) return;
        tm.armed = (u32(p + 6) & 1) != 0;
        const uint8_t extra = p[15];
        const uint8_t at = static_cast<uint8_t>(16 + extra + 1);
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
        tm.armed = (tm.pos_flags & MF_FLAG_ARMED) != 0;
        if (n >= sizeof(mf_msp_position_t)) {
            tm.agl_cm = static_cast<int16_t>(u16(p + 10));
            tm.vel_u_cms = static_cast<int16_t>(u16(p + 12));
            tm.fc_phase = p[14];
            tm.flow_quality = p[15];
            tm.hover_thr_pwm = u16(p + 16);
            tm.alt_cm = tm.agl_cm;
            tm.vario_cms = tm.vel_u_cms;
            tm.alt_ms = now;
            tm.has_v2_pos = true;
        }
        tm.pos_ms = now;
        break;
    case kMspDiag:
        if (n < sizeof(mf_msp_diag_t)) return;
        tm.acc_bias_n = static_cast<int16_t>(u16(p));
        tm.acc_bias_e = static_cast<int16_t>(u16(p + 2));
        tm.acc_bias_u = static_cast<int16_t>(u16(p + 4));
        tm.rf_raw_cm = static_cast<int16_t>(u16(p + 6));
        tm.flow_dt_ms = u16(p + 8);
        tm.flow_reject_cnt = u16(p + 10);
        tm.pos_err_cm = static_cast<int16_t>(u16(p + 12));
        tm.preflight_mask = p[14];
        tm.diag_ms = now;
        break;
    case kMspRc:
        for (uint8_t i = 0; i < 8 && 2 * i + 1 < n; ++i) tm.rc[i] = u16(p + 2 * i);
        break;
    case kMspMotor: {
        uint32_t sum = 0;
        uint8_t k = 0;
        for (uint8_t i = 0; i < 8 && 2 * i + 1 < n; ++i) {
            const uint16_t m = u16(p + 2 * i);
            if (m) { sum += m; ++k; }
        }
        tm.motor_avg = k ? static_cast<uint16_t>(sum / k) : 0;
        break;
    }
    case kMspAnalog:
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

inline void feed(uint8_t b, uint32_t now) {
    switch (step) {
    case kHeader1: if (b == '$') step = kHeader2; break;
    case kHeader2: step = (b == 'M') ? kDir : kHeader1; break;
    case kDir:
        if (b == '>') step = kSize;
        else { if (b == '!') ++tm.errors; step = kHeader1; }
        break;
    case kSize:
        size = b; crc = b; got = 0;
        step = (size <= sizeof(buf)) ? kCmd : kHeader1;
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

inline void sendFrame(uint8_t c, const uint8_t* p, uint8_t n) {
    uint8_t crc = static_cast<uint8_t>(n ^ c);
    const uint8_t head[] = {'$', 'M', '<', n, c};
    port.write(head, sizeof(head));
    for (uint8_t i = 0; i < n; ++i) crc ^= p[i];
    if (n) port.write(p, n);
    port.write(&crc, 1);
}

inline void sendTarget(const mf_msp_set_target_t& msg) {
    sendFrame(kMspSetTarget, reinterpret_cast<const uint8_t*>(&msg), sizeof(msg));
}

inline void probeWires() {
#if !defined(ESP8266)
    for (int pin : {kRxPin, kTxPin}) pinMode(pin, INPUT_PULLDOWN);
    delay(5);
    Serial.printf("FC wire probe: GPIO%d=%s GPIO%d=%s\n",
                  kRxPin, digitalRead(kRxPin) ? "HIGH" : "LOW",
                  kTxPin, digitalRead(kTxPin) ? "HIGH" : "LOW");
#endif
}

inline void begin() { probeWires(); detail::open(); }
inline bool alive(uint32_t now) { return tm.answers && since(now, tm.last_ms) < kStaleMs; }

bool block_wanted = false;
uint8_t release_left = 0;
uint32_t last_block_send = 0;

inline void sendArmingDisabled(bool disable) {
    const uint8_t v = disable ? 1 : 0;
    sendFrame(kMspSetArmingDisabled, &v, 1);
}

inline void estop() {
    block_wanted = true;
    release_left = 0;
    sendArmingDisabled(true);
    last_block_send = millis();
    Serial.println("FC ESTOP -> MSP_SET_ARMING_DISABLED 1");
}

inline void release() {
    block_wanted = false;
    release_left = 3;
    Serial.println("FC RESUME -> MSP_SET_ARMING_DISABLED 0");
}

inline void poll(uint32_t now) {
    if (since(now, last_block_send) >= kBlockRepeatMs && (block_wanted || release_left)) {
        last_block_send = now;
        sendArmingDisabled(block_wanted);
        if (!block_wanted) --release_left;
    }
    if (!tm.answers && since(now, detail::last_swap) >= kSwapMs) {
        detail::last_swap = now;
        detail::swapped = !detail::swapped;
        detail::open();
        Serial.printf("FC no answers -> trying RX=GPIO%d TX=GPIO%d\n",
                      detail::swapped ? kTxPin : kRxPin, detail::swapped ? kRxPin : kTxPin);
    }
    while (port.available()) detail::feed(static_cast<uint8_t>(port.read()), now);
    if (since(now, detail::last_cfg) >= kCfgPollMs) {
        detail::last_cfg = now;
        detail::request(kMspGpsRescue);
    } else if (since(now, detail::last_poll) >= kPollMs) {
        detail::last_poll = now;
        detail::request(detail::kOrder[detail::next]);
        detail::next = static_cast<uint8_t>((detail::next + 1) % sizeof(detail::kOrder));
    }
}

inline bool waitRescue(uint16_t seq0, uint32_t ms) {
    const uint32_t t0 = millis();
    while (since(millis(), t0) < ms) {
        while (port.available()) detail::feed(static_cast<uint8_t>(port.read()), millis());
        if (detail::rescue_seq != seq0) return true;
        yield();
    }
    return false;
}

inline bool setHover(uint16_t v) {
    if (!alive(millis()) || tm.armed || detail::rescue_n < 14 || v < 1100 || v > 1700) return false;
    uint8_t buf[32];
    const uint8_t n = detail::rescue_n;
    memcpy(buf, detail::rescue_raw, n);
    buf[12] = static_cast<uint8_t>(v & 0xFF);
    buf[13] = static_cast<uint8_t>(v >> 8);
    sendFrame(kMspSetGpsRescue, buf, n);
    delay(30);
    const uint16_t seq0 = detail::rescue_seq;
    detail::request(kMspGpsRescue);
    if (!waitRescue(seq0, 200) || tm.hover_cfg != v) return false;
    sendFrame(kMspEepromWrite, nullptr, 0);
    Serial.printf("FC ap_hover_throttle = %u, saved\n", v);
    return true;
}

// RC override channels (AETR + AUX1..AUX4):
//   aux1 (>1700): ARM
//   aux2 (>1300): ANGLE (OFF=1000 during IDLE/SPOOL to prevent ground I-term windup!)
//   aux3 (>1700): ALTHOLD + MSP_OVERRIDE
//   aux4 (>1700): POS_HOLD (OFF=1000 during IDLE/SPOOL; ON=1800 once airborne)
struct Sticks {
    uint16_t roll = 1500, pitch = 1500, throttle = 1000, yaw = 1500;
    uint16_t aux1 = 1000, aux2 = 1000, aux3 = 1000, aux4 = 1000;
};
Sticks out;
uint32_t last_rc_out = 0;

inline void sendRc(uint32_t now) {
    if (since(now, last_rc_out) < kRcOutMs) return;
    last_rc_out = now;
    const uint16_t ch[8] = {out.roll, out.pitch, out.throttle, out.yaw, out.aux1, out.aux2, out.aux3, out.aux4};
    sendFrame(kMspSetRawRc, reinterpret_cast<const uint8_t*>(ch), sizeof(ch));
}

inline bool overrideSwitchOn() { return tm.rc[6] > 1700; }

}  // namespace fc
