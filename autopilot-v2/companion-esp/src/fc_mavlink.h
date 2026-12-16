// Melfield v2 MAVLink v2 transport for ArduPilot (ArduCopter 4.5+ on Matek H743-SLIM V4 / DAKEFPV H743).
//
// Drop-in replacement for fc_msp.h when compiling with -DMELFIELD_FC_ARDUPILOT=1:
//   - Keeps 100% wire compatibility with mesh-lab ESP-NOW & station_web.py (http://localhost:8765)!
//   - Automatically sends SET_GPS_GLOBAL_ORIGIN on boot so EKF3 initializes without Mission Planner.
//   - Translates Melfield 3D ENU mission commands into ArduCopter GUIDED / TAKEOFF / LOCAL_NED / LAND.
//   - ESTOP triggers immediate ArduPilot emergency force-disarm (MAV_CMD_COMPONENT_ARM_DISARM param2=21196).
#pragma once
#include <Arduino.h>
#if defined(ESP8266)
#include <SoftwareSerial.h>
#endif
#include <cmath>
#include <cstring>

// Official MAVLink v2 headers (via PlatformIO lib_deps: mavlink/c_library_v2)
#include <ardupilotmega/mavlink.h>

#include "melfield_protocol.h"

inline uint32_t since(uint32_t now, uint32_t t) {
    const int32_t d = static_cast<int32_t>(now - t);
    return d > 0 ? static_cast<uint32_t>(d) : 0;
}

namespace fc {

#if defined(ESP8266)
constexpr int kRxPin = 13;          // D7 <- FC TX1 (Matek H743 SERIAL2)
constexpr int kTxPin = 12;          // D6 -> FC RX1 (Matek H743 SERIAL2)
constexpr uint32_t kBaud = 57600;
SoftwareSerial port;
#else
constexpr int kRxPin = 26;          // GPIO26 <- FC TX1 (Matek H743 SERIAL2)
constexpr int kTxPin = 27;          // GPIO27 -> FC RX1 (Matek H743 SERIAL2)
constexpr uint32_t kBaud = 115200;
HardwareSerial& port = Serial2;
#endif

constexpr uint8_t kGcsSysId = 250;
constexpr uint8_t kGcsCompId = MAV_COMP_ID_ONBOARD_COMPUTER;

// ArduCopter custom_mode numbers
constexpr uint32_t kModeStabilize = 0;
constexpr uint32_t kModeAltHold   = 2;
constexpr uint32_t kModeGuided    = 4;
constexpr uint32_t kModeLoiter    = 5;
constexpr uint32_t kModeLand      = 9;

constexpr uint32_t kStaleMs = 1500;
constexpr uint32_t kGcsHbMs = 500;       // 2 Hz GCS heartbeat (keeps FS_GCS_ENABLE happy)
constexpr uint32_t kOriginMs = 1000;
constexpr uint32_t kStreamReqMs = 3000;

struct Telemetry {
    bool armed = false;
    uint32_t arming_disable = 0;
    int16_t roll = 0, pitch = 0;          // 0.1 deg
    int16_t yaw = 0;                      // 0..359 deg
    uint16_t vbat_mv = 0;
    uint16_t rssi = 0;
    int32_t alt_cm = 0;
    int16_t vario_cms = 0;
    uint16_t rc[8] = {};
    uint16_t hover_cfg = 1420;
    int16_t baro_cm = 0, baro_temp = 0;
    int16_t acc[3] = {0, 0, 2048};
    uint32_t acc_ms = 0;

    // Position & estimator fields (same layout as fc_msp.h for main.cpp compatibility)
    int16_t pos_n = 0, pos_e = 0, vel_n = 0, vel_e = 0;
    uint8_t pos_flags = 0, pos_trust = 0;
    int16_t agl_cm = 0, vel_u_cms = 0;
    uint8_t fc_phase = MF_PHASE_IDLE;
    uint8_t flow_quality = 0;
    uint16_t hover_thr_pwm = 1420;
    bool has_v2_pos = true;
    uint32_t pos_ms = 0;

    int16_t acc_bias_n = 0, acc_bias_e = 0, acc_bias_u = 0;
    int16_t rf_raw_cm = -1;
    uint16_t flow_dt_ms = 0, flow_reject_cnt = 0;
    int16_t pos_err_cm = 0;
    uint8_t preflight_mask = 0;
    uint32_t diag_ms = 0;

    uint16_t motor_avg = 1000;
    uint32_t last_rx_ms = 0;
    uint32_t last_rf_ms = 0;
    uint32_t last_flow_ms = 0;
    uint32_t custom_mode = kModeStabilize;
    uint8_t fc_sysid = 1;
    uint8_t fc_compid = MAV_COMP_ID_AUTOPILOT1;
    bool swapped = false;
    bool estop_latched = false;
};

struct RcOut {
    uint16_t roll = 1500, pitch = 1500, throttle = 1000, yaw = 1500;
    uint16_t aux1 = 1000, aux2 = 1000, aux3 = 1000, aux4 = 1000;
};

inline Telemetry tm{};
inline RcOut out{};
inline bool block_wanted = false;

namespace detail {
inline mavlink_message_t rx_msg{};
inline mavlink_status_t rx_status{};
inline uint8_t tx_buf[MAVLINK_MAX_PACKET_LEN];

inline uint32_t last_hb_tx_ms = 0;
inline uint32_t last_origin_tx_ms = 0;
inline uint32_t last_stream_req_ms = 0;
inline uint32_t last_target_tx_ms = 0;
inline uint32_t last_arm_tx_ms = 0;
inline uint32_t settle_since_ms = 0;
inline uint8_t origin_sent_cnt = 0;
inline bool streams_configured = false;

// Active GUIDED mission target tracked in local NED (origin captured at takeoff)
inline bool takeoff_pending = false;
inline bool takeoff_sent = false;
inline bool move_active = false;
inline bool land_active = false;
inline float origin_n_m = 0.0f;
inline float origin_e_m = 0.0f;
inline float target_n_m = 0.0f;
inline float target_e_m = 0.0f;
inline float target_alt_m = 0.50f;
inline float rf_ground_cm = 24.0f;
inline bool rf_ground_locked = false;
inline bool prev_want_arm = false;

inline void sendMsg(const mavlink_message_t& m) {
    const uint16_t len = mavlink_msg_to_send_buffer(tx_buf, &m);
    port.write(tx_buf, len);
}

inline void sendHeartbeat() {
    mavlink_message_t m;
    mavlink_msg_heartbeat_pack(kGcsSysId, kGcsCompId, &m,
                               MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
    sendMsg(m);
}

inline void sendCommandLong(uint16_t cmd, float p1 = 0, float p2 = 0, float p3 = 0,
                            float p4 = 0, float p5 = 0, float p6 = 0, float p7 = 0) {
    mavlink_message_t m;
    mavlink_msg_command_long_pack(kGcsSysId, kGcsCompId, &m,
                                  tm.fc_sysid, tm.fc_compid,
                                  cmd, 0, p1, p2, p3, p4, p5, p6, p7);
    sendMsg(m);
}

inline void setMode(uint32_t custom_mode) {
    sendCommandLong(MAV_CMD_DO_SET_MODE,
                    static_cast<float>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
                    static_cast<float>(custom_mode));
}

inline void sendArmDisarm(bool arm, bool force = false) {
    sendCommandLong(MAV_CMD_COMPONENT_ARM_DISARM, arm ? 1.0f : 0.0f, force ? 21196.0f : 0.0f);
}

inline void sendGlobalOrigin() {
    // Fixed indoor reference origin (Kyiv, 100 m MSL) so EKF3 initializes without GPS/Mission Planner
    mavlink_message_t m;
    mavlink_msg_set_gps_global_origin_pack(kGcsSysId, kGcsCompId, &m,
                                           tm.fc_sysid,
                                           504501000,   // 50.4501 deg N
                                           305234000,   // 30.5234 deg E
                                           100000,      // 100.0 m
                                           0);
    sendMsg(m);
}

inline void setMessageInterval(uint16_t msg_id, float hz) {
    const float us = (hz > 0.0f) ? (1000000.0f / hz) : -1.0f;
    sendCommandLong(MAV_CMD_SET_MESSAGE_INTERVAL, static_cast<float>(msg_id), us);
}

inline void configureStreams() {
    setMessageInterval(MAVLINK_MSG_ID_ATTITUDE, 20.0f);
    setMessageInterval(MAVLINK_MSG_ID_LOCAL_POSITION_NED, 20.0f);
    setMessageInterval(MAVLINK_MSG_ID_DISTANCE_SENSOR, 10.0f);
    setMessageInterval(MAVLINK_MSG_ID_OPTICAL_FLOW, 10.0f);
    setMessageInterval(MAVLINK_MSG_ID_SYS_STATUS, 4.0f);
    setMessageInterval(MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 10.0f);
    setMessageInterval(MAVLINK_MSG_ID_SCALED_IMU, 10.0f);
    setMessageInterval(MAVLINK_MSG_ID_VFR_HUD, 10.0f);
}

inline void sendLocalPositionTarget(uint32_t now, float n_m, float e_m, float alt_m) {
    // Position-only mask (ignore vx,vy,vz,ax,ay,az,yaw,yaw_rate): bits 3..11 set = 0x0DF8
    constexpr uint16_t kPosOnlyMask =
        POSITION_TARGET_TYPEMASK_VX_IGNORE | POSITION_TARGET_TYPEMASK_VY_IGNORE |
        POSITION_TARGET_TYPEMASK_VZ_IGNORE | POSITION_TARGET_TYPEMASK_AX_IGNORE |
        POSITION_TARGET_TYPEMASK_AY_IGNORE | POSITION_TARGET_TYPEMASK_AZ_IGNORE |
        POSITION_TARGET_TYPEMASK_YAW_IGNORE | POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE;
    mavlink_message_t m;
    mavlink_msg_set_position_target_local_ned_pack(
        kGcsSysId, kGcsCompId, &m,
        now, tm.fc_sysid, tm.fc_compid,
        MAV_FRAME_LOCAL_NED, kPosOnlyMask,
        n_m, e_m, -alt_m,
        0.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 0.0f,
        0.0f, 0.0f);
    sendMsg(m);
}

inline void updateFlagsAndPhase(uint32_t now) {
    const bool rf_ok = (tm.last_rf_ms != 0 && since(now, tm.last_rf_ms) < 1200U && tm.rf_raw_cm >= 5);
    const bool flow_ok = (tm.last_flow_ms != 0 && since(now, tm.last_flow_ms) < 1200U && tm.flow_quality >= 20);
    const bool pos_ok = (tm.pos_ms != 0 && since(now, tm.pos_ms) < 1000U);

    uint8_t flags = 0;
    if (pos_ok) flags |= MF_FLAG_VALID_XY | MF_FLAG_VALID_Z;
    if (tm.armed) flags |= MF_FLAG_ARMED;
    if (tm.custom_mode == kModeGuided || tm.custom_mode == kModeLoiter) flags |= MF_FLAG_POS_HOLD_ACTIVE;
    if (!tm.armed || tm.agl_cm < 8) flags |= MF_FLAG_ON_GROUND;
    if (flow_ok) flags |= MF_FLAG_FLOW_HEALTHY;
    if (rf_ok) flags |= MF_FLAG_RF_HEALTHY;

    // Preflight health bitmask for companion interlock
    uint8_t pf = 0;
    if (!rf_ok) pf |= MF_PREFLIGHT_NO_RF;
    if (!flow_ok) pf |= MF_PREFLIGHT_NO_FLOW;
    if (std::abs(tm.roll) > 80 || std::abs(tm.pitch) > 80) pf |= MF_PREFLIGHT_BAD_TILT;
    tm.preflight_mask = pf;
    tm.diag_ms = now;

    // Track FC phase cleanly for coordinator & laser interlock
    if (!tm.armed) {
        if (land_active && tm.fc_phase == MF_PHASE_LAND) {
            tm.fc_phase = MF_PHASE_TOUCHDOWN;
        } else {
            tm.fc_phase = MF_PHASE_IDLE;
        }
        takeoff_pending = false;
        takeoff_sent = false;
        move_active = false;
        land_active = false;
        settle_since_ms = 0;
    } else if (land_active || tm.custom_mode == kModeLand) {
        tm.fc_phase = MF_PHASE_LAND;
    } else if (takeoff_pending) {
        tm.fc_phase = MF_PHASE_CLIMB;
        const float alt_err_cm = std::fabs(static_cast<float>(tm.agl_cm) - target_alt_m * 100.0f);
        if (takeoff_sent && alt_err_cm <= 8.0f && std::abs(tm.vel_u_cms) < 15) {
            if (settle_since_ms == 0) settle_since_ms = now;
            if (since(now, settle_since_ms) >= 350U) {
                takeoff_pending = false;
                tm.fc_phase = MF_PHASE_HOVER;
                settle_since_ms = 0;
            }
        } else {
            settle_since_ms = 0;
        }
    } else if (move_active) {
        tm.fc_phase = MF_PHASE_MOVE;
        const float dn = static_cast<float>(tm.pos_n) - (target_n_m - origin_n_m) * 100.0f;
        const float de = static_cast<float>(tm.pos_e) - (target_e_m - origin_e_m) * 100.0f;
        const float perr = std::sqrt(dn * dn + de * de);
        const float spd = std::sqrt(static_cast<float>(tm.vel_n * tm.vel_n + tm.vel_e * tm.vel_e));
        tm.pos_err_cm = static_cast<int16_t>(lroundf(perr));
        if (perr <= 7.0f && spd <= 12.0f) {
            if (settle_since_ms == 0) settle_since_ms = now;
            if (since(now, settle_since_ms) >= 350U) {
                move_active = false;
                tm.fc_phase = MF_PHASE_HOVER;
                settle_since_ms = 0;
            }
        } else {
            settle_since_ms = 0;
        }
    } else if (tm.agl_cm >= 15) {
        tm.fc_phase = MF_PHASE_HOVER;
    }

    // Laser-ready settled flag (pos err < 5cm, speed < 8cm/s, tilt < 6deg)
    if (tm.fc_phase == MF_PHASE_HOVER) {
        const float dn = static_cast<float>(tm.pos_n) - (target_n_m - origin_n_m) * 100.0f;
        const float de = static_cast<float>(tm.pos_e) - (target_e_m - origin_e_m) * 100.0f;
        const float perr = std::sqrt(dn * dn + de * de);
        const float spd = std::sqrt(static_cast<float>(tm.vel_n * tm.vel_n + tm.vel_e * tm.vel_e));
        tm.pos_err_cm = static_cast<int16_t>(lroundf(perr));
        if (perr <= 5.0f && spd <= 8.0f && std::abs(tm.roll) <= 60 && std::abs(tm.pitch) <= 60) {
            flags |= MF_FLAG_SETTLED;
        }
    }

    tm.pos_flags = flags;
    tm.arming_disable = tm.estop_latched ? 1U : 0U;
}

inline void handlePacket(const mavlink_message_t& m, uint32_t now) {
    tm.last_rx_ms = now;
    if (m.sysid != 0 && m.sysid != kGcsSysId) {
        tm.fc_sysid = m.sysid;
        tm.fc_compid = m.compid;
    }
    switch (m.msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT: {
        mavlink_heartbeat_t hb;
        mavlink_msg_heartbeat_decode(&m, &hb);
        if (hb.type == MAV_TYPE_GCS) break;
        tm.armed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
        tm.custom_mode = hb.custom_mode;
        break;
    }
    case MAVLINK_MSG_ID_ATTITUDE: {
        mavlink_attitude_t att;
        mavlink_msg_attitude_decode(&m, &att);
        constexpr float kRadToDeg = 57.2957795f;
        tm.roll = static_cast<int16_t>(lroundf(att.roll * kRadToDeg * 10.0f));
        tm.pitch = static_cast<int16_t>(lroundf(att.pitch * kRadToDeg * 10.0f));
        int y = static_cast<int>(lroundf(att.yaw * kRadToDeg));
        while (y < 0) y += 360;
        while (y >= 360) y -= 360;
        tm.yaw = static_cast<int16_t>(y);
        break;
    }
    case MAVLINK_MSG_ID_SYS_STATUS: {
        mavlink_sys_status_t st;
        mavlink_msg_sys_status_decode(&m, &st);
        if (st.voltage_battery != UINT16_MAX) {
            tm.vbat_mv = st.voltage_battery;
        }
        break;
    }
    case MAVLINK_MSG_ID_LOCAL_POSITION_NED: {
        mavlink_local_position_ned_t lp;
        mavlink_msg_local_position_ned_decode(&m, &lp);
        if (!tm.armed) {
            origin_n_m = lp.x;
            origin_e_m = lp.y;
        }
        tm.pos_n = static_cast<int16_t>(lroundf((lp.x - origin_n_m) * 100.0f));
        tm.pos_e = static_cast<int16_t>(lroundf((lp.y - origin_e_m) * 100.0f));
        tm.vel_n = static_cast<int16_t>(lroundf(lp.vx * 100.0f));
        tm.vel_e = static_cast<int16_t>(lroundf(lp.vy * 100.0f));
        tm.vel_u_cms = static_cast<int16_t>(lroundf(-lp.vz * 100.0f));
        tm.vario_cms = tm.vel_u_cms;
        // Prefer rangefinder-fused AGL when fresh, else -z from EKF3
        if (tm.last_rf_ms == 0 || since(now, tm.last_rf_ms) > 500U) {
            tm.agl_cm = static_cast<int16_t>(lroundf(-lp.z * 100.0f));
            tm.alt_cm = tm.agl_cm;
        }
        tm.pos_trust = 95;
        tm.pos_ms = now;
        break;
    }
    case MAVLINK_MSG_ID_DISTANCE_SENSOR: {
        mavlink_distance_sensor_t ds;
        mavlink_msg_distance_sensor_decode(&m, &ds);
        if (ds.current_distance >= ds.min_distance && ds.current_distance <= ds.max_distance) {
            const float raw = static_cast<float>(ds.current_distance);
            tm.rf_raw_cm = static_cast<int16_t>(ds.current_distance);
            if (!rf_ground_locked) {
                rf_ground_cm = raw;
                rf_ground_locked = true;
            } else if (!tm.armed) {
                rf_ground_cm += 0.15f * (raw - rf_ground_cm);
            }
            const int16_t agl = static_cast<int16_t>(lroundf(raw - rf_ground_cm));
            tm.agl_cm = (agl > 0) ? agl : 0;
            tm.alt_cm = tm.agl_cm;
            tm.last_rf_ms = now;
        }
        break;
    }
    case MAVLINK_MSG_ID_OPTICAL_FLOW: {
        mavlink_optical_flow_t of;
        mavlink_msg_optical_flow_decode(&m, &of);
        if (tm.last_flow_ms != 0) {
            const uint32_t dt = since(now, tm.last_flow_ms);
            if (dt < 2000U) tm.flow_dt_ms = static_cast<uint16_t>(dt);
        }
        tm.flow_quality = static_cast<uint8_t>((static_cast<uint32_t>(of.quality) * 100U) / 255U);
        tm.last_flow_ms = now;
        break;
    }
    case MAVLINK_MSG_ID_SERVO_OUTPUT_RAW: {
        mavlink_servo_output_raw_t sv;
        mavlink_msg_servo_output_raw_decode(&m, &sv);
        tm.motor_avg = static_cast<uint16_t>((sv.servo1_raw + sv.servo2_raw + sv.servo3_raw + sv.servo4_raw) / 4U);
        break;
    }
    case MAVLINK_MSG_ID_SCALED_IMU: {
        mavlink_scaled_imu_t imu;
        mavlink_msg_scaled_imu_decode(&m, &imu);
        tm.acc[0] = static_cast<int16_t>((static_cast<int32_t>(imu.xacc) * 2048) / 1000);
        tm.acc[1] = static_cast<int16_t>((static_cast<int32_t>(imu.yacc) * 2048) / 1000);
        tm.acc[2] = static_cast<int16_t>((static_cast<int32_t>(-imu.zacc) * 2048) / 1000);
        tm.acc_ms = now;
        break;
    }
    case MAVLINK_MSG_ID_VFR_HUD: {
        mavlink_vfr_hud_t hud;
        mavlink_msg_vfr_hud_decode(&m, &hud);
        tm.vario_cms = static_cast<int16_t>(lroundf(hud.climb * 100.0f));
        break;
    }
    default:
        break;
    }
}
}  // namespace detail

inline void begin() {
#if defined(ESP8266)
    port.begin(kBaud, SWSERIAL_8N1, kRxPin, kTxPin, false, 256);
#else
    port.begin(kBaud, SERIAL_8N1, kRxPin, kTxPin);
#endif
}

inline bool alive(uint32_t now) {
    return tm.last_rx_ms != 0 && since(now, tm.last_rx_ms) < kStaleMs;
}

inline bool overrideSwitchOn() {
    return tm.custom_mode == kModeGuided || tm.custom_mode == kModeLoiter;
}

inline void blockArm(uint32_t now) {
    (void)now;
    block_wanted = true;
    tm.estop_latched = true;
    detail::takeoff_pending = false;
    detail::takeoff_sent = false;
    detail::move_active = false;
    detail::land_active = false;
    // Immediate ArduPilot emergency force-disarm (cuts motors NOW on ESTOP!)
    detail::sendArmDisarm(false, true);
}

inline void estop() {
    blockArm(millis());
}

inline void release() {
    block_wanted = false;
    tm.estop_latched = false;
}

inline bool setHover(uint16_t pwm) {
    if (pwm < 1100 || pwm > 1700) return false;
    tm.hover_thr_pwm = pwm;
    tm.hover_cfg = pwm;
    const float hover_frac = static_cast<float>(pwm - 1000U) / 1000.0f;
    mavlink_message_t m;
    char pname[16] = {};
    memcpy(pname, "MOT_THST_HOVER", 14);
    mavlink_msg_param_set_pack(kGcsSysId, kGcsCompId, &m,
                               tm.fc_sysid, tm.fc_compid,
                               pname, hover_frac, MAV_PARAM_TYPE_REAL32);
    detail::sendMsg(m);
    return true;
}

inline void sendTarget(const mf_msp_set_target_t& msg) {
    if (tm.estop_latched && msg.cmd_mode != MF_CMD_IDLE) return;
    const uint32_t now = millis();
    switch (static_cast<mf_cmd_mode_e>(msg.cmd_mode)) {
    case MF_CMD_IDLE:
        detail::takeoff_pending = false;
        detail::takeoff_sent = false;
        detail::move_active = false;
        detail::land_active = false;
        if (tm.armed) detail::sendArmDisarm(false, false);
        break;
    case MF_CMD_TAKEOFF:
        detail::land_active = false;
        detail::move_active = false;
        detail::target_alt_m = static_cast<float>(msg.target_alt_cm) * 0.01f;
        detail::target_n_m = detail::origin_n_m;
        detail::target_e_m = detail::origin_e_m;
        detail::takeoff_pending = true;
        detail::takeoff_sent = false;
        detail::setMode(kModeGuided);
        if (!tm.armed) {
            detail::sendArmDisarm(true, false);
            detail::last_arm_tx_ms = now;
        } else {
            detail::sendCommandLong(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, detail::target_alt_m);
            detail::takeoff_sent = true;
        }
        break;
    case MF_CMD_HOVER_HOLD:
        detail::takeoff_pending = false;
        detail::move_active = false;
        detail::land_active = false;
        detail::target_n_m = detail::origin_n_m + static_cast<float>(msg.target_n_cm) * 0.01f;
        detail::target_e_m = detail::origin_e_m + static_cast<float>(msg.target_e_cm) * 0.01f;
        detail::target_alt_m = static_cast<float>(msg.target_alt_cm) * 0.01f;
        detail::setMode(kModeGuided);
        detail::sendLocalPositionTarget(now, detail::target_n_m, detail::target_e_m, detail::target_alt_m);
        break;
    case MF_CMD_MOVE_TO:
        detail::takeoff_pending = false;
        detail::land_active = false;
        detail::target_n_m = detail::origin_n_m + static_cast<float>(msg.target_n_cm) * 0.01f;
        detail::target_e_m = detail::origin_e_m + static_cast<float>(msg.target_e_cm) * 0.01f;
        detail::target_alt_m = static_cast<float>(msg.target_alt_cm) * 0.01f;
        detail::move_active = true;
        detail::settle_since_ms = 0;
        detail::setMode(kModeGuided);
        detail::sendLocalPositionTarget(now, detail::target_n_m, detail::target_e_m, detail::target_alt_m);
        detail::last_target_tx_ms = now;
        break;
    case MF_CMD_LAND:
    case MF_CMD_EMERG_LAND:
        detail::takeoff_pending = false;
        detail::takeoff_sent = false;
        detail::move_active = false;
        detail::land_active = true;
        detail::setMode(kModeLand);
        break;
    default:
        break;
    }
}

inline void poll(uint32_t now) {
    while (port.available()) {
        const uint8_t c = static_cast<uint8_t>(port.read());
        if (mavlink_parse_char(MAVLINK_COMM_0, c, &detail::rx_msg, &detail::rx_status)) {
            detail::handlePacket(detail::rx_msg, now);
        }
    }

    if (alive(now)) {
        // 1. Send GCS heartbeat @ 2 Hz
        if (since(now, detail::last_hb_tx_ms) >= kGcsHbMs) {
            detail::last_hb_tx_ms = now;
            detail::sendHeartbeat();
        }
        // 2. Request telemetry streams once on boot (and refresh if no attitude yet)
        if (!detail::streams_configured && since(now, detail::last_stream_req_ms) >= kStreamReqMs) {
            detail::last_stream_req_ms = now;
            detail::configureStreams();
            if (tm.pos_ms != 0) detail::streams_configured = true;
        }
        // 3. Automatically set EKF3 global origin while disarmed so GUIDED works without Mission Planner!
        if (!tm.armed && detail::origin_sent_cnt < 3 && since(now, detail::last_origin_tx_ms) >= kOriginMs) {
            detail::last_origin_tx_ms = now;
            detail::sendGlobalOrigin();
            ++detail::origin_sent_cnt;
        }
        // 4. Closed-loop takeoff handshake: once GUIDED + ARMED, fire MAV_CMD_NAV_TAKEOFF!
        if (detail::takeoff_pending && !detail::takeoff_sent && !tm.estop_latched) {
            if (tm.custom_mode != kModeGuided && since(now, detail::last_arm_tx_ms) >= 250U) {
                detail::setMode(kModeGuided);
                detail::last_arm_tx_ms = now;
            } else if (!tm.armed && since(now, detail::last_arm_tx_ms) >= 350U) {
                detail::sendArmDisarm(true, false);
                detail::last_arm_tx_ms = now;
            } else if (tm.armed && tm.custom_mode == kModeGuided) {
                detail::sendCommandLong(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, detail::target_alt_m);
                detail::takeoff_sent = true;
                detail::last_target_tx_ms = now;
            }
        }
        // 5. Refresh LOCAL_NED setpoint @ 2 Hz while moving/hovering in GUIDED
        if (tm.armed && detail::move_active && since(now, detail::last_target_tx_ms) >= 500U) {
            detail::last_target_tx_ms = now;
            detail::sendLocalPositionTarget(now, detail::target_n_m, detail::target_e_m, detail::target_alt_m);
        }
    }

    detail::updateFlagsAndPhase(now);
}

inline void sendRc(uint32_t now) {
    if (!alive(now)) return;
    // Mirror ground ARM / DISARM button clicks from station_web.py cleanly
    const bool want_arm = (out.aux1 >= 1700) && !tm.estop_latched;
    if (want_arm != detail::prev_want_arm) {
        detail::prev_want_arm = want_arm;
        if (want_arm && !tm.armed && !detail::takeoff_pending) {
            detail::setMode(kModeGuided);
            detail::sendArmDisarm(true, false);
        } else if (!want_arm && tm.armed) {
            detail::sendArmDisarm(false, false);
        }
    }
}

}  // namespace fc
