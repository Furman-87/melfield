// Melfield v2 Companion Mission & Failsafe Coordinator.
//
// Architectural upgrade over legacy 04-swarm/src/autopilot.h:
//   - ZERO RC-stick fighting: sends direct 3D ENU targets & mission commands via
//     MSP_MELFIELD_SET_TARGET (197) while keeping roll/pitch/yaw sticks centered at 1500!
//   - Anti-windup ground discipline: keeps AUX2 (ANGLE) = 1000 (ACRO) and AUX4 (POS_HOLD) = 1000
//     during IDLE & SPOOL so tilted legs (-2.2 deg) cannot wind up inner PID I-terms.
//   - Strict preflight & laser interlocks using FC EKF health + MF_FLAG_SETTLED lock.
//   - Link-loss / deadman failsafe commands clean XY-held precision landing via FC.
//
// Compiles both for Arduino (ESP8266/ESP32) AND natively under host g++ (-DMELFIELD_NATIVE_TEST).
#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#include "melfield_protocol.h"

namespace mf_mission {

// Station-compatible phase codes (100% wire-compatible with VLishchenko/melfield tools/station.py!)
enum Phase : uint8_t {
    kGround = 0,
    kTakeoff = 1,
    kHover = 2,
    kMove = 3,
    kLand = 4,
    kOff = 5,
    kSpool = 6,
    kClimb = 7,
    kEmerg = 8,
};

enum DisarmReason : uint8_t {
    kDrNone = 0,
    kDrCommand = 1,
    kDrHbLost = 2,
    kDrEstop = 3,
    kDrTouchdown = 4,
    kDrPreflight = 5,
    kDrFcLost = 6,
    kDrTiltAbort = 7,
};

struct FcSnapshot {
    bool link_alive = false;
    bool armed = false;
    uint32_t arming_disable = 0;
    int16_t roll_ddeg = 0;      // 0.1 deg
    int16_t pitch_ddeg = 0;     // 0.1 deg
    int16_t yaw_deg = 0;        // 0..359 deg CW
    int16_t pos_n_cm = 0;
    int16_t pos_e_cm = 0;
    int16_t agl_cm = 0;
    uint8_t pos_flags = 0;      // MF_FLAG_*
    uint8_t fc_phase = MF_PHASE_IDLE;
    uint8_t preflight_mask = 0;
    uint16_t hover_thr_pwm = 1405;
    int16_t acc_z_raw = 2048;   // 2048 = 1g
    bool acc_fresh = false;
};

struct RcOut {
    uint16_t roll = 1500, pitch = 1500, throttle = 1000, yaw = 1500;
    uint16_t aux1 = 1000, aux2 = 1000, aux3 = 1000, aux4 = 1000;
};

constexpr uint32_t kHbTimeoutMs = 1800;       // deadman timeout for flight
constexpr uint32_t kLaserHbTimeoutMs = 700;   // tight deadman timeout for laser enable/fire
constexpr int16_t kMinAltCm = 35;
constexpr int16_t kMaxAltCm = 250;
constexpr int16_t kLaserMinAltCm = 35;
constexpr int16_t kLaserMaxAltCm = 250;
constexpr int16_t kLaserMaxTiltDdeg = 100;    // 10.0 deg

inline uint32_t ageMs(uint32_t now, uint32_t ts) {
    const int32_t d = static_cast<int32_t>(now - ts);
    return d > 0 ? static_cast<uint32_t>(d) : 0;
}

class Coordinator {
public:
    Phase phase = kOff;
    DisarmReason disarm_reason = kDrNone;
    bool want_arm = false;
    uint8_t hb_gas = 0;
    bool gas_blocked = false;

    // Mission targets (ENU cm relative to takeoff origin)
    int16_t target_n_cm = 0;
    int16_t target_e_cm = 0;
    int16_t target_alt_cm = 60;
    uint16_t move_vel_cms = 45;
    float origin_yaw_deg = 0.0f;

    // Pending MSP_MELFIELD_SET_TARGET frame (repeated 3x at 50 Hz for UART reliability)
    mf_msp_set_target_t pending_msg{};
    uint8_t pending_repeats = 0;
    uint8_t cmd_seq = 0;

    uint32_t last_hb_ms = 0;
    bool have_hb = false;
    uint32_t phase_start_ms = 0;
    uint32_t last_takeoff_tx_ms = 0;
    uint32_t last_land_tx_ms = 0;
    uint32_t link_lost_ms = 0;
    bool link_was_ok = true;
    uint16_t hover_pwm_track = 1405;

    // Optional timed hop (for bench/field hop tests)
    bool hop_active = false;
    uint32_t hop_end_ms = 0;

    void reset() {
        phase = kOff;
        want_arm = false;
        hb_gas = 0;
        gas_blocked = false;
        hop_active = false;
        pending_repeats = 0;
    }

    void onHeartbeat(uint8_t gas, uint32_t now) {
        last_hb_ms = now;
        have_hb = true;
        hb_gas = (gas <= 4) ? gas : 0;
    }

    bool hbFresh(uint32_t now, uint32_t max_ms = kHbTimeoutMs) const {
        return have_hb && ageMs(now, last_hb_ms) < max_ms;
    }

    void queueFcCmd(mf_cmd_mode_e mode, int16_t n_cm, int16_t e_cm, int16_t alt_cm, uint16_t vel_cms) {
        ++cmd_seq;
        if (cmd_seq == 0) cmd_seq = 1;
        pending_msg.cmd_mode = static_cast<uint8_t>(mode);
        pending_msg.seq = cmd_seq;
        pending_msg.target_n_cm = n_cm;
        pending_msg.target_e_cm = e_cm;
        pending_msg.target_alt_cm = alt_cm;
        pending_msg.max_vel_cms = vel_cms;
        pending_msg.target_yaw_deg = -1;
        pending_repeats = 3;
    }

    bool takePendingMsg(mf_msp_set_target_t& out) {
        if (pending_repeats == 0) return false;
        out = pending_msg;
        --pending_repeats;
        return true;
    }

    bool cmdArm(const FcSnapshot& fc, uint32_t now) {
        if (!fc.link_alive || !hbFresh(now)) return false;
        if (fc.arming_disable != 0) return false;
        if (phase != kOff && phase != kGround) return false;
        want_arm = true;
        phase = kGround;
        phase_start_ms = now;
        gas_blocked = false;
        queueFcCmd(MF_CMD_IDLE, 0, 0, 0, 0);
        return true;
    }

    void cmdDisarm(DisarmReason reason) {
        want_arm = false;
        hop_active = false;
        hb_gas = 0;
        phase = kOff;
        disarm_reason = reason;
        queueFcCmd(MF_CMD_IDLE, 0, 0, 0, 0);
    }

    bool cmdTakeoff(int16_t alt_cm, const FcSnapshot& fc, uint32_t now) {
        if (!fc.link_alive || !hbFresh(now)) return false;
        if (alt_cm < kMinAltCm) alt_cm = kMinAltCm;
        if (alt_cm > kMaxAltCm) alt_cm = kMaxAltCm;

        if (phase == kHover || phase == kMove) {
            target_alt_cm = alt_cm;
            queueFcCmd(MF_CMD_MOVE_TO, target_n_cm, target_e_cm, target_alt_cm, move_vel_cms);
            phase = kTakeoff;
            phase_start_ms = now;
            return true;
        }

        if (phase != kOff && phase != kGround) return false;
        // Strict preflight interlock before takeoff!
        if (fc.preflight_mask != 0) {
            disarm_reason = kDrPreflight;
            return false;
        }
        if (!(fc.pos_flags & MF_FLAG_RF_HEALTHY) || !(fc.pos_flags & MF_FLAG_FLOW_HEALTHY)) {
            disarm_reason = kDrPreflight;
            return false;
        }
        if (fc.arming_disable != 0 && !fc.armed) return false;

        want_arm = true;
        origin_yaw_deg = static_cast<float>(fc.yaw_deg);
        target_n_cm = 0;
        target_e_cm = 0;
        target_alt_cm = alt_cm;
        phase = kTakeoff;
        phase_start_ms = now;
        hop_active = false;
        queueFcCmd(MF_CMD_TAKEOFF, 0, 0, target_alt_cm, 45);
        return true;
    }

    bool cmdHop(int16_t alt_cm, uint16_t hold_ms, const FcSnapshot& fc, uint32_t now) {
        if (!cmdTakeoff(alt_cm, fc, now)) return false;
        hop_active = true;
        hop_end_ms = now + ((hold_ms > 500 && hold_ms <= 15000) ? hold_ms : 3000U);
        return true;
    }

    bool cmdHover(const FcSnapshot& fc, uint32_t now) {
        if (phase == kOff || phase == kGround) return false;
        hop_active = false;
        target_n_cm = fc.pos_n_cm;
        target_e_cm = fc.pos_e_cm;
        target_alt_cm = (fc.agl_cm >= kMinAltCm) ? fc.agl_cm : kMinAltCm;
        phase = kHover;
        phase_start_ms = now;
        queueFcCmd(MF_CMD_HOVER_HOLD, target_n_cm, target_e_cm, target_alt_cm, 45);
        return true;
    }

    // Move relative to takeoff heading: d_fwd_cm (+nose), d_right_cm (+right)
    bool cmdMoveRel(int16_t d_fwd_cm, int16_t d_right_cm, const FcSnapshot& fc, uint32_t now) {
        if (phase != kHover && phase != kMove) return false;
        if (!(fc.pos_flags & MF_FLAG_VALID_XY)) return false;
        const float yw = origin_yaw_deg * (3.14159265f / 180.0f);
        const float dn = d_fwd_cm * std::cos(yw) - d_right_cm * std::sin(yw);
        const float de = d_fwd_cm * std::sin(yw) + d_right_cm * std::cos(yw);
        target_n_cm = static_cast<int16_t>(target_n_cm + std::lround(dn));
        target_e_cm = static_cast<int16_t>(target_e_cm + std::lround(de));
        phase = kMove;
        phase_start_ms = now;
        queueFcCmd(MF_CMD_MOVE_TO, target_n_cm, target_e_cm, target_alt_cm, move_vel_cms);
        return true;
    }

    bool cmdLand(uint32_t now) {
        if (phase == kOff) return false;
        hop_active = false;
        if (phase == kGround) {
            cmdDisarm(kDrCommand);
            return true;
        }
        phase = kLand;
        phase_start_ms = now;
        last_land_tx_ms = now;
        queueFcCmd(MF_CMD_LAND, target_n_cm, target_e_cm, 0, 24);
        return true;
    }

    // 2026-12-15: ESP rebooted (brownout / watchdog) while the FC is flying. A fresh ESP would send
    // AUX1=1000 and Betaflight would disarm mid-air. Take over into a precision LAND instead.
    bool adoptAirborneFc(const FcSnapshot& fc, uint32_t now) {
        if (!fc.armed) return false;
        if (fc.fc_phase == MF_PHASE_IDLE || fc.fc_phase == MF_PHASE_SPOOL ||
            fc.fc_phase == MF_PHASE_TOUCHDOWN) return false;
        want_arm = true;
        target_n_cm = fc.pos_n_cm;
        target_e_cm = fc.pos_e_cm;
        phase = kLand;
        phase_start_ms = now;
        last_land_tx_ms = now;
        queueFcCmd(MF_CMD_LAND, target_n_cm, target_e_cm, 0, 24);
        return true;
    }
    bool cmdEmergLand(uint32_t now) {
        hop_active = false;
        if (phase == kOff || phase == kGround) {
            cmdDisarm(kDrCommand);
            return true;
        }
        phase = kEmerg;
        phase_start_ms = now;
        queueFcCmd(MF_CMD_EMERG_LAND, 0, 0, 0, 30);
        return true;
    }

    // Body-axis coordinates relative to takeoff heading (for station UI telemetry)
    float posFwdCm(const FcSnapshot& fc) const {
        const float yw = origin_yaw_deg * (3.14159265f / 180.0f);
        return fc.pos_n_cm * std::cos(yw) + fc.pos_e_cm * std::sin(yw);
    }
    float posRightCm(const FcSnapshot& fc) const {
        const float yw = origin_yaw_deg * (3.14159265f / 180.0f);
        return fc.pos_e_cm * std::cos(yw) - fc.pos_n_cm * std::sin(yw);
    }

    // Strict laser fire safety interlock: returns nullptr if allowed, else reason string.
    const char* checkLaserInterlock(const FcSnapshot& fc) const {
        if (!fc.link_alive) return "no FC link";
        if (!fc.armed) return nullptr;  // Disarmed on bench: allowed for safe alignment tests
        if (phase != kHover || fc.fc_phase != MF_PHASE_HOVER) return "armed and not hovering";
        if (!(fc.pos_flags & MF_FLAG_SETTLED)) return "drone not settled (<5cm, <8cm/s)";
        if (fc.agl_cm < kLaserMinAltCm || fc.agl_cm > kLaserMaxAltCm) return "AGL outside 35..250 cm";
        const int16_t ar = (fc.roll_ddeg < 0) ? -fc.roll_ddeg : fc.roll_ddeg;
        const int16_t ap = (fc.pitch_ddeg < 0) ? -fc.pitch_ddeg : fc.pitch_ddeg;
        if (ar > kLaserMaxTiltDdeg || ap > kLaserMaxTiltDdeg) return "tilt > 10 deg";
        return nullptr;
    }

    // 50 Hz tick: updates state transitions, failsafes, and builds clean RC override output.
    RcOut tick(const FcSnapshot& fc, bool gw_route_ok, uint32_t now) {
        RcOut rc{};  // Defaults: centered sticks 1500, throttle 1000, all AUX 1000 (ACRO, disarmed)
        if (fc.hover_thr_pwm >= 1150 && fc.hover_thr_pwm <= 1750) {
            hover_pwm_track = fc.hover_thr_pwm;
        }

        // 1. Track gateway link loss
        if (gw_route_ok) {
            link_was_ok = true;
            link_lost_ms = now;
        } else if (link_was_ok) {
            link_was_ok = false;
            link_lost_ms = now;
        }

        const bool airborne = (phase == kTakeoff || phase == kHover || phase == kMove ||
                               phase == kLand || phase == kEmerg);

        // 2. FC link lost -> immediate disarm request
        if (!fc.link_alive && phase != kOff) {
            cmdDisarm(kDrFcLost);
            return rc;
        }

        // 3. Deadman heartbeat or mesh link timeout -> graceful precision land (airborne) or disarm (ground)
        const bool hb_expired = !hbFresh(now, kHbTimeoutMs);
        const bool gw_expired = (!gw_route_ok && ageMs(now, link_lost_ms) > 1500U);
        if (phase == kGround && (hb_expired || gw_expired)) {
            cmdDisarm(kDrHbLost);
            return rc;
        }
        if ((phase == kTakeoff || phase == kHover || phase == kMove) && (hb_expired || gw_expired)) {
            cmdLand(now);
        }

        // 4. Mirror FC autopilot phase transitions cleanly
        // Closed-loop takeoff handshake: once FC finishes arming via AUX1, re-send TAKEOFF
        // every 100 ms until FC acknowledges entry into SPOOL/LIFTOFF/CLIMB.
        if (phase == kTakeoff && fc.armed && fc.fc_phase == MF_PHASE_IDLE &&
            pending_repeats == 0 && ageMs(now, last_takeoff_tx_ms) >= 100U) {
            last_takeoff_tx_ms = now;
            queueFcCmd(MF_CMD_TAKEOFF, 0, 0, target_alt_cm, 45);
        }
        // LAND handshake: re-send LAND (new seq) every 100 ms until the FC is actually landing.
        // Also needed after an ESP reboot: our seq restarts and may collide with the FC's last one.
        if (phase == kLand && fc.armed && pending_repeats == 0 && ageMs(now, last_land_tx_ms) >= 100U &&
            (fc.fc_phase == MF_PHASE_LIFTOFF || fc.fc_phase == MF_PHASE_CLIMB ||
             fc.fc_phase == MF_PHASE_HOVER || fc.fc_phase == MF_PHASE_MOVE)) {
            last_land_tx_ms = now;
            queueFcCmd(MF_CMD_LAND, target_n_cm, target_e_cm, 0, 24);
        }
        if (phase == kTakeoff && fc.fc_phase == MF_PHASE_HOVER) {
            phase = kHover;
            phase_start_ms = now;
        } else if (phase == kMove && fc.fc_phase == MF_PHASE_HOVER) {
            phase = kHover;
            phase_start_ms = now;
        } else if (airborne && fc.fc_phase == MF_PHASE_TOUCHDOWN) {
            cmdDisarm(kDrTouchdown);
            return rc;
        } else if (airborne && !fc.armed && ageMs(now, phase_start_ms) > 1200U) {
            // FC already disarmed cleanly after touchdown or abort
            cmdDisarm(kDrTouchdown);
            return rc;
        }

        // 5. Timed hop auto-landing
        if (hop_active && phase == kHover && static_cast<int32_t>(now - hop_end_ms) >= 0) {
            hop_active = false;
            cmdLand(now);
        }

        // 6. Build clean RC channels (ZERO stick fighting! Roll/Pitch/Yaw stay centered at 1500!)
        if (phase == kOff) {
            return rc;
        }

        if (phase == kGround) {
            rc.aux1 = want_arm ? 1800 : 1000;
            rc.aux2 = 1000;  // ACRO on ground -> ZERO I-term windup on tilted legs!
            rc.aux3 = 1000;
            rc.aux4 = 1000;
            // Safe bench gas check (levels 1..4 = 10/15/20/25%) with acc_z liftoff guard
            if (hb_gas > 0 && !gas_blocked) {
                if (fc.acc_fresh && fc.acc_z_raw > 2350) {
                    gas_blocked = true;
                } else {
                    static constexpr uint16_t kGasPwm[5] = {1000, 1100, 1150, 1200, 1250};
                    rc.throttle = kGasPwm[hb_gas];
                }
            }
            return rc;
        }

        // Before Betaflight finishes arming on a direct TAKEOFF from OFF, keep throttle=1000
        // and AUX3=1000 so Betaflight never blocks with ARMING_DISABLED_THROTTLE!
        if (phase == kTakeoff && !fc.armed) {
            rc.aux1 = 1800;
            rc.aux2 = 1000;
            rc.aux3 = 1000;
            rc.aux4 = 1000;
            rc.throttle = 1000;
            return rc;
        }

        // Autonomous flight phases (Takeoff / Hover / Move / Land / Emerg):
        // FC C11 core owns throttle (via ALTHOLD) and tilt (via POS_HOLD once airborne).
        // During SPOOL on the ground, keep AUX2 (ANGLE) & AUX4 (POS_HOLD) OFF to guarantee zero I-windup!
        const bool fc_spooling = (phase == kTakeoff &&
                                  (fc.fc_phase == MF_PHASE_IDLE || fc.fc_phase == MF_PHASE_SPOOL));
        rc.aux1 = 1800;                                         // ARM
        rc.aux2 = fc_spooling ? 1000 : 1800;                    // ACRO during spool, ANGLE once airborne!
        rc.aux3 = 1800;                                         // ALTHOLD + MSP_OVERRIDE -> FC C11 throttle
        rc.aux4 = (fc_spooling || phase == kEmerg) ? 1000 : 1800;  // POS_HOLD -> FC C11 XY controller
        rc.throttle = 1500;                                     // Neutral hover center for Betaflight
        return rc;
    }
};

}  // namespace mf_mission
