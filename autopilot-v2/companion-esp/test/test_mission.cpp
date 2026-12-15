// Native C++17 unit tests for Companion Mission Coordinator & Laser Safety Interlocks.
#define MELFIELD_NATIVE_TEST 1
#include <cassert>
#include <cstdio>
#include <cstring>
#include "autopilot_mission.h"

using namespace mf_mission;

static FcSnapshot healthyGroundFc() {
    FcSnapshot s{};
    s.link_alive = true;
    s.armed = false;
    s.arming_disable = 0;
    s.yaw_deg = 90;  // Facing East
    s.pos_flags = MF_FLAG_RF_HEALTHY | MF_FLAG_FLOW_HEALTHY | MF_FLAG_ON_GROUND;
    s.fc_phase = MF_PHASE_IDLE;
    s.preflight_mask = 0;
    return s;
}

static void test_preflight_blocks_bad_sensors() {
    Coordinator c;
    c.onHeartbeat(0, 100);
    auto fc = healthyGroundFc();
    fc.preflight_mask = MF_PREFLIGHT_NO_FLOW;
    assert(!c.cmdTakeoff(60, fc, 120));
    assert(c.phase == kOff);

    fc.preflight_mask = 0;
    fc.pos_flags = MF_FLAG_ON_GROUND;  // missing RF/FLOW flags
    assert(!c.cmdTakeoff(60, fc, 140));
    std::printf("  [PASS] test_preflight_blocks_bad_sensors\n");
}

static void test_spool_acro_zero_stick_fighting() {
    Coordinator c;
    c.onHeartbeat(0, 100);
    auto fc = healthyGroundFc();
    assert(c.cmdTakeoff(65, fc, 120));
    assert(c.phase == kTakeoff);

    mf_msp_set_target_t msg{};
    assert(c.takePendingMsg(msg));
    assert(msg.cmd_mode == MF_CMD_TAKEOFF);
    assert(msg.target_alt_cm == 65);

    // During FC SPOOL phase: AUX1=ARM, AUX2=1000 (ACRO!), AUX3=1800, AUX4=1000 (NO POS_HOLD!), sticks=1500
    fc.armed = true;
    fc.fc_phase = MF_PHASE_SPOOL;
    auto rc = c.tick(fc, true, 200);
    assert(rc.aux1 == 1800);
    assert(rc.aux2 == 1000);
    assert(rc.aux3 == 1800);
    assert(rc.aux4 == 1000);
    assert(rc.roll == 1500 && rc.pitch == 1500 && rc.yaw == 1500);

    // Once airborne (LIFTOFF/CLIMB/HOVER): AUX2=1800 (ANGLE), AUX4=1800 (POS_HOLD), sticks STILL 1500!
    fc.fc_phase = MF_PHASE_CLIMB;
    rc = c.tick(fc, true, 600);
    assert(rc.aux2 == 1800 && rc.aux4 == 1800);
    assert(rc.roll == 1500 && rc.pitch == 1500);

    fc.fc_phase = MF_PHASE_HOVER;
    fc.pos_flags |= MF_FLAG_VALID_XY | MF_FLAG_VALID_Z;
    rc = c.tick(fc, true, 1200);
    assert(c.phase == kHover);

    // Move +40 cm Forward at yaw=90 deg (facing East) -> +40 cm East, 0 cm North!
    assert(c.cmdMoveRel(40, 0, fc, 1250));
    assert(c.takePendingMsg(msg));
    assert(msg.cmd_mode == MF_CMD_MOVE_TO);
    assert(msg.target_e_cm == 40 && msg.target_n_cm == 0);
    std::printf("  [PASS] test_spool_acro_zero_stick_fighting\n");
}

static void test_laser_interlocks() {
    Coordinator c;
    auto fc = healthyGroundFc();

    // 1. Disarmed on bench -> allowed (nullptr)
    assert(c.checkLaserInterlock(fc) == nullptr);

    // 2. No FC link -> blocked
    fc.link_alive = false;
    assert(c.checkLaserInterlock(fc) != nullptr);

    // 3. Armed but not settled -> blocked
    fc.link_alive = true;
    fc.armed = true;
    c.phase = kHover;
    fc.fc_phase = MF_PHASE_HOVER;
    fc.agl_cm = 60;
    fc.pos_flags = MF_FLAG_VALID_XY | MF_FLAG_VALID_Z | MF_FLAG_ARMED;  // Missing MF_FLAG_SETTLED!
    assert(c.checkLaserInterlock(fc) != nullptr);

    // 4. Armed + HOVER + SETTLED + AGL=60 + tilt=4 deg -> ALLOWED!
    fc.pos_flags |= MF_FLAG_SETTLED;
    fc.roll_ddeg = 40;
    fc.pitch_ddeg = -30;
    assert(c.checkLaserInterlock(fc) == nullptr);

    // 5. AGL too low (25 cm) -> blocked
    fc.agl_cm = 25;
    assert(c.checkLaserInterlock(fc) != nullptr);

    // 6. Tilt > 10 deg -> blocked
    fc.agl_cm = 60;
    fc.roll_ddeg = 115;
    assert(c.checkLaserInterlock(fc) != nullptr);
    std::printf("  [PASS] test_laser_interlocks\n");
}

static void test_failsafe_hb_loss_triggers_precision_land() {
    Coordinator c;
    c.onHeartbeat(0, 100);
    auto fc = healthyGroundFc();
    assert(c.cmdTakeoff(60, fc, 120));
    fc.armed = true;
    fc.fc_phase = MF_PHASE_HOVER;
    c.tick(fc, true, 500);
    assert(c.phase == kHover);

    // Drop heartbeat for > 1800 ms -> commands clean FC precision LAND!
    c.tick(fc, true, 2500);
    assert(c.phase == kLand);
    mf_msp_set_target_t msg{};
    assert(c.takePendingMsg(msg));
    assert(msg.cmd_mode == MF_CMD_LAND);

    // FC reaches touchdown -> companion disarms cleanly!
    fc.fc_phase = MF_PHASE_TOUCHDOWN;
    auto rc = c.tick(fc, true, 5000);
    assert(c.phase == kOff);
    assert(rc.aux1 == 1000);
    std::printf("  [PASS] test_failsafe_hb_loss_triggers_precision_land\n");
}

static void test_esp_reboot_midair_lands_not_disarms() {
    // Fresh Coordinator = ESP just rebooted (brownout) while the FC is hovering at 50 cm.
    Coordinator c;
    FcSnapshot fc{};
    fc.link_alive = true;
    fc.armed = true;
    fc.fc_phase = MF_PHASE_HOVER;
    fc.agl_cm = 50;
    fc.pos_n_cm = 7;
    fc.pos_e_cm = -4;
    assert(c.adoptAirborneFc(fc, 1000));
    assert(c.phase == kLand);
    mf_msp_set_target_t msg{};
    assert(c.takePendingMsg(msg));
    assert(msg.cmd_mode == MF_CMD_LAND);
    assert(msg.target_n_cm == 7 && msg.target_e_cm == -4);
    while (c.takePendingMsg(msg)) {}

    // No heartbeat from the station yet: must still keep the drone armed and in auto modes.
    auto rc = c.tick(fc, false, 1020);
    assert(rc.aux1 == 1800 && rc.aux3 == 1800 && rc.aux4 == 1800 && rc.throttle == 1500);

    // FC ignored the first LAND (seq collision after reboot) -> re-sent with a NEW seq.
    const uint8_t first_seq = msg.seq;
    rc = c.tick(fc, false, 1200);
    assert(c.takePendingMsg(msg));
    assert(msg.cmd_mode == MF_CMD_LAND && msg.seq != first_seq);
    while (c.takePendingMsg(msg)) {}

    // FC now landing -> no more re-sends; touchdown -> clean disarm.
    fc.fc_phase = MF_PHASE_LAND;
    c.tick(fc, false, 1400);
    assert(!c.takePendingMsg(msg));
    fc.fc_phase = MF_PHASE_TOUCHDOWN;
    rc = c.tick(fc, false, 3000);
    assert(c.phase == kOff && rc.aux1 == 1000);

    // Rebooted on the ground (disarmed, or armed but IDLE) -> no takeover.
    Coordinator g;
    FcSnapshot gfc{};
    gfc.link_alive = true;
    assert(!g.adoptAirborneFc(gfc, 1000));
    gfc.armed = true;
    gfc.fc_phase = MF_PHASE_IDLE;
    assert(!g.adoptAirborneFc(gfc, 1000));
    assert(g.phase == kOff);
    std::printf("  [PASS] test_esp_reboot_midair_lands_not_disarms\n");
}

int main() {
    std::printf("Running Companion Mission & Laser Interlock C++17 Tests...\n");
    test_preflight_blocks_bad_sensors();
    test_spool_acro_zero_stick_fighting();
    test_laser_interlocks();
    test_failsafe_hb_loss_triggers_precision_land();
    test_esp_reboot_midair_lands_not_disarms();
    std::printf("ALL COMPANION MISSION TESTS PASSED!\n");
    return 0;
}
