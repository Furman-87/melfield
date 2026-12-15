/**
 * @file test_core.c
 * @brief Native C11 unit test suite for melfield_ekf, melfield_traj, melfield_ctrl, and MSP structs.
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "melfield_ctrl.h"
#include "melfield_ekf.h"
#include "melfield_protocol.h"
#include "melfield_traj.h"

#define CHECK(cond, msg)                                                           \
    do {                                                                           \
        if (!(cond)) {                                                             \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg));      \
            exit(1);                                                               \
        }                                                                          \
    } while (0)

static void test_protocol_sizes(void) {
    CHECK(sizeof(mf_msp_position_t) == 18U, "mf_msp_position_t must be 18 bytes");
    CHECK(sizeof(mf_msp_set_target_t) == 12U, "mf_msp_set_target_t must be 12 bytes");
    CHECK(sizeof(mf_msp_diag_t) == 16U, "mf_msp_diag_t must be 16 bytes");
    printf("  [PASS] test_protocol_sizes\n");
}

static void test_gyro_derotation_cancels_pure_rotation(void) {
    mf_ekf_config_t cfg;
    mf_ekf_default_config(&cfg, false); /* Matek 3901-L0X: scale=440, 10 Hz */
    mf_ekf_t ekf;
    mf_ekf_init(&ekf, &cfg);

    /* Establish floor at 22 cm, then lift to 60 cm (82 cm sensor height) */
    uint32_t now_us = 100000U;
    mf_ekf_on_rangefinder(&ekf, now_us, 220, 0.0f, 0.0f, true);
    mf_ekf_predict(&ekf, now_us, 0.01f, 0.0f, 0.0f, 0.0f, false);
    now_us += 100000U;
    mf_ekf_on_rangefinder(&ekf, now_us, 820, 0.0f, 0.0f, false);
    /* First flow packet initializes timestamp */
    mf_ekf_on_opticalflow(&ekf, now_us, 0, 0, 200, 0.0f, 0.0f, 0.0f);

    /* Pure roll oscillation at +25 deg/s for 100 ms with ZERO translation!
     * Optical flow sees +omega_x * dt * 440 counts on motion_x, 0 on motion_y. */
    const float roll_dps = 25.0f;
    const float roll_rad = roll_dps * (float)(3.14159265358979323846 / 180.0);
    for (int i = 0; i < 10; ++i) {
        now_us += 10000U;
        mf_ekf_accumulate_gyro(&ekf, roll_dps, 0.0f, 0.01f);
        mf_ekf_predict(&ekf, now_us, 0.01f, 0.0f, 0.0f, 0.0f, false);
    }
    const int32_t mx = (int32_t)lrintf(roll_rad * 0.10f * cfg.flow_scale);
    mf_ekf_on_opticalflow(&ekf, now_us, mx, 0, 220, 0.0f, 0.0f, 0.0f);

    CHECK(fabsf(ekf.last_flow_ve_cms) < 1.5f, "pure roll rotation must produce ~0 horizontal flow velocity");
    CHECK(fabsf(mf_ekf_vel_e(&ekf)) < 1.0f, "EKF velocity must stay ~0 under pure roll rotation");
    printf("  [PASS] test_gyro_derotation_cancels_pure_rotation (res_vE=%.2f cm/s)\n", ekf.last_flow_ve_cms);
}

static void test_ekf_learns_accel_bias_under_static_tilt(void) {
    mf_ekf_config_t cfg;
    mf_ekf_default_config(&cfg, false);
    mf_ekf_t ekf;
    mf_ekf_init(&ekf, &cfg);

    /* True drone is stationary (v=0), but IMU has a +35 cm/s^2 (~2 deg) bias on East! */
    uint32_t now_us = 100000U;
    mf_ekf_on_rangefinder(&ekf, now_us, 220, 0.0f, 0.0f, true);
    now_us += 10000U;
    mf_ekf_on_rangefinder(&ekf, now_us, 720, 0.0f, 0.0f, false);
    mf_ekf_on_opticalflow(&ekf, now_us, 0, 0, 210, 0.0f, 0.0f, 0.0f);

    for (int step = 1; step <= 400; ++step) { /* 4.0 s @ 100 Hz */
        now_us += 10000U;
        mf_ekf_accumulate_gyro(&ekf, 0.0f, 0.0f, 0.01f);
        mf_ekf_predict(&ekf, now_us, 0.01f, 35.0f, -20.0f, 0.0f, false);
        if (step % 3 == 0) {
            mf_ekf_on_rangefinder(&ekf, now_us, 720, 0.0f, 0.0f, false);
        }
        if (step % 10 == 0) { /* 10 Hz Matek 3901-L0X */
            mf_ekf_on_opticalflow(&ekf, now_us, 0, 0, 210, 0.0f, 0.0f, 0.0f);
        }
    }

    CHECK(fabsf(ekf.kf_e.x[2] - 35.0f) < 3.0f, "EKF must learn +35 cm/s^2 East bias");
    CHECK(fabsf(ekf.kf_n.x[2] - (-20.0f)) < 3.0f, "EKF must learn -20 cm/s^2 North bias");
    CHECK(fabsf(mf_ekf_vel_e(&ekf)) < 2.0f, "EKF velocity must converge to ~0 despite bias");
    printf("  [PASS] test_ekf_learns_accel_bias_under_static_tilt (bE=%.1f, bN=%.1f cm/s^2)\n",
           ekf.kf_e.x[2], ekf.kf_n.x[2]);
}

static void test_ekf_yaw_rotation_signs(void) {
    mf_ekf_config_t cfg;
    mf_ekf_default_config(&cfg, false);
    mf_ekf_t ekf;
    mf_ekf_init(&ekf, &cfg);

    /* Facing EAST (yaw = 90 deg): moving FORWARD (+motion_y) must give +East, 0 North!
     * Moving RIGHT (-motion_x) must give 0 East, -North (South)! */
    uint32_t now_us = 100000U;
    mf_ekf_on_rangefinder(&ekf, now_us, 1000, 0.0f, 0.0f, false); /* 100 cm optical height */
    mf_ekf_on_opticalflow(&ekf, now_us, 0, 0, 220, 0.0f, 0.0f, 90.0f);
    now_us += 100000U;
    mf_ekf_predict(&ekf, now_us, 0.01f, 0.0f, 0.0f, 0.0f, false);

    /* Forward at 50 cm/s at h=100 cm -> 0.5 rad/s * 0.1s * 440 = +22 counts on Y */
    mf_ekf_on_opticalflow(&ekf, now_us, 0, 22, 220, 0.0f, 0.0f, 90.0f);
    CHECK(fabsf(ekf.last_flow_ve_cms - 50.0f) < 1.0f, "yaw=90 fwd flow -> +East");
    CHECK(fabsf(ekf.last_flow_vn_cms) < 1.0f, "yaw=90 fwd flow -> 0 North");

    /* Right at 50 cm/s -> motion_x = -22 (Left-positive!) -> South = -50 cm/s North */
    now_us += 100000U;
    mf_ekf_on_opticalflow(&ekf, now_us, -22, 0, 220, 0.0f, 0.0f, 90.0f);
    CHECK(fabsf(ekf.last_flow_ve_cms) < 1.0f, "yaw=90 right flow -> 0 East");
    CHECK(fabsf(ekf.last_flow_vn_cms - (-50.0f)) < 1.0f, "yaw=90 right flow -> -North");
    printf("  [PASS] test_ekf_yaw_rotation_signs\n");
}

static void test_scurve_trajectory_zero_overshoot(void) {
    mf_traj_3d_t tr;
    mf_traj_init(&tr, 0.0f, 0.0f, 60.0f);
    mf_traj_set_xy_target(&tr, 40.0f, -30.0f, 45.0f, 120.0f, 600.0f);

    float max_s = 0.0f;
    float max_v = 0.0f;
    float max_a = 0.0f;
    for (int i = 0; i < 400; ++i) {
        mf_traj_step(&tr, 0.01f);
        float s = tr.horiz_s.pos;
        float v = sqrtf(tr.vref_e * tr.vref_e + tr.vref_n * tr.vref_n);
        float a = sqrtf(tr.aref_e * tr.aref_e + tr.aref_n * tr.aref_n);
        if (s > max_s) max_s = s;
        if (v > max_v) max_v = v;
        if (a > max_a) max_a = a;
        /* Straight-line invariant: cross-track error must be 0 */
        float xte = fabsf(tr.ref_e * (-0.6f) - tr.ref_n * (0.8f));
        CHECK(xte < 0.01f, "2D diagonal trajectory must stay strictly on line");
    }

    CHECK(mf_traj_xy_done(&tr, 0.5f), "50 cm trajectory must finish within 4 s");
    CHECK(max_s <= 50.05f, "trajectory must have ZERO overshoot");
    CHECK(max_v <= 45.5f, "trajectory must obey v_max");
    CHECK(max_a <= 121.0f, "trajectory must obey a_max");
    CHECK(fabsf(tr.ref_e - 40.0f) < 0.1f && fabsf(tr.ref_n - (-30.0f)) < 0.1f, "must land exactly on target");
    printf("  [PASS] test_scurve_trajectory_zero_overshoot (max_s=%.2f/50, max_v=%.1f, max_a=%.1f)\n",
           max_s, max_v, max_a);
}

static void test_preflight_and_spool_anti_windup(void) {
    mf_autopilot_t ap;
    mf_autopilot_init(&ap, NULL, NULL);

    /* Without sensors, takeoff MUST be refused */
    CHECK(!mf_autopilot_cmd_takeoff(&ap, 60.0f, 0.0f, -2.2f, 0.0f), "takeoff must fail without RF/flow");
    CHECK((ap.preflight_mask & (MF_PREFLIGHT_NO_RF | MF_PREFLIGHT_NO_FLOW)) != 0U, "preflight mask must flag missing sensors");

    /* Feed healthy RF (22.5 cm) and optical flow */
    uint32_t now_us = 100000U;
    mf_ekf_on_rangefinder(&ap.ekf, now_us, 225, 0.2f, -2.2f, true);
    mf_ekf_on_opticalflow(&ap.ekf, now_us, 0, 0, 200, 0.2f, -2.2f, 0.0f);
    mf_ctrl_output_t out;
    mf_autopilot_step(&ap, now_us, 0.01f, true, 0.2f, -2.2f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, &out);

    /* Excessive ground tilt (12 deg) must be refused */
    CHECK(!mf_autopilot_cmd_takeoff(&ap, 60.0f, 0.0f, 12.0f, 0.0f), "takeoff must refuse >8 deg floor tilt");

    /* Normal -2.2 deg legs: takeoff accepted -> enters SPOOL in ACRO with reset_inner_i=true */
    CHECK(mf_autopilot_cmd_takeoff(&ap, 60.0f, 0.2f, -2.2f, 0.0f), "takeoff must succeed with healthy sensors");
    CHECK(ap.phase == MF_PHASE_SPOOL, "takeoff must start in SPOOL");
    now_us += 10000U;
    mf_autopilot_step(&ap, now_us, 0.01f, true, 0.2f, -2.2f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, &out);
    CHECK(!out.angle_mode && out.reset_inner_i, "SPOOL must stay in ACRO with inner I reset (no leg windup!)");
    printf("  [PASS] test_preflight_and_spool_anti_windup\n");
}

int main(void) {
    printf("Running Melfield C11 Autopilot Core Unit Tests...\n");
    test_protocol_sizes();
    test_gyro_derotation_cancels_pure_rotation();
    test_ekf_learns_accel_bias_under_static_tilt();
    test_ekf_yaw_rotation_signs();
    test_scurve_trajectory_zero_overshoot();
    test_preflight_and_spool_anti_windup();
    printf("ALL C11 CORE UNIT TESTS PASSED!\n");
    return 0;
}
