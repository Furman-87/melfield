/**
 * @file melfield_ekf.h
 * @brief Event-driven gyro-integrated optical flow & 3-state [pos, vel, acc_bias] EKF.
 *
 * Solves all three estimation root causes proved in the 2026-12-11 & 2026-12-14 logs:
 *  1. Integrates body gyro over the exact optical-flow packet window [t_prev, t_now]
 *     (eliminating Betaflight's 610 ms stale gyroSampleDelay=7 bug on 10 Hz Matek 3901-L0X).
 *  2. Event-driven measurement updates: each flow/rangefinder packet updates the EKF
 *     EXACTLY ONCE (eliminating Betaflight's 100 Hz stale-sample hammering & 1 Hz LPF lag).
 *  3. 3-state [p, v, b_a] Kalman filter per ENU axis with Joseph-form covariance update
 *     and Mahalanobis innovation gating: learns static tilt/acc bias online while keeping
 *     velocity estimation lag < 15 ms!
 */
#ifndef MELFIELD_EKF_H
#define MELFIELD_EKF_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* Optical flow parameters */
    float flow_scale;          /* Counts per rad (440.0 for Matek 3901-L0X, 200.0 for MTF-01) */
    float flow_rot_deg;        /* Mounting rotation deg CW */
    bool  flow_flip_x;         /* Flip X axis if mounted inverted */
    uint8_t flow_min_quality;  /* Minimum quality [0..100], default 25 */
    float flow_max_gyro_dps;   /* Reject flow above this body rotation rate, default 180 */
    float flow_min_alt_cm;     /* Min optical height above floor (cm), default 8 */
    float flow_max_alt_cm;     /* Max valid rangefinder distance (cm), 120 (3901) / 800 (MTF01) */

    /* EKF noise tuning */
    float q_acc_xy;            /* (cm/s^2)^2 horizontal accel process noise, default 3000 */
    float q_bias_xy;           /* (cm/s^2)^2/s horizontal bias random walk, default 25 */
    float r_flow_base;         /* (cm/s)^2 base flow velocity measurement variance, default 55 */
    float q_acc_z;             /* (cm/s^2)^2 vertical accel process noise, default 4000 */
    float q_bias_z;            /* (cm/s^2)^2/s vertical bias random walk, default 30 */
    float r_rf_alt;            /* cm^2 rangefinder altitude variance, default 4.0 */
    float max_bias_cmss;       /* Clamp learned accel bias (cm/s^2), default 150 (~8.7 deg) */
    float innov_gate_sigma2;   /* Mahalanobis gate chi^2 threshold (4^2 = 16.0) */
} mf_ekf_config_t;

typedef struct {
    float x[3];                /* [pos_cm, vel_cms, acc_bias_cmss] */
    float P[3][3];             /* Symmetric 3x3 error covariance */
    float q_acc;
    float q_bias;
    float max_bias;
} mf_kf3_t;

typedef struct {
    mf_ekf_config_t cfg;

    /* 3-state filters for East, North, Up */
    mf_kf3_t kf_e;
    mf_kf3_t kf_n;
    mf_kf3_t kf_u;

    /* Exact gyro & accel-moment integrators over current optical-flow packet window */
    float    gyro_int_roll_rad;
    float    gyro_int_pitch_rad;
    float    gyro_int_dt_s;
    float    flow_acc_mom_e;   /* int_0^dt tau * a_E(tau) dtau for exact zero-lag midpoint shift */
    float    flow_acc_mom_n;
    float    flow_acc_dt_s;
    uint32_t last_flow_ts_us;
    uint32_t last_good_flow_ts_us;
    uint32_t flow_dt_us;
    uint8_t  flow_quality;
    uint16_t flow_reject_cnt;
    uint8_t  consec_flow_reject;

    /* Rangefinder state */
    float    rf_raw_cm;        /* Latest tilt-compensated distance to floor (cm) */
    float    rf_ground_cm;     /* Calibrated floor distance while resting on legs (cm) */
    bool     rf_ground_locked;
    uint32_t last_rf_ts_us;
    float    rf_median_buf[5];
    uint8_t  rf_median_idx;
    uint8_t  rf_median_cnt;

    /* Cached body->flow rotation trig */
    float    cos_rot;
    float    sin_rot;

    /* Latest health & output flags */
    bool     on_ground;
    bool     valid_xy;
    bool     valid_z;
    bool     flow_healthy;
    bool     rf_healthy;
    uint32_t last_xy_meas_us;
    uint32_t last_z_meas_us;

    /* Diagnostics (latest event-driven optical flow ENU velocity) */
    float    last_flow_ve_cms;
    float    last_flow_vn_cms;
    float    trust_xy;
} mf_ekf_t;

void mf_ekf_default_config(mf_ekf_config_t *cfg, bool is_mtf01);
void mf_ekf_init(mf_ekf_t *ekf, const mf_ekf_config_t *cfg);
void mf_ekf_reset_xy(mf_ekf_t *ekf);
void mf_ekf_reset_all(mf_ekf_t *ekf);

/* Call at high rate (100-500 Hz) to accumulate body gyro between optical flow packets.
 * roll_dps: +right wing down; pitch_dps: +nose down. */
void mf_ekf_accumulate_gyro(mf_ekf_t *ekf, float roll_dps, float pitch_dps, float dt_s);

/* Call at 100 Hz to propagate [pos, vel, acc_bias] using earth-frame ENU linear accel (cm/s^2). */
void mf_ekf_predict(mf_ekf_t *ekf, uint32_t now_us, float dt_s,
                    float acc_e_cmss, float acc_n_cmss, float acc_u_cmss,
                    bool on_ground);

/* Call ONLY when a new rangefinder packet arrives (distance_mm < 0 means out-of-range). */
void mf_ekf_on_rangefinder(mf_ekf_t *ekf, uint32_t now_us, int32_t distance_mm,
                           float roll_deg, float pitch_deg, bool capture_ground_zero);

/* Call ONLY when a new optical flow packet arrives (motion_x=Left+, motion_y=Fwd+, quality 0..255). */
void mf_ekf_on_opticalflow(mf_ekf_t *ekf, uint32_t now_us,
                           int32_t motion_x, int32_t motion_y, uint8_t quality_255,
                           float roll_deg, float pitch_deg, float yaw_deg);

/* Convenience getters */
float mf_ekf_pos_e(const mf_ekf_t *ekf);
float mf_ekf_pos_n(const mf_ekf_t *ekf);
float mf_ekf_agl_cm(const mf_ekf_t *ekf);
float mf_ekf_vel_e(const mf_ekf_t *ekf);
float mf_ekf_vel_n(const mf_ekf_t *ekf);
float mf_ekf_vel_u(const mf_ekf_t *ekf);

#ifdef __cplusplus
}
#endif

#endif /* MELFIELD_EKF_H */
