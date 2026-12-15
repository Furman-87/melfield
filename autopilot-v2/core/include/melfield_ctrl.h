/**
 * @file melfield_ctrl.h
 * @brief Production Cascaded Autopilot Controller & Takeoff/Hover/Move/Land State Machine.
 *
 * Key design properties:
 *  - Anti-windup ground SPOOL in ACRO (no ANGLE/POS_HOLD fighting tilted landing legs).
 *  - Clean LIFTOFF ramp out of ground effect (> 8 cm AGL) with freshly reset inner I-term.
 *  - Full XY position hold locked immediately upon clearing legs, held through climb, hover,
 *    precision moves, AND landing descent down to 8 cm AGL.
 *  - Cascaded P-position -> PI-velocity + trajectory acceleration feedforward -> tilt (deg),
 *    with exact yaw rotation and circular tilt limiting (no laggy 3 Hz PT3 filter).
 *  - Nonlinear thrust-curve + tilt-compensated + online-hover-adapting altitude controller.
 *  - Multi-criteria fast touchdown detection + instant disarm to prevent landing tip-over.
 */
#ifndef MELFIELD_CTRL_H
#define MELFIELD_CTRL_H

#include <stdbool.h>
#include <stdint.h>

#include "melfield_ekf.h"
#include "melfield_traj.h"
#include "melfield_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* Horizontal cascaded PID + FF gains */
    float kp_pos;              /* (cm/s) / cm, default 1.7 */
    float max_pos_corr_vel;    /* cm/s max velocity correction from pos error, default 75 */
    float kp_vel;              /* (cm/s^2) / (cm/s), default 3.2 */
    float ki_vel;              /* (cm/s^2) / cm, default 1.1 */
    float max_vel_i_cmss;      /* Integral clamp (cm/s^2), default 160 (~9.2 deg) */
    float k_drag_ff;           /* (cm/s^2) / (cm/s) linear drag FF, default 0.12 */
    float max_tilt_deg;        /* Circular tilt limit (deg), default 14.0 */
    float land_low_tilt_deg;   /* Reduced tilt limit below 10 cm during land, default 4.0 */

    /* Horizontal trajectory defaults */
    float move_vmax_cms;       /* Default cruise speed for MOVE (cm/s), default 45 */
    float move_amax_cmss;      /* Default accel/decel (cm/s^2), default 120 */
    float move_jmax_cmsss;     /* Default jerk limit (cm/s^3), default 600 */

    /* Vertical altitude controller gains */
    float kp_z;                /* (cm/s) / cm, default 2.2 */
    float max_vz_corr;         /* cm/s, default 65 */
    float kp_vz;               /* (cm/s^2) / (cm/s), default 4.2 */
    float ki_vz;               /* (cm/s^2) / cm, default 1.8 */
    float max_vz_i_cmss;       /* cm/s^2, default 260 */
    float climb_vmax_cms;      /* Default takeoff climb speed (cm/s), default 45 */
    float climb_amax_cmss;     /* Vertical accel (cm/s^2), default 120 */
    float land_fast_cms;       /* Descent speed above 25 cm AGL (cm/s), default 24 */
    float land_slow_cms;       /* Final touchdown speed below 25 cm AGL (cm/s), default 12 */

    /* Propulsion & takeoff/landing parameters */
    float hover_u_init;        /* Nominal hover collective fraction [0.15..0.75], default 0.405 */
    float thrust_exp;          /* Thrust exponent u^gamma, default 1.55 */
    float spool_time_s;        /* Ground spool ramp duration (s), default 0.50 */
    float spool_frac;          /* Target spool collective = hover_u * spool_frac, default 0.80 */
    float liftoff_boost_frac;  /* Liftoff collective boost above hover_u, default 1.13 */
    float liftoff_agl_cm;      /* AGL threshold confirming clean liftoff off legs, default 8.0 */
    float liftoff_timeout_s;   /* Abort takeoff if not off ground within this time, default 1.5 */
    float min_alt_cm;          /* Minimum allowed target altitude (cm), default 35 */
    float max_alt_cm;          /* Ceiling (cm), 95 for Matek 3901-L0X, 250 for MTF-01 */
    float hover_adapt_rate;    /* Slow hover throttle adaptation rate (1/s), default 0.15 */

    /* Safety thresholds */
    float max_preflight_tilt_deg; /* Max ground tilt allowed to start takeoff, default 8.0 */
    float touch_acc_z_g;          /* Impact touchdown threshold (g), default 1.38 */
    float emerg_descent_rate_cms; /* Emergency descent speed if RF healthy, default 30 */
} mf_ctrl_config_t;

typedef struct {
    float throttle_u;          /* Normalized collective [0.0..1.0] */
    float roll_cmd_deg;        /* Desired roll (+right wing down), deg */
    float pitch_cmd_deg;       /* Desired pitch (+nose down), deg */
    float yaw_rate_dps;        /* Desired yaw rate (+CCW), deg/s */
    bool  angle_mode;          /* True = ANGLE mode active; False = ACRO (idle/spool/touchdown) */
    bool  reset_inner_i;       /* One-shot pulse to zero inner FC rate PID I-term at liftoff */
    bool  request_disarm;      /* True once touchdown or abort demands immediate disarm */
} mf_ctrl_output_t;

typedef struct {
    mf_ctrl_config_t cfg;
    mf_ekf_t         ekf;
    mf_traj_3d_t     traj;

    mf_phase_e       phase;
    float            phase_time_s;
    float            hover_u_adapt;

    /* Velocity/altitude integrators */
    float            vel_i_e;
    float            vel_i_n;
    float            vz_i;

    /* Mission targets (ENU cm relative to takeoff origin) */
    float            target_e_cm;
    float            target_n_cm;
    float            target_alt_cm;
    float            origin_yaw_deg;

    /* Touchdown & settle timers */
    float            touchdown_hold_s;
    float            settle_hold_s;
    bool             is_settled;
    bool             xy_locked;
    uint8_t          last_cmd_seq;
    uint8_t          preflight_mask;
    float            last_pos_err_cm;
    float            last_roll_cmd;
    float            last_pitch_cmd;
} mf_autopilot_t;

void mf_ctrl_default_config(mf_ctrl_config_t *cfg, bool is_mtf01);
void mf_autopilot_init(mf_autopilot_t *ap, const mf_ctrl_config_t *ctrl_cfg, const mf_ekf_config_t *ekf_cfg);
void mf_autopilot_reset(mf_autopilot_t *ap);

/* Evaluate preflight safety checklist (returns 0 if ready to fly, else MF_PREFLIGHT_* bits). */
uint8_t mf_autopilot_check_preflight(mf_autopilot_t *ap, float roll_deg, float pitch_deg);

/* High-level mission commands */
bool mf_autopilot_cmd_takeoff(mf_autopilot_t *ap, float alt_cm, float roll_deg, float pitch_deg, float yaw_deg);
bool mf_autopilot_cmd_hover_here(mf_autopilot_t *ap);
bool mf_autopilot_cmd_move_enu(mf_autopilot_t *ap, float target_e_cm, float target_n_cm,
                               float target_alt_cm, float max_vel_cms);
bool mf_autopilot_cmd_move_body_rel(mf_autopilot_t *ap, float d_fwd_cm, float d_right_cm,
                                    float d_alt_cm, float max_vel_cms);
bool mf_autopilot_cmd_land(mf_autopilot_t *ap);
void mf_autopilot_cmd_emerg_land(mf_autopilot_t *ap);
bool mf_autopilot_handle_msp_target(mf_autopilot_t *ap, const mf_msp_set_target_t *msg,
                                    float roll_deg, float pitch_deg, float yaw_deg);

/* Main 100 Hz control update (call after feeding any new gyro/RF/flow events to ap->ekf). */
void mf_autopilot_step(mf_autopilot_t *ap, uint32_t now_us, float dt_s,
                       bool armed, float roll_deg, float pitch_deg, float yaw_deg,
                       float acc_e_cmss, float acc_n_cmss, float acc_u_cmss,
                       float acc_body_z_g,
                       mf_ctrl_output_t *out);

/* Populate MSP telemetry structs */
void mf_autopilot_fill_msp_position(const mf_autopilot_t *ap, bool armed, mf_msp_position_t *out);
void mf_autopilot_fill_msp_diag(const mf_autopilot_t *ap, mf_msp_diag_t *out);

#ifdef __cplusplus
}
#endif

#endif /* MELFIELD_CTRL_H */
