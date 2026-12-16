/**
 * @file melfield_ctrl.c
 * @brief Implementation of Cascaded Autopilot Controller & Takeoff/Hover/Move/Land State Machine.
 */
#include "melfield_ctrl.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define GRAVITY_CMSS 980.665f
#define DEG2RAD(d)   ((d) * (float)(M_PI / 180.0))
#define RAD2DEG(r)   ((r) * (float)(180.0 / M_PI))

static float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void mf_ctrl_default_config(mf_ctrl_config_t *cfg, bool is_mtf01) {
    memset(cfg, 0, sizeof(*cfg));

    /* Horizontal cascaded gains (calm, high-phase-margin 10" heavy-quad tuning verified
     * against 2026-12-15 live flight data & 10 Hz Matek 3901-L0X lag: zero pendulum swing!) */
    cfg->kp_pos             = 1.05f;
    cfg->max_pos_corr_vel   = 65.0f;
    cfg->kp_vel             = 2.35f;
    cfg->ki_vel             = 0.75f;
    cfg->max_vel_i_cmss     = 160.0f;
    cfg->k_drag_ff          = 0.12f;
    cfg->max_tilt_deg       = 8.0f;
    cfg->land_low_tilt_deg  = 3.5f;

    /* Crisp S-curve trajectory limits */
    cfg->move_vmax_cms      = 40.0f;
    cfg->move_amax_cmss     = 75.0f;
    cfg->move_jmax_cmsss    = 320.0f;

    /* Vertical altitude gains (smooth hover tracking without chasing vibration) */
    cfg->kp_z               = 2.2f;
    cfg->max_vz_corr        = 55.0f;
    cfg->kp_vz              = 3.8f;
    cfg->ki_vz              = 2.6f;
    cfg->max_vz_i_cmss      = 360.0f;
    cfg->climb_vmax_cms     = 45.0f;
    cfg->climb_amax_cmss    = 110.0f;
    cfg->land_fast_cms      = 22.0f;
    cfg->land_slow_cms      = 12.0f;

    /* Propulsion & takeoff/landing parameters (calibrated to 2026-12-15 6S live hover ~1425) */
    cfg->hover_u_init       = 0.425f;
    cfg->thrust_exp         = 1.55f;
    cfg->spool_time_s       = 0.50f;
    cfg->spool_frac         = 0.80f;
    cfg->liftoff_boost_frac = 1.14f;
    cfg->liftoff_agl_cm     = 8.0f;
    cfg->liftoff_timeout_s  = 1.50f;
    cfg->min_alt_cm         = 35.0f;
    cfg->max_alt_cm         = is_mtf01 ? 250.0f : 95.0f;
    cfg->hover_adapt_rate   = 0.15f;

    /* Safety limits */
    cfg->max_preflight_tilt_deg = 8.0f;
    cfg->touch_acc_z_g          = 1.38f;
    cfg->emerg_descent_rate_cms = 30.0f;
}

void mf_autopilot_init(mf_autopilot_t *ap, const mf_ctrl_config_t *ctrl_cfg, const mf_ekf_config_t *ekf_cfg) {
    memset(ap, 0, sizeof(*ap));
    if (ctrl_cfg) {
        ap->cfg = *ctrl_cfg;
    } else {
        mf_ctrl_default_config(&ap->cfg, false);
    }
    mf_ekf_init(&ap->ekf, ekf_cfg);
    ap->hover_u_adapt = ap->cfg.hover_u_init;
    mf_autopilot_reset(ap);
}

void mf_autopilot_reset(mf_autopilot_t *ap) {
    ap->phase = MF_PHASE_IDLE;
    ap->phase_time_s = 0.0f;
    ap->vel_i_e = 0.0f;
    ap->vel_i_n = 0.0f;
    ap->vz_i = 0.0f;
    ap->target_e_cm = 0.0f;
    ap->target_n_cm = 0.0f;
    ap->target_alt_cm = 60.0f;
    ap->touchdown_hold_s = 0.0f;
    ap->settle_hold_s = 0.0f;
    ap->is_settled = false;
    ap->xy_locked = false;
    ap->last_pos_err_cm = 0.0f;
    ap->last_roll_cmd = 0.0f;
    ap->last_pitch_cmd = 0.0f;
    ap->last_cmd_seq = 0U;
    mf_traj_init(&ap->traj, 0.0f, 0.0f, 0.0f);
}

static void enter_phase(mf_autopilot_t *ap, mf_phase_e next) {
    ap->phase = next;
    ap->phase_time_s = 0.0f;
    if (next != MF_PHASE_LAND && next != MF_PHASE_EMERG_LAND) {
        ap->touchdown_hold_s = 0.0f;
    }
    if (next != MF_PHASE_HOVER) {
        ap->settle_hold_s = 0.0f;
        ap->is_settled = false;
    }
}

uint8_t mf_autopilot_check_preflight(mf_autopilot_t *ap, float roll_deg, float pitch_deg) {
    uint8_t mask = 0U;
    if (!ap->ekf.rf_healthy) {
        mask |= MF_PREFLIGHT_NO_RF;
    } else if (ap->ekf.rf_raw_cm < 5.0f || ap->ekf.rf_raw_cm > 60.0f) {
        mask |= MF_PREFLIGHT_RF_OUT_RANGE;
    }
    if (!ap->ekf.flow_healthy) {
        mask |= MF_PREFLIGHT_NO_FLOW;
    }
    if (fabsf(roll_deg) > ap->cfg.max_preflight_tilt_deg ||
        fabsf(pitch_deg) > ap->cfg.max_preflight_tilt_deg) {
        mask |= MF_PREFLIGHT_BAD_TILT;
    }
    if (ap->hover_u_adapt < 0.15f || ap->hover_u_adapt > 0.72f) {
        mask |= MF_PREFLIGHT_BAD_HOVER;
    }
    ap->preflight_mask = mask;
    return mask;
}

bool mf_autopilot_cmd_takeoff(mf_autopilot_t *ap, float alt_cm, float roll_deg, float pitch_deg, float yaw_deg) {
    const float tgt_z = clampf(alt_cm, ap->cfg.min_alt_cm, ap->cfg.max_alt_cm);

    if (ap->phase == MF_PHASE_HOVER || ap->phase == MF_PHASE_MOVE) {
        /* Already airborne: smooth altitude change */
        ap->target_alt_cm = tgt_z;
        mf_traj_set_z_target(&ap->traj, tgt_z, ap->cfg.climb_vmax_cms, ap->cfg.climb_amax_cmss, 400.0f);
        enter_phase(ap, MF_PHASE_CLIMB);
        return true;
    }

    if (ap->phase != MF_PHASE_IDLE) {
        return false;
    }
    if (mf_autopilot_check_preflight(ap, roll_deg, pitch_deg) != 0U) {
        return false;
    }

    ap->target_alt_cm = tgt_z;
    ap->target_e_cm = 0.0f;
    ap->target_n_cm = 0.0f;
    ap->origin_yaw_deg = yaw_deg;
    ap->vel_i_e = 0.0f;
    ap->vel_i_n = 0.0f;
    ap->vz_i = 0.0f;
    ap->xy_locked = false;
    mf_ekf_reset_xy(&ap->ekf);
    mf_traj_init(&ap->traj, 0.0f, 0.0f, 0.0f);
    enter_phase(ap, MF_PHASE_SPOOL);
    return true;
}

bool mf_autopilot_cmd_hover_here(mf_autopilot_t *ap) {
    if (ap->phase == MF_PHASE_IDLE || ap->phase == MF_PHASE_SPOOL || ap->phase == MF_PHASE_TOUCHDOWN) {
        return false;
    }
    ap->target_e_cm = mf_ekf_pos_e(&ap->ekf);
    ap->target_n_cm = mf_ekf_pos_n(&ap->ekf);
    ap->target_alt_cm = clampf(mf_ekf_agl_cm(&ap->ekf), ap->cfg.min_alt_cm, ap->cfg.max_alt_cm);
    mf_traj_snap_xy(&ap->traj, ap->target_e_cm, ap->target_n_cm);
    mf_traj_snap_z(&ap->traj, ap->target_alt_cm);
    enter_phase(ap, MF_PHASE_HOVER);
    return true;
}

bool mf_autopilot_cmd_move_enu(mf_autopilot_t *ap, float target_e_cm, float target_n_cm,
                               float target_alt_cm, float max_vel_cms) {
    const bool climb_near_done = (ap->phase == MF_PHASE_CLIMB) && mf_traj_z_done(&ap->traj, 6.0f);
    if (ap->phase != MF_PHASE_HOVER && ap->phase != MF_PHASE_MOVE && !climb_near_done) {
        return false;
    }
    if (!ap->ekf.valid_xy) {
        return false;
    }
    const float vmax = (max_vel_cms >= 5.0f && max_vel_cms <= 150.0f) ? max_vel_cms : ap->cfg.move_vmax_cms;
    const float tgt_z = clampf(target_alt_cm, ap->cfg.min_alt_cm, ap->cfg.max_alt_cm);

    ap->target_e_cm = target_e_cm;
    ap->target_n_cm = target_n_cm;
    ap->target_alt_cm = tgt_z;

    mf_traj_set_xy_target(&ap->traj, target_e_cm, target_n_cm, vmax,
                          ap->cfg.move_amax_cmss, ap->cfg.move_jmax_cmsss);
    mf_traj_set_z_target(&ap->traj, tgt_z, ap->cfg.climb_vmax_cms, ap->cfg.climb_amax_cmss, 400.0f);
    enter_phase(ap, MF_PHASE_MOVE);
    return true;
}

bool mf_autopilot_cmd_move_body_rel(mf_autopilot_t *ap, float d_fwd_cm, float d_right_cm,
                                    float d_alt_cm, float max_vel_cms) {
    /* Relative to takeoff heading (origin_yaw_deg) and current target position */
    const float yw = DEG2RAD(ap->origin_yaw_deg);
    const float de = d_fwd_cm * sinf(yw) + d_right_cm * cosf(yw);
    const float dn = d_fwd_cm * cosf(yw) - d_right_cm * sinf(yw);
    return mf_autopilot_cmd_move_enu(ap, ap->target_e_cm + de, ap->target_n_cm + dn,
                                     ap->target_alt_cm + d_alt_cm, max_vel_cms);
}

bool mf_autopilot_cmd_land(mf_autopilot_t *ap) {
    if (ap->phase == MF_PHASE_IDLE || ap->phase == MF_PHASE_TOUCHDOWN) {
        return false;
    }
    if (ap->phase == MF_PHASE_SPOOL) {
        enter_phase(ap, MF_PHASE_IDLE);
        return true;
    }
    /* Hold current XY tightly during the entire descent! */
    ap->target_e_cm = mf_ekf_pos_e(&ap->ekf);
    ap->target_n_cm = mf_ekf_pos_n(&ap->ekf);
    mf_traj_snap_xy(&ap->traj, ap->target_e_cm, ap->target_n_cm);
    mf_traj_snap_z(&ap->traj, mf_ekf_agl_cm(&ap->ekf));
    enter_phase(ap, MF_PHASE_LAND);
    return true;
}

void mf_autopilot_cmd_emerg_land(mf_autopilot_t *ap) {
    if (ap->phase == MF_PHASE_IDLE || ap->phase == MF_PHASE_SPOOL) {
        enter_phase(ap, MF_PHASE_IDLE);
        return;
    }
    enter_phase(ap, MF_PHASE_EMERG_LAND);
}

bool mf_autopilot_handle_msp_target(mf_autopilot_t *ap, const mf_msp_set_target_t *msg,
                                    float roll_deg, float pitch_deg, float yaw_deg) {
    if (!msg) return false;
    if (msg->cmd_mode == MF_CMD_EMERG_LAND) {
        mf_autopilot_cmd_emerg_land(ap);
        return true;
    }
    if (msg->seq == ap->last_cmd_seq && msg->cmd_mode != MF_CMD_NONE) {
        return true; /* Deduplicated repeat */
    }
    ap->last_cmd_seq = msg->seq;

    switch ((mf_cmd_mode_e)msg->cmd_mode) {
    case MF_CMD_IDLE:
        mf_autopilot_reset(ap);
        return true;
    case MF_CMD_TAKEOFF:
        return mf_autopilot_cmd_takeoff(ap, (float)msg->target_alt_cm, roll_deg, pitch_deg, yaw_deg);
    case MF_CMD_HOVER_HOLD:
        return mf_autopilot_cmd_hover_here(ap);
    case MF_CMD_MOVE_TO:
        return mf_autopilot_cmd_move_enu(ap, (float)msg->target_e_cm, (float)msg->target_n_cm,
                                         (float)msg->target_alt_cm, (float)msg->max_vel_cms);
    case MF_CMD_LAND:
        return mf_autopilot_cmd_land(ap);
    default:
        return false;
    }
}

/* Cascaded horizontal P-pos -> PI-vel + Accel-FF -> Roll/Pitch tilt (deg) */
static void compute_horizontal_control(mf_autopilot_t *ap, float dt, float yaw_deg,
                                       float max_tilt_deg, float *roll_out, float *pitch_out) {
    if (!ap->ekf.valid_xy) {
        /* Graceful fallback: level craft if optical flow timed out */
        *roll_out = 0.0f;
        *pitch_out = 0.0f;
        return;
    }

    const float pe = mf_ekf_pos_e(&ap->ekf);
    const float pn = mf_ekf_pos_n(&ap->ekf);
    const float ve = mf_ekf_vel_e(&ap->ekf);
    const float vn = mf_ekf_vel_n(&ap->ekf);

    const float err_e = ap->traj.ref_e - pe;
    const float err_n = ap->traj.ref_n - pn;
    ap->last_pos_err_cm = sqrtf((ap->target_e_cm - pe) * (ap->target_e_cm - pe) +
                                (ap->target_n_cm - pn) * (ap->target_n_cm - pn));

    /* Outer P position loop with circular velocity-correction clamp */
    float vc_e = err_e * ap->cfg.kp_pos;
    float vc_n = err_n * ap->cfg.kp_pos;
    const float vc_mag = sqrtf(vc_e * vc_e + vc_n * vc_n);
    if (vc_mag > ap->cfg.max_pos_corr_vel && vc_mag > 1e-3f) {
        const float sc = ap->cfg.max_pos_corr_vel / vc_mag;
        vc_e *= sc;
        vc_n *= sc;
    }

    const float vcmd_e = ap->traj.vref_e + vc_e;
    const float vcmd_n = ap->traj.vref_n + vc_n;
    const float verr_e = vcmd_e - ve;
    const float verr_n = vcmd_n - vn;

    /* Desired ENU acceleration: trajectory FF + velocity P + velocity I + linear drag FF */
    const float ae_unsat = ap->traj.aref_e + verr_e * ap->cfg.kp_vel + ap->vel_i_e + vcmd_e * ap->cfg.k_drag_ff;
    const float an_unsat = ap->traj.aref_n + verr_n * ap->cfg.kp_vel + ap->vel_i_n + vcmd_n * ap->cfg.k_drag_ff;

    /* Rotate ENU acceleration -> Body (Fwd, Right) frame with CW yaw from North */
    const float yw = DEG2RAD(yaw_deg);
    const float cy = cosf(yw);
    const float sy = sinf(yw);
    const float a_fwd   =  an_unsat * cy + ae_unsat * sy;
    const float a_right =  ae_unsat * cy - an_unsat * sy;

    /* Exact physics tilt mapping: a_horiz = g * tan(angle) */
    float pitch_deg = RAD2DEG(atan2f(a_fwd, GRAVITY_CMSS));
    float roll_deg  = RAD2DEG(atan2f(a_right, GRAVITY_CMSS));

    const float tilt_mag = sqrtf(roll_deg * roll_deg + pitch_deg * pitch_deg);
    const bool saturated = (tilt_mag > max_tilt_deg);
    if (saturated && tilt_mag > 1e-3f) {
        const float sc = max_tilt_deg / tilt_mag;
        roll_deg *= sc;
        pitch_deg *= sc;
    }

    /* Conditional anti-windup on velocity integrator:
     * soften I-accumulation during rapid S-curve acceleration/braking so move transients
     * NEVER wind up the wind-trim integrator and cause arrival overshoot! */
    const float a_ref_mag = sqrtf(ap->traj.aref_e * ap->traj.aref_e + ap->traj.aref_n * ap->traj.aref_n);
    const float ki_eff = (a_ref_mag > 25.0f) ? (ap->cfg.ki_vel * 0.15f) : ap->cfg.ki_vel;

    if (!saturated || (verr_e * ap->vel_i_e < 0.0f)) {
        ap->vel_i_e = clampf(ap->vel_i_e + verr_e * ki_eff * dt,
                             -ap->cfg.max_vel_i_cmss, ap->cfg.max_vel_i_cmss);
    }
    if (!saturated || (verr_n * ap->vel_i_n < 0.0f)) {
        ap->vel_i_n = clampf(ap->vel_i_n + verr_n * ki_eff * dt,
                             -ap->cfg.max_vel_i_cmss, ap->cfg.max_vel_i_cmss);
    }

    *roll_out = roll_deg;
    *pitch_out = pitch_deg;
}

/* Cascaded vertical altitude controller with nonlinear thrust curve & tilt compensation */
static float compute_vertical_control(mf_autopilot_t *ap, float dt,
                                      float z_ref, float vz_ref, float az_ref,
                                      float roll_deg, float pitch_deg, bool allow_hover_adapt) {
    const float z_hat = mf_ekf_agl_cm(&ap->ekf);
    const float vz_hat = mf_ekf_vel_u(&ap->ekf);

    const float vz_corr = clampf((z_ref - z_hat) * ap->cfg.kp_z, -ap->cfg.max_vz_corr, ap->cfg.max_vz_corr);
    const float vz_cmd = vz_ref + vz_corr;
    const float vz_err = vz_cmd - vz_hat;

    const float az_des = az_ref + vz_err * ap->cfg.kp_vz + ap->vz_i;

    /* Map desired vertical acceleration to thrust ratio T / (m*g), with tilt boost */
    const float cos_tilt = fmaxf(0.70f, cosf(DEG2RAD(roll_deg)) * cosf(DEG2RAD(pitch_deg)));
    const float t_ratio = clampf((1.0f + az_des / GRAVITY_CMSS) / cos_tilt, 0.20f, 2.20f);

    /* Invert thrust curve T ~ u^gamma -> u = u_hover * T_ratio^(1/gamma) */
    const float inv_exp = 1.0f / ((ap->cfg.thrust_exp > 0.5f) ? ap->cfg.thrust_exp : 1.55f);
    const float u_unsat = ap->hover_u_adapt * powf(t_ratio, inv_exp);
    const float u_out = clampf(u_unsat, 0.08f, 0.85f);

    /* Conditional anti-windup */
    const bool sat = (u_out != u_unsat);
    if (!sat || (vz_err * ap->vz_i < 0.0f)) {
        ap->vz_i = clampf(ap->vz_i + vz_err * ap->cfg.ki_vz * dt,
                          -ap->cfg.max_vz_i_cmss, ap->cfg.max_vz_i_cmss);
    }

    /* Slowly absorb steady vertical I-term into hover_u_adapt when calmly hovering */
    if (allow_hover_adapt && fabsf(vz_hat) < 12.0f && fabsf(z_ref - z_hat) < 10.0f) {
        const float du = (ap->vz_i / GRAVITY_CMSS) * inv_exp * ap->hover_u_adapt;
        const float step = clampf(du * ap->cfg.hover_adapt_rate * dt, -0.002f, 0.002f);
        ap->hover_u_adapt = clampf(ap->hover_u_adapt + step, 0.20f, 0.70f);
        /* Bleed matching amount out of vz_i to prevent double-counting */
        const float dvz_i = (step / fmaxf(ap->hover_u_adapt, 0.1f)) * ap->cfg.thrust_exp * GRAVITY_CMSS;
        ap->vz_i -= dvz_i;
    }

    return u_out;
}

void mf_autopilot_step(mf_autopilot_t *ap, uint32_t now_us, float dt_s,
                       bool armed, float roll_deg, float pitch_deg, float yaw_deg,
                       float acc_e_cmss, float acc_n_cmss, float acc_u_cmss,
                       float acc_body_z_g,
                       mf_ctrl_output_t *out) {
    memset(out, 0, sizeof(*out));
    if (dt_s <= 0.0f || dt_s > 0.1f) dt_s = 0.01f;

    if (!armed) {
        if (ap->phase != MF_PHASE_IDLE) {
            mf_autopilot_reset(ap);
        }
        mf_ekf_predict(&ap->ekf, now_us, dt_s, acc_e_cmss, acc_n_cmss, acc_u_cmss, true);
        mf_autopilot_check_preflight(ap, roll_deg, pitch_deg);
        return;
    }

    const bool on_ground_phase = (ap->phase == MF_PHASE_IDLE ||
                                  ap->phase == MF_PHASE_SPOOL ||
                                  ap->phase == MF_PHASE_TOUCHDOWN);
    mf_ekf_predict(&ap->ekf, now_us, dt_s, acc_e_cmss, acc_n_cmss, acc_u_cmss, on_ground_phase);
    ap->phase_time_s += dt_s;

    const float agl_cm = mf_ekf_agl_cm(&ap->ekf);
    const float vz_hat = mf_ekf_vel_u(&ap->ekf);

    switch (ap->phase) {
    case MF_PHASE_IDLE:
        mf_autopilot_check_preflight(ap, roll_deg, pitch_deg);
        out->throttle_u = 0.0f;
        out->angle_mode = false; /* ACRO on ground: ZERO I-term windup on tilted legs! */
        out->reset_inner_i = true;
        break;

    case MF_PHASE_SPOOL: {
        /* Anti-windup ground spool: ACRO mode with rate_i zeroed so -2.2 deg leg slope
         * CANNOT push rear motors to 950 or tip the quad forward before liftoff! */
        const float frac = clampf(ap->phase_time_s / fmaxf(ap->cfg.spool_time_s, 0.1f), 0.0f, 1.0f);
        const float u_end = ap->hover_u_adapt * ap->cfg.spool_frac;
        out->throttle_u = 0.05f + (u_end - 0.05f) * frac;
        out->angle_mode = false;
        out->reset_inner_i = true;
        if (ap->phase_time_s >= ap->cfg.spool_time_s) {
            /* Clean liftoff transition: zero XY EKF origin right before leaving legs */
            mf_ekf_reset_xy(&ap->ekf);
            enter_phase(ap, MF_PHASE_LIFTOFF);
        }
        break;
    }

    case MF_PHASE_LIFTOFF: {
        /* Decisive, level liftoff punch out of ground effect (all 4 legs leave floor together!).
         * First tick pulses reset_inner_i so inner rate PID starts completely clean. */
        out->reset_inner_i = (ap->phase_time_s <= 0.025f);
        out->angle_mode = true;
        out->roll_cmd_deg = 0.0f;
        out->pitch_cmd_deg = 0.0f;

        /* Smoothly ramp throttle from spool_frac -> liftoff_boost_frac over 0.22 s */
        const float ramp = clampf(ap->phase_time_s / 0.22f, 0.0f, 1.0f);
        const float u_start = ap->hover_u_adapt * ap->cfg.spool_frac;
        const float u_boost = clampf(ap->hover_u_adapt * ap->cfg.liftoff_boost_frac, 0.25f, 0.80f);
        out->throttle_u = u_start + (u_boost - u_start) * ramp;

        /* Safety: if roll/pitch tips > 16 deg while still on floor -> immediate abort! */
        if (agl_cm < ap->cfg.liftoff_agl_cm && (fabsf(roll_deg) > 16.0f || fabsf(pitch_deg) > 16.0f)) {
            enter_phase(ap, MF_PHASE_TOUCHDOWN);
            out->throttle_u = 0.0f;
            out->angle_mode = false;
            out->request_disarm = true;
            break;
        }

        if (agl_cm >= ap->cfg.liftoff_agl_cm) {
            /* Cleanly airborne! Lock XY hold to liftoff origin (0,0) and begin smooth S-curve climb */
            ap->xy_locked = true;
            ap->target_e_cm = 0.0f;
            ap->target_n_cm = 0.0f;
            mf_traj_init(&ap->traj, 0.0f, 0.0f, agl_cm);
            ap->traj.vert_z.vel = clampf(vz_hat, 0.0f, ap->cfg.climb_vmax_cms);
            mf_traj_set_z_target(&ap->traj, ap->target_alt_cm,
                                 ap->cfg.climb_vmax_cms, ap->cfg.climb_amax_cmss, 400.0f);
            enter_phase(ap, MF_PHASE_CLIMB);
        } else if (ap->phase_time_s > ap->cfg.liftoff_timeout_s) {
            /* Failed to lift off (e.g. battery low or wrong hover_u) -> abort safely */
            enter_phase(ap, MF_PHASE_TOUCHDOWN);
            out->throttle_u = 0.0f;
            out->angle_mode = false;
            out->request_disarm = true;
        }
        break;
    }

    case MF_PHASE_CLIMB:
        mf_traj_step(&ap->traj, dt_s);
        out->angle_mode = true;
        compute_horizontal_control(ap, dt_s, yaw_deg, ap->cfg.max_tilt_deg,
                                   &out->roll_cmd_deg, &out->pitch_cmd_deg);
        out->throttle_u = compute_vertical_control(ap, dt_s,
                                                   ap->traj.ref_z, ap->traj.vref_z, ap->traj.aref_z,
                                                   roll_deg, pitch_deg, mf_traj_z_done(&ap->traj, 8.0f));
        if (mf_traj_z_done(&ap->traj, 3.0f) && fabsf(ap->target_alt_cm - agl_cm) <= 6.0f && fabsf(vz_hat) < 18.0f) {
            enter_phase(ap, MF_PHASE_HOVER);
        } else if (ap->phase_time_s > 6.5f) {
            enter_phase(ap, MF_PHASE_HOVER);
        }
        break;

    case MF_PHASE_HOVER:
        mf_traj_step(&ap->traj, dt_s);
        out->angle_mode = true;
        compute_horizontal_control(ap, dt_s, yaw_deg, ap->cfg.max_tilt_deg,
                                   &out->roll_cmd_deg, &out->pitch_cmd_deg);
        out->throttle_u = compute_vertical_control(ap, dt_s,
                                                   ap->traj.ref_z, ap->traj.vref_z, ap->traj.aref_z,
                                                   roll_deg, pitch_deg, true);
        /* Check precision settle condition for laser-shot readiness (with Schmitt hysteresis
         * so 10 ms IMU vibration spikes never flicker MF_FLAG_SETTLED mid-pulse!) */
        {
            const float spd = sqrtf(mf_ekf_vel_e(&ap->ekf) * mf_ekf_vel_e(&ap->ekf) +
                                    mf_ekf_vel_n(&ap->ekf) * mf_ekf_vel_n(&ap->ekf));
            const float alt_err = fabsf(ap->target_alt_cm - agl_cm);
            const float max_rp  = fmaxf(fabsf(roll_deg), fabsf(pitch_deg));
            const bool sensors_ok = ap->ekf.valid_xy && ap->ekf.valid_z;

            if (!ap->is_settled) {
                const bool enter_ok = sensors_ok &&
                                      (ap->last_pos_err_cm <= 5.0f) &&
                                      (alt_err <= 5.0f) &&
                                      (spd <= 10.0f) &&
                                      (max_rp <= 6.0f);
                if (enter_ok) {
                    ap->settle_hold_s += dt_s;
                    if (ap->settle_hold_s >= 0.25f) ap->is_settled = true;
                } else {
                    ap->settle_hold_s = 0.0f;
                }
            } else {
                const bool hold_ok = sensors_ok &&
                                     (ap->last_pos_err_cm <= 7.0f) &&
                                     (alt_err <= 7.0f) &&
                                     (spd <= 14.0f) &&
                                     (max_rp <= 8.0f);
                if (!hold_ok) {
                    ap->settle_hold_s = 0.0f;
                    ap->is_settled = false;
                }
            }
        }
        break;

    case MF_PHASE_MOVE:
        mf_traj_step(&ap->traj, dt_s);
        out->angle_mode = true;
        compute_horizontal_control(ap, dt_s, yaw_deg, ap->cfg.max_tilt_deg,
                                   &out->roll_cmd_deg, &out->pitch_cmd_deg);
        out->throttle_u = compute_vertical_control(ap, dt_s,
                                                   ap->traj.ref_z, ap->traj.vref_z, ap->traj.aref_z,
                                                   roll_deg, pitch_deg, false);
        if (mf_traj_xy_done(&ap->traj, 1.5f) && mf_traj_z_done(&ap->traj, 2.0f) &&
            ap->last_pos_err_cm <= 5.0f) {
            enter_phase(ap, MF_PHASE_HOVER);
        } else if (ap->phase_time_s > 15.0f) {
            mf_autopilot_cmd_hover_here(ap);
        }
        break;

    case MF_PHASE_LAND: {
        /* Two-stage smooth descent with active XY hold all the way down! */
        const float desc_speed = (agl_cm > 25.0f) ? ap->cfg.land_fast_cms : ap->cfg.land_slow_cms;
        const float next_z_ref = fmaxf(-5.0f, ap->traj.ref_z - desc_speed * dt_s);
        ap->traj.ref_z = ap->traj.vert_z.pos = next_z_ref;
        ap->traj.vref_z = ap->traj.vert_z.vel = -desc_speed;
        ap->traj.aref_z = ap->traj.vert_z.acc = 0.0f;

        out->angle_mode = true;
        /* Below 10 cm AGL, cap tilt gently so an early leg contact cannot flip the quad! */
        const float land_tilt = (agl_cm < 10.0f) ? ap->cfg.land_low_tilt_deg : ap->cfg.max_tilt_deg;
        if (agl_cm < 6.0f) {
            /* Final 6 cm: level attitude cleanly for crisp flat touchdown */
            out->roll_cmd_deg = 0.0f;
            out->pitch_cmd_deg = 0.0f;
        } else {
            compute_horizontal_control(ap, dt_s, yaw_deg, land_tilt,
                                       &out->roll_cmd_deg, &out->pitch_cmd_deg);
        }

        out->throttle_u = compute_vertical_control(ap, dt_s,
                                                   ap->traj.ref_z, ap->traj.vref_z, 0.0f,
                                                   roll_deg, pitch_deg, false);

        /* Fast multi-criteria touchdown detection -> instant disarm! */
        const bool low_still = (agl_cm <= 4.5f && fabsf(vz_hat) < 8.0f &&
                                out->throttle_u < ap->hover_u_adapt * 0.93f);
        const bool very_low  = (agl_cm <= 2.5f && fabsf(vz_hat) < 10.0f);
        const bool impact    = (ap->phase_time_s > 0.35f && agl_cm <= 7.0f &&
                                acc_body_z_g > ap->cfg.touch_acc_z_g);

        if (low_still || very_low) {
            ap->touchdown_hold_s += dt_s;
        } else {
            ap->touchdown_hold_s = 0.0f;
        }

        if (impact || ap->touchdown_hold_s >= 0.12f || ap->phase_time_s > 15.0f) {
            enter_phase(ap, MF_PHASE_TOUCHDOWN);
            out->throttle_u = 0.0f;
            out->roll_cmd_deg = 0.0f;
            out->pitch_cmd_deg = 0.0f;
            out->angle_mode = false;
            out->request_disarm = true;
        }
        break;
    }

    case MF_PHASE_EMERG_LAND: {
        out->angle_mode = true;
        out->roll_cmd_deg = 0.0f;
        out->pitch_cmd_deg = 0.0f;
        if (ap->ekf.rf_healthy) {
            const float desc = ap->cfg.emerg_descent_rate_cms;
            ap->traj.ref_z = fmaxf(-5.0f, agl_cm - desc * dt_s);
            out->throttle_u = compute_vertical_control(ap, dt_s,
                                                       ap->traj.ref_z, -desc, 0.0f,
                                                       roll_deg, pitch_deg, false);
        } else {
            /* Blind open-loop safe descent ramp below hover throttle */
            const float u_ramp = ap->hover_u_adapt * 0.88f - 0.025f * ap->phase_time_s;
            out->throttle_u = clampf(u_ramp, 0.14f, 0.70f);
        }
        /* 2026-12-15: a g-spike high above the floor is not a touchdown - only trust it near the
         * ground (or when the rangefinder is blind and we cannot tell). */
        const bool impact = (ap->phase_time_s > 0.40f && acc_body_z_g > ap->cfg.touch_acc_z_g &&
                             (!ap->ekf.rf_healthy || agl_cm <= 10.0f));
        const bool rf_touch = (ap->ekf.rf_healthy && agl_cm <= 4.0f && fabsf(vz_hat) < 10.0f);
        if (rf_touch) ap->touchdown_hold_s += dt_s; else ap->touchdown_hold_s = 0.0f;
        if (impact || ap->touchdown_hold_s >= 0.12f || ap->phase_time_s > 6.0f) {
            enter_phase(ap, MF_PHASE_TOUCHDOWN);
            out->throttle_u = 0.0f;
            out->angle_mode = false;
            out->request_disarm = true;
        }
        break;
    }

    case MF_PHASE_TOUCHDOWN:
        out->throttle_u = 0.0f;
        out->angle_mode = false;
        out->reset_inner_i = true;
        out->request_disarm = true;
        break;
    }

    ap->last_roll_cmd = out->roll_cmd_deg;
    ap->last_pitch_cmd = out->pitch_cmd_deg;
}

static int16_t clamp_i16(float v) {
    if (v > 32000.0f) return 32000;
    if (v < -32000.0f) return -32000;
    return (int16_t)lrintf(v);
}

void mf_autopilot_fill_msp_position(const mf_autopilot_t *ap, bool armed, mf_msp_position_t *out) {
    memset(out, 0, sizeof(*out));
    out->pos_n_cm = clamp_i16(mf_ekf_pos_n(&ap->ekf));
    out->pos_e_cm = clamp_i16(mf_ekf_pos_e(&ap->ekf));
    out->vel_n_cms = clamp_i16(mf_ekf_vel_n(&ap->ekf));
    out->vel_e_cms = clamp_i16(mf_ekf_vel_e(&ap->ekf));

    uint8_t flags = 0U;
    if (ap->ekf.valid_xy) flags |= MF_FLAG_VALID_XY;
    if (armed)            flags |= MF_FLAG_ARMED;
    if (ap->xy_locked)    flags |= MF_FLAG_POS_HOLD_ACTIVE;
    if (ap->ekf.valid_z)  flags |= MF_FLAG_VALID_Z;
    if (ap->ekf.on_ground) flags |= MF_FLAG_ON_GROUND;
    if (ap->is_settled)   flags |= MF_FLAG_SETTLED;
    if (ap->ekf.flow_healthy) flags |= MF_FLAG_FLOW_HEALTHY;
    if (ap->ekf.rf_healthy)   flags |= MF_FLAG_RF_HEALTHY;
    out->flags = flags;

    out->trust_xy_pct = (uint8_t)clampf(ap->ekf.trust_xy * 100.0f, 0.0f, 100.0f);
    out->agl_cm = clamp_i16(mf_ekf_agl_cm(&ap->ekf));
    out->vel_u_cms = clamp_i16(mf_ekf_vel_u(&ap->ekf));
    out->ap_phase = (uint8_t)ap->phase;
    out->flow_quality = ap->ekf.flow_quality;
    out->hover_thr_pwm = (uint16_t)lrintf(1050.0f + 950.0f * clampf(ap->hover_u_adapt, 0.0f, 1.0f));
}

void mf_autopilot_fill_msp_diag(const mf_autopilot_t *ap, mf_msp_diag_t *out) {
    memset(out, 0, sizeof(*out));
    out->acc_bias_n_cmss = clamp_i16(ap->ekf.kf_n.x[2]);
    out->acc_bias_e_cmss = clamp_i16(ap->ekf.kf_e.x[2]);
    out->acc_bias_u_cmss = clamp_i16(ap->ekf.kf_u.x[2]);
    out->rf_raw_cm = (ap->ekf.rf_raw_cm >= 0.0f) ? clamp_i16(ap->ekf.rf_raw_cm) : -1;
    out->flow_dt_ms = (uint16_t)clampf((float)ap->ekf.flow_dt_us * 0.001f, 0.0f, 65000.0f);
    out->flow_reject_cnt = ap->ekf.flow_reject_cnt;
    out->pos_err_cm = clamp_i16(ap->last_pos_err_cm);
    out->preflight_mask = ap->preflight_mask;
}
