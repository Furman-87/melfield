/**
 * @file melfield_ekf.c
 * @brief Implementation of Event-Driven Gyro-Integrated Optical Flow + 3-State ENU EKF.
 */
#include "melfield_ekf.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define DEG2RAD(d) ((d) * (float)(M_PI / 180.0))
#define MEAS_TIMEOUT_US 1500000U

static float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* Wrap-safe freshness check: tolerates sensor timestamp slightly ahead of scheduler
 * currentTimeUs snapshot (common in ISR/DMA UART drivers), without unsigned underflow. */
static bool ts_is_recent(uint32_t now_us, uint32_t ts_us, uint32_t max_age_us) {
    if (ts_us == 0U) return false;
    const int32_t age_us = (int32_t)(now_us - ts_us);
    return (age_us >= -200000) && (age_us <= (int32_t)max_age_us);
}

static float median5(const float *buf, uint8_t n) {
    float tmp[5];
    if (n == 0) return 0.0f;
    if (n > 5) n = 5;
    for (uint8_t i = 0; i < n; ++i) tmp[i] = buf[i];
    for (uint8_t i = 1; i < n; ++i) {
        float key = tmp[i];
        int j = (int)i - 1;
        while (j >= 0 && tmp[j] > key) {
            tmp[j + 1] = tmp[j];
            --j;
        }
        tmp[j + 1] = key;
    }
    return tmp[n / 2U];
}

static void kf3_init(mf_kf3_t *kf, float p0, float v0, float b0,
                     float var_p, float var_v, float var_b,
                     float q_acc, float q_bias, float max_bias) {
    memset(kf, 0, sizeof(*kf));
    kf->x[0] = p0;
    kf->x[1] = v0;
    kf->x[2] = b0;
    kf->P[0][0] = var_p;
    kf->P[1][1] = var_v;
    kf->P[2][2] = var_b;
    kf->q_acc = q_acc;
    kf->q_bias = q_bias;
    kf->max_bias = max_bias;
}

static void kf3_predict(mf_kf3_t *kf, float dt, float acc_meas) {
    const float dt2 = dt * dt;
    const float hdt2 = 0.5f * dt2;
    const float a_corr = acc_meas - kf->x[2];

    /* State propagation */
    kf->x[0] += kf->x[1] * dt + hdt2 * a_corr;
    kf->x[1] += dt * a_corr;
    /* x[2] (bias) is constant in prediction */

    /* F = [[1, dt, -0.5*dt^2], [0, 1, -dt], [0, 0, 1]] */
    const float F[3][3] = {
        { 1.0f, dt,   -hdt2 },
        { 0.0f, 1.0f, -dt   },
        { 0.0f, 0.0f,  1.0f },
    };

    /* FP = F * P */
    float FP[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            FP[i][j] = F[i][0] * kf->P[0][j] + F[i][1] * kf->P[1][j] + F[i][2] * kf->P[2][j];
        }
    }

    /* P_new = FP * F^T + Q */
    float Pn[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            Pn[i][j] = FP[i][0] * F[j][0] + FP[i][1] * F[j][1] + FP[i][2] * F[j][2];
        }
    }

    const float qa = kf->q_acc;
    const float qb = kf->q_bias;
    Pn[0][0] += 0.25f * dt2 * dt2 * qa;
    Pn[0][1] += 0.5f * dt2 * dt * qa;
    Pn[1][0] += 0.5f * dt2 * dt * qa;
    Pn[1][1] += dt2 * qa;
    Pn[2][2] += dt * qb;

    /* Enforce exact symmetry */
    for (int i = 0; i < 3; ++i) {
        for (int j = i; j < 3; ++j) {
            float sym = 0.5f * (Pn[i][j] + Pn[j][i]);
            kf->P[i][j] = sym;
            kf->P[j][i] = sym;
        }
    }
}

/* Scalar Joseph-form update for H = e_idx (idx = 0 for position, idx = 1 for velocity).
 * Returns true if update was accepted (passed Mahalanobis gate). */
static bool kf3_update_scalar(mf_kf3_t *kf, int idx, float z, float R,
                              float gate_sigma2, bool update_bias) {
    const float y = z - kf->x[idx];
    const float S = kf->P[idx][idx] + R;
    if (S < 1e-6f) return false;

    if (gate_sigma2 > 0.0f && (y * y) > gate_sigma2 * S) {
        return false;
    }

    const float invS = 1.0f / S;
    float K[3];
    K[0] = kf->P[0][idx] * invS;
    if (idx == 1) {
        /* Velocity-only updates (optical flow without GPS) have unobservable absolute position;
         * bound K[0] to the physical half-window (~0.05 s) so a single flow innovation can NEVER
         * teleport position by 15-20 cm in one frame! */
        K[0] = clampf(K[0], 0.0f, 0.06f);
    }
    K[1] = kf->P[1][idx] * invS;
    K[2] = update_bias ? (kf->P[2][idx] * invS) : 0.0f;

    kf->x[0] += K[0] * y;
    kf->x[1] += K[1] * y;
    kf->x[2] = clampf(kf->x[2] + K[2] * y, -kf->max_bias, kf->max_bias);

    /* Joseph form: P = (I - K H) P (I - K H)^T + K R K^T */
    float A[3][3] = {
        { 1.0f, 0.0f, 0.0f },
        { 0.0f, 1.0f, 0.0f },
        { 0.0f, 0.0f, 1.0f },
    };
    A[0][idx] -= K[0];
    A[1][idx] -= K[1];
    A[2][idx] -= K[2];

    float AP[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            AP[i][j] = A[i][0] * kf->P[0][j] + A[i][1] * kf->P[1][j] + A[i][2] * kf->P[2][j];
        }
    }
    float Pn[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            Pn[i][j] = AP[i][0] * A[j][0] + AP[i][1] * A[j][1] + AP[i][2] * A[j][2]
                     + K[i] * R * K[j];
        }
    }
    for (int i = 0; i < 3; ++i) {
        for (int j = i; j < 3; ++j) {
            float sym = 0.5f * (Pn[i][j] + Pn[j][i]);
            kf->P[i][j] = sym;
            kf->P[j][i] = sym;
        }
    }
    return true;
}

void mf_ekf_default_config(mf_ekf_config_t *cfg, bool is_mtf01) {
    memset(cfg, 0, sizeof(*cfg));
    cfg->flow_scale        = is_mtf01 ? 200.0f : 440.0f;
    cfg->flow_rot_deg      = 0.0f;
    cfg->flow_flip_x       = false;
    cfg->flow_min_quality  = 25U;
    cfg->flow_max_gyro_dps = 180.0f;
    cfg->flow_min_alt_cm   = 8.0f;
    cfg->flow_max_alt_cm   = is_mtf01 ? 800.0f : 120.0f;

    cfg->q_acc_xy          = 3000.0f;
    cfg->q_bias_xy         = 25.0f;
    cfg->r_flow_base       = is_mtf01 ? 120.0f : 55.0f;
    cfg->q_acc_z           = 4000.0f;
    cfg->q_bias_z          = 30.0f;
    cfg->r_rf_alt          = 4.0f;
    cfg->max_bias_cmss     = 150.0f;
    cfg->innov_gate_sigma2 = 16.0f; /* 4-sigma outlier rejection */
}

void mf_ekf_init(mf_ekf_t *ekf, const mf_ekf_config_t *cfg) {
    memset(ekf, 0, sizeof(*ekf));
    if (cfg) {
        ekf->cfg = *cfg;
    } else {
        mf_ekf_default_config(&ekf->cfg, false);
    }
    ekf->cos_rot = cosf(DEG2RAD(ekf->cfg.flow_rot_deg));
    ekf->sin_rot = sinf(DEG2RAD(ekf->cfg.flow_rot_deg));
    ekf->rf_raw_cm = -1.0f;
    ekf->on_ground = true;
    mf_ekf_reset_all(ekf);
}

void mf_ekf_reset_xy(mf_ekf_t *ekf) {
    kf3_init(&ekf->kf_e, 0.0f, 0.0f, 0.0f,
             100.0f, 400.0f, 400.0f,
             ekf->cfg.q_acc_xy, ekf->cfg.q_bias_xy, ekf->cfg.max_bias_cmss);
    kf3_init(&ekf->kf_n, 0.0f, 0.0f, 0.0f,
             100.0f, 400.0f, 400.0f,
             ekf->cfg.q_acc_xy, ekf->cfg.q_bias_xy, ekf->cfg.max_bias_cmss);
    ekf->gyro_int_roll_rad = 0.0f;
    ekf->gyro_int_pitch_rad = 0.0f;
    ekf->gyro_int_dt_s = 0.0f;
    ekf->flow_acc_mom_e = 0.0f;
    ekf->flow_acc_mom_n = 0.0f;
    ekf->flow_acc_dt_s = 0.0f;
    ekf->consec_flow_reject = 0U;
    ekf->last_flow_ve_cms = 0.0f;
    ekf->last_flow_vn_cms = 0.0f;
}

void mf_ekf_reset_all(mf_ekf_t *ekf) {
    mf_ekf_reset_xy(ekf);
    kf3_init(&ekf->kf_u, 0.0f, 0.0f, 0.0f,
             25.0f, 100.0f, 400.0f,
             ekf->cfg.q_acc_z, ekf->cfg.q_bias_z, ekf->cfg.max_bias_cmss);
    ekf->valid_xy = false;
    ekf->valid_z = false;
}

void mf_ekf_accumulate_gyro(mf_ekf_t *ekf, float roll_dps, float pitch_dps, float dt_s) {
    if (dt_s <= 0.0f || dt_s > 0.1f) return;
    ekf->gyro_int_roll_rad  += DEG2RAD(roll_dps) * dt_s;
    ekf->gyro_int_pitch_rad += DEG2RAD(pitch_dps) * dt_s;
    ekf->gyro_int_dt_s      += dt_s;
}

void mf_ekf_predict(mf_ekf_t *ekf, uint32_t now_us, float dt_s,
                    float acc_e_cmss, float acc_n_cmss, float acc_u_cmss,
                    bool on_ground) {
    if (dt_s <= 0.0f || dt_s > 0.1f) return;
    ekf->on_ground = on_ground;

    if (on_ground) {
        /* Keep XY anchored at (0,0) with zero velocity while on legs so floor
         * vibration and leg tilt NEVER corrupt position or learn floor tilt as bias! */
        ekf->kf_e.x[0] = 0.0f;
        ekf->kf_e.x[1] = 0.0f;
        ekf->kf_e.x[2] = 0.0f;
        ekf->kf_n.x[0] = 0.0f;
        ekf->kf_n.x[1] = 0.0f;
        ekf->kf_n.x[2] = 0.0f;
        ekf->flow_acc_mom_e = 0.0f;
        ekf->flow_acc_mom_n = 0.0f;
        ekf->flow_acc_dt_s = 0.0f;
        /* Keep vertical bias zeroed and velocity damped on ground so tilted/upside-down
         * disarmed states never integrate runaway altitude. */
        ekf->kf_u.x[2] = 0.0f;
        ekf->kf_u.x[1] *= 0.85f;
        kf3_predict(&ekf->kf_u, dt_s, 0.0f);
        if (ekf->kf_u.x[0] < 0.0f) {
            ekf->kf_u.x[0] = 0.0f;
            if (ekf->kf_u.x[1] < 0.0f) ekf->kf_u.x[1] = 0.0f;
        }
    } else {
        /* Sanity-clamp earth-frame linear accelerations to prevent vibration bursts from
         * corrupting EKF prediction between 10 Hz optical flow frames. */
        const float ae_c = clampf(acc_e_cmss, -350.0f, 350.0f);
        const float an_c = clampf(acc_n_cmss, -350.0f, 350.0f);
        const float au_c = clampf(acc_u_cmss, -350.0f, 350.0f);

        /* Accumulate time-weighted acceleration moment over current optical flow window:
         * exact integration by parts gives v(t) - v_avg = (1/dt) * int_0^dt tau * a(tau) dtau,
         * removing the 50 ms half-window phase lag of 10 Hz integrating PMW3901 packets! */
        const float t_mid = ekf->flow_acc_dt_s + 0.5f * dt_s;
        ekf->flow_acc_mom_e += t_mid * (ae_c - ekf->kf_e.x[2]) * dt_s;
        ekf->flow_acc_mom_n += t_mid * (an_c - ekf->kf_n.x[2]) * dt_s;
        ekf->flow_acc_dt_s  += dt_s;
        if (ekf->flow_acc_dt_s > 0.30f) {
            /* Guard against unbounded growth during flow blackouts */
            ekf->flow_acc_mom_e = 0.0f;
            ekf->flow_acc_mom_n = 0.0f;
            ekf->flow_acc_dt_s = 0.0f;
        }

        kf3_predict(&ekf->kf_e, dt_s, ae_c);
        kf3_predict(&ekf->kf_n, dt_s, an_c);
        kf3_predict(&ekf->kf_u, dt_s, au_c);
        if (ekf->kf_u.x[0] < -5.0f) {
            ekf->kf_u.x[0] = -5.0f;
        }
    }

    /* Update health & validity flags */
    ekf->rf_healthy   = ts_is_recent(now_us, ekf->last_rf_ts_us, 500000U) &&
                        (ekf->rf_raw_cm >= ekf->cfg.flow_min_alt_cm) &&
                        (ekf->rf_raw_cm <= ekf->cfg.flow_max_alt_cm);

    ekf->flow_healthy = ts_is_recent(now_us, ekf->last_good_flow_ts_us, 500000U);

    ekf->valid_z  = ts_is_recent(now_us, ekf->last_z_meas_us, MEAS_TIMEOUT_US);
    ekf->valid_xy = (ekf->on_ground && ekf->flow_healthy && ekf->rf_healthy) ||
                    ts_is_recent(now_us, ekf->last_xy_meas_us, MEAS_TIMEOUT_US);

    const float vel_var = 0.5f * (ekf->kf_e.P[1][1] + ekf->kf_n.P[1][1]);
    ekf->trust_xy = ekf->valid_xy ? (1.0f / (1.0f + vel_var / 400.0f)) : 0.0f;
}

void mf_ekf_on_rangefinder(mf_ekf_t *ekf, uint32_t now_us, int32_t distance_mm,
                           float roll_deg, float pitch_deg, bool capture_ground_zero) {
    if (distance_mm < 0) {
        ekf->rf_raw_cm = -1.0f;
        return;
    }

    const float raw_cm = (float)distance_mm * 0.1f;
    if (raw_cm < 2.0f || raw_cm > ekf->cfg.flow_max_alt_cm * 1.1f) {
        ekf->rf_raw_cm = -1.0f;
        return;
    }

    /* 5-sample median filter to kill single-frame ToF spikes */
    ekf->rf_median_buf[ekf->rf_median_idx] = raw_cm;
    ekf->rf_median_idx = (uint8_t)((ekf->rf_median_idx + 1U) % 5U);
    if (ekf->rf_median_cnt < 5U) ekf->rf_median_cnt++;
    const float med_cm = median5(ekf->rf_median_buf, ekf->rf_median_cnt);

    /* Tilt projection to vertical height above floor */
    const float cos_tilt = cosf(DEG2RAD(roll_deg)) * cosf(DEG2RAD(pitch_deg));
    if (cos_tilt < 0.70f) {
        /* Beyond ~45 deg tilt, rangefinder slant beam is unreliable */
        return;
    }
    const float vert_cm = med_cm * cos_tilt;
    const uint32_t ts = (now_us == 0U) ? 1U : now_us;
    ekf->rf_raw_cm = vert_cm;
    ekf->last_rf_ts_us = ts;

    if (!ekf->rf_ground_locked) {
        ekf->rf_ground_cm = vert_cm;
        ekf->rf_ground_locked = true;
    } else if (capture_ground_zero) {
        /* Smoothly track resting floor offset while idle/disarmed */
        ekf->rf_ground_cm += 0.15f * (vert_cm - ekf->rf_ground_cm);
    }

    const float agl_cm = vert_cm - ekf->rf_ground_cm;
    /* Update vertical 3-state EKF ONCE per rangefinder packet */
    const bool accepted = kf3_update_scalar(&ekf->kf_u, 0, agl_cm, ekf->cfg.r_rf_alt,
                                            ekf->cfg.innov_gate_sigma2, !ekf->on_ground);
    if (!accepted) {
        /* If large legitimate step (e.g. step over curb), re-fuse with inflated R */
        kf3_update_scalar(&ekf->kf_u, 0, agl_cm, ekf->cfg.r_rf_alt * 9.0f, 0.0f, false);
    }
    ekf->last_z_meas_us = ts;
}

void mf_ekf_on_opticalflow(mf_ekf_t *ekf, uint32_t now_us,
                           int32_t motion_x, int32_t motion_y, uint8_t quality_255,
                           float roll_deg, float pitch_deg, float yaw_deg) {
    /* Capture exact window-averaged gyro & accel moment over [last_flow_ts_us, now_us] BEFORE resetting */
    const float g_int_r = ekf->gyro_int_roll_rad;
    const float g_int_p = ekf->gyro_int_pitch_rad;
    const float g_int_dt = ekf->gyro_int_dt_s;
    const float acc_mom_e = ekf->flow_acc_mom_e;
    const float acc_mom_n = ekf->flow_acc_mom_n;
    const float acc_dt = ekf->flow_acc_dt_s;
    ekf->gyro_int_roll_rad = 0.0f;
    ekf->gyro_int_pitch_rad = 0.0f;
    ekf->gyro_int_dt_s = 0.0f;
    ekf->flow_acc_mom_e = 0.0f;
    ekf->flow_acc_mom_n = 0.0f;
    ekf->flow_acc_dt_s = 0.0f;

    const uint32_t ts = (now_us == 0U) ? 1U : now_us;
    const uint32_t prev_ts = ekf->last_flow_ts_us;
    ekf->last_flow_ts_us = ts;
    ekf->flow_quality = (uint8_t)((uint32_t)quality_255 * 100U / 255U);
    if (ekf->flow_quality >= ekf->cfg.flow_min_quality) {
        ekf->last_good_flow_ts_us = ts;
    }

    if (prev_ts == 0U) {
        return; /* Need two packets to establish dt */
    }
    const uint32_t dt_us = (uint32_t)(ts - prev_ts);
    if (dt_us < 3000U || dt_us > 250000U) {
        return; /* Invalid or stale interval */
    }
    ekf->flow_dt_us = dt_us;
    const float dt_s = (float)dt_us * 1e-6f;

    if (ekf->flow_quality < ekf->cfg.flow_min_quality) {
        return;
    }
    if (ekf->rf_raw_cm < ekf->cfg.flow_min_alt_cm || ekf->rf_raw_cm > ekf->cfg.flow_max_alt_cm) {
        return;
    }
    if (ekf->on_ground) {
        /* Sensor is healthy on the ground, keep last_xy_meas_us fresh but don't fuse */
        ekf->last_xy_meas_us = ts;
        return;
    }

    /* 1. Convert raw counts to sensor-frame angular rate (rad/s) */
    const float inv_scale_dt = 1.0f / (ekf->cfg.flow_scale * dt_s);
    const float raw_sx = (float)motion_x * inv_scale_dt;
    const float raw_sy = (float)motion_y * inv_scale_dt;

    /* 2. Rotate raw flow from sensor frame -> body frame (Left+, Fwd+) */
    const float flip = ekf->cfg.flow_flip_x ? -1.0f : 1.0f;
    const float body_fx = flip * (raw_sx * ekf->cos_rot - raw_sy * ekf->sin_rot);
    const float body_fy = raw_sx * ekf->sin_rot + raw_sy * ekf->cos_rot;

    /* 3. Compute exact window-averaged body gyro rates (rad/s) over the SAME dt interval */
    float omega_x_rad = 0.0f;
    float omega_y_rad = 0.0f;
    if (g_int_dt > 0.002f) {
        omega_x_rad =  g_int_r / g_int_dt;  /* +roll rate (right wing down) */
        omega_y_rad = -g_int_p / g_int_dt;  /* -pitch rate (optical flow Y increases when nose pitches up) */
    }

    const float max_gyro_rad = DEG2RAD(ekf->cfg.flow_max_gyro_dps);
    if (fabsf(omega_x_rad) > max_gyro_rad || fabsf(omega_y_rad) > max_gyro_rad) {
        ekf->flow_reject_cnt++;
        return;
    }

    /* 4. Exact gyro de-rotation (ZERO 600 ms stale ring buffer!) */
    const float derot_x = body_fx - omega_x_rad; /* Left-positive translational flow rad/s */
    const float derot_y = body_fy - omega_y_rad; /* Fwd-positive translational flow rad/s */

    if (fabsf(derot_x) > 8.0f || fabsf(derot_y) > 8.0f) {
        ekf->flow_reject_cnt++;
        return;
    }

    /* 5. Scale by actual optical height from lens to floor (NOT ground-subtracted AGL!) */
    const float z_opt_cm = ekf->rf_raw_cm;
    const float cos_r = cosf(DEG2RAD(roll_deg));
    const float cos_p = cosf(DEG2RAD(pitch_deg));
    const float v_left_cms = derot_x * z_opt_cm * cos_r;
    const float v_fwd_cms  = derot_y * z_opt_cm * cos_p;

    /* 6. Rotate Body (Fwd, Left) -> Earth ENU (East, North) with CW yaw from North */
    const float yaw_rad = DEG2RAD(yaw_deg);
    const float cy = cosf(yaw_rad);
    const float sy = sinf(yaw_rad);
    float vel_e_meas = v_fwd_cms * sy - v_left_cms * cy;
    float vel_n_meas = v_fwd_cms * cy + v_left_cms * sy;

    /* 6b. Exact midpoint-to-now acceleration shift for integrating optical flow packets */
    if (acc_dt > 0.015f && fabsf(acc_dt - dt_s) < 0.035f) {
        vel_e_meas += clampf(acc_mom_e / acc_dt, -40.0f, 40.0f);
        vel_n_meas += clampf(acc_mom_n / acc_dt, -40.0f, 40.0f);
    }

    ekf->last_flow_ve_cms = vel_e_meas;
    ekf->last_flow_vn_cms = vel_n_meas;

    /* 7. Adaptive measurement variance R: scales with quality and altitude^2 */
    const float q_span = (float)(100U - ekf->cfg.flow_min_quality);
    const float q_norm = clampf((float)(ekf->flow_quality - ekf->cfg.flow_min_quality) / (q_span > 1.0f ? q_span : 1.0f), 0.15f, 1.0f);
    const float h_ratio = clampf(z_opt_cm / 50.0f, 0.5f, 4.0f);
    const float r_flow = (ekf->cfg.r_flow_base / q_norm) * (0.5f + 0.5f * h_ratio * h_ratio);

    /* 8. Event-driven 3-state EKF velocity update (runs ONCE per packet!) */
    const float gate = (ekf->consec_flow_reject >= 4U) ? 0.0f : ekf->cfg.innov_gate_sigma2;
    const float r_use = (ekf->consec_flow_reject >= 4U) ? (r_flow * 4.0f) : r_flow;

    const bool ok_e = kf3_update_scalar(&ekf->kf_e, 1, vel_e_meas, r_use, gate, true);
    const bool ok_n = kf3_update_scalar(&ekf->kf_n, 1, vel_n_meas, r_use, gate, true);

    if (ok_e && ok_n) {
        ekf->consec_flow_reject = 0U;
        ekf->last_xy_meas_us = ts;
    } else {
        ekf->flow_reject_cnt++;
        if (ekf->consec_flow_reject < 255U) ekf->consec_flow_reject++;
    }
}

float mf_ekf_pos_e(const mf_ekf_t *ekf)  { return ekf->kf_e.x[0]; }
float mf_ekf_pos_n(const mf_ekf_t *ekf)  { return ekf->kf_n.x[0]; }
float mf_ekf_agl_cm(const mf_ekf_t *ekf) { return ekf->kf_u.x[0]; }
float mf_ekf_vel_e(const mf_ekf_t *ekf)  { return ekf->kf_e.x[1]; }
float mf_ekf_vel_n(const mf_ekf_t *ekf)  { return ekf->kf_n.x[1]; }
float mf_ekf_vel_u(const mf_ekf_t *ekf)  { return ekf->kf_u.x[1]; }
