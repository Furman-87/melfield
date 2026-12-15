/**
 * @file melfield_c_api.c
 * @brief Flat C ABI implementation for SIL/HIL bindings.
 */
#include "melfield_c_api.h"
#include "melfield_ctrl.h"

#include <stdlib.h>

MF_API void* mf_api_create(int is_mtf01, float hover_u_init, float flow_scale) {
    mf_autopilot_t *ap = (mf_autopilot_t *)calloc(1, sizeof(mf_autopilot_t));
    if (!ap) return NULL;
    mf_ctrl_config_t ccfg;
    mf_ekf_config_t ecfg;
    mf_ctrl_default_config(&ccfg, is_mtf01 != 0);
    mf_ekf_default_config(&ecfg, is_mtf01 != 0);
    if (hover_u_init > 0.1f && hover_u_init < 0.8f) {
        ccfg.hover_u_init = hover_u_init;
    }
    if (flow_scale > 10.0f) {
        ecfg.flow_scale = flow_scale;
    }
    mf_autopilot_init(ap, &ccfg, &ecfg);
    return ap;
}

MF_API void mf_api_destroy(void* handle) {
    free(handle);
}

MF_API void mf_api_reset(void* handle) {
    if (handle) mf_autopilot_reset((mf_autopilot_t *)handle);
}

MF_API void mf_api_gyro(void* handle, float roll_dps, float pitch_dps, float dt_s) {
    if (!handle) return;
    mf_autopilot_t *ap = (mf_autopilot_t *)handle;
    mf_ekf_accumulate_gyro(&ap->ekf, roll_dps, pitch_dps, dt_s);
}

MF_API void mf_api_rf(void* handle, uint32_t now_us, int32_t dist_mm,
                      float roll_deg, float pitch_deg, int capture_zero) {
    if (!handle) return;
    mf_autopilot_t *ap = (mf_autopilot_t *)handle;
    mf_ekf_on_rangefinder(&ap->ekf, now_us, dist_mm, roll_deg, pitch_deg, capture_zero != 0);
}

MF_API void mf_api_flow(void* handle, uint32_t now_us, int32_t mx, int32_t my, uint8_t qual_255,
                        float roll_deg, float pitch_deg, float yaw_deg) {
    if (!handle) return;
    mf_autopilot_t *ap = (mf_autopilot_t *)handle;
    mf_ekf_on_opticalflow(&ap->ekf, now_us, mx, my, qual_255, roll_deg, pitch_deg, yaw_deg);
}

MF_API int mf_api_takeoff(void* handle, float alt_cm, float roll_deg, float pitch_deg, float yaw_deg) {
    if (!handle) return 0;
    return mf_autopilot_cmd_takeoff((mf_autopilot_t *)handle, alt_cm, roll_deg, pitch_deg, yaw_deg) ? 1 : 0;
}

MF_API int mf_api_hover(void* handle) {
    if (!handle) return 0;
    return mf_autopilot_cmd_hover_here((mf_autopilot_t *)handle) ? 1 : 0;
}

MF_API int mf_api_move_rel(void* handle, float d_fwd_cm, float d_right_cm, float d_alt_cm, float vmax_cms) {
    if (!handle) return 0;
    return mf_autopilot_cmd_move_body_rel((mf_autopilot_t *)handle, d_fwd_cm, d_right_cm, d_alt_cm, vmax_cms) ? 1 : 0;
}

MF_API int mf_api_move_enu(void* handle, float target_e_cm, float target_n_cm, float target_alt_cm, float vmax_cms) {
    if (!handle) return 0;
    return mf_autopilot_cmd_move_enu((mf_autopilot_t *)handle, target_e_cm, target_n_cm, target_alt_cm, vmax_cms) ? 1 : 0;
}

MF_API int mf_api_land(void* handle) {
    if (!handle) return 0;
    return mf_autopilot_cmd_land((mf_autopilot_t *)handle) ? 1 : 0;
}

MF_API void mf_api_emerg_land(void* handle) {
    if (handle) mf_autopilot_cmd_emerg_land((mf_autopilot_t *)handle);
}

MF_API void mf_api_step(void* handle, uint32_t now_us, float dt_s, int armed,
                        float roll_deg, float pitch_deg, float yaw_deg,
                        float acc_e_cmss, float acc_n_cmss, float acc_u_cmss,
                        float acc_body_z_g,
                        mf_api_output_t* out) {
    if (!handle || !out) return;
    mf_ctrl_output_t co;
    mf_autopilot_step((mf_autopilot_t *)handle, now_us, dt_s, armed != 0,
                      roll_deg, pitch_deg, yaw_deg,
                      acc_e_cmss, acc_n_cmss, acc_u_cmss, acc_body_z_g, &co);
    out->throttle_u = co.throttle_u;
    out->roll_cmd_deg = co.roll_cmd_deg;
    out->pitch_cmd_deg = co.pitch_cmd_deg;
    out->yaw_rate_dps = co.yaw_rate_dps;
    out->angle_mode = co.angle_mode ? 1 : 0;
    out->reset_inner_i = co.reset_inner_i ? 1 : 0;
    out->request_disarm = co.request_disarm ? 1 : 0;
}

MF_API void mf_api_get_telemetry(void* handle, mf_api_telemetry_t* tel) {
    if (!handle || !tel) return;
    const mf_autopilot_t *ap = (const mf_autopilot_t *)handle;
    tel->pos_e_cm = mf_ekf_pos_e(&ap->ekf);
    tel->pos_n_cm = mf_ekf_pos_n(&ap->ekf);
    tel->agl_cm = mf_ekf_agl_cm(&ap->ekf);
    tel->vel_e_cms = mf_ekf_vel_e(&ap->ekf);
    tel->vel_n_cms = mf_ekf_vel_n(&ap->ekf);
    tel->vel_u_cms = mf_ekf_vel_u(&ap->ekf);
    tel->bias_e_cmss = ap->ekf.kf_e.x[2];
    tel->bias_n_cmss = ap->ekf.kf_n.x[2];
    tel->bias_u_cmss = ap->ekf.kf_u.x[2];
    tel->ref_e_cm = ap->traj.ref_e;
    tel->ref_n_cm = ap->traj.ref_n;
    tel->ref_z_cm = ap->traj.ref_z;
    tel->hover_u_adapt = ap->hover_u_adapt;
    tel->pos_err_cm = ap->last_pos_err_cm;
    tel->phase = (int32_t)ap->phase;
    tel->valid_xy = ap->ekf.valid_xy ? 1 : 0;
    tel->valid_z = ap->ekf.valid_z ? 1 : 0;
    tel->is_settled = ap->is_settled ? 1 : 0;
    tel->flow_reject_cnt = (int32_t)ap->ekf.flow_reject_cnt;
    tel->preflight_mask = (int32_t)ap->preflight_mask;
}
