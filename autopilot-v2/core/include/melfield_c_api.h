/**
 * @file melfield_c_api.h
 * @brief Flat C ABI for SIL/HIL bindings (Python ctypes, MATLAB, Gazebo) around the exact C11 core.
 */
#ifndef MELFIELD_C_API_H
#define MELFIELD_C_API_H

#include <stdbool.h>
#include <stdint.h>

#if defined(_WIN32) || defined(__CYGWIN__)
#define MF_API __declspec(dllexport)
#else
#define MF_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float pos_e_cm;
    float pos_n_cm;
    float agl_cm;
    float vel_e_cms;
    float vel_n_cms;
    float vel_u_cms;
    float bias_e_cmss;
    float bias_n_cmss;
    float bias_u_cmss;
    float ref_e_cm;
    float ref_n_cm;
    float ref_z_cm;
    float hover_u_adapt;
    float pos_err_cm;
    int32_t phase;
    int32_t valid_xy;
    int32_t valid_z;
    int32_t is_settled;
    int32_t flow_reject_cnt;
    int32_t preflight_mask;
} mf_api_telemetry_t;

typedef struct {
    float throttle_u;
    float roll_cmd_deg;
    float pitch_cmd_deg;
    float yaw_rate_dps;
    int32_t angle_mode;
    int32_t reset_inner_i;
    int32_t request_disarm;
} mf_api_output_t;

MF_API void* mf_api_create(int is_mtf01, float hover_u_init, float flow_scale);
MF_API void  mf_api_destroy(void* handle);
MF_API void  mf_api_reset(void* handle);
MF_API void  mf_api_gyro(void* handle, float roll_dps, float pitch_dps, float dt_s);
MF_API void  mf_api_rf(void* handle, uint32_t now_us, int32_t dist_mm, float roll_deg, float pitch_deg, int capture_zero);
MF_API void  mf_api_flow(void* handle, uint32_t now_us, int32_t mx, int32_t my, uint8_t qual_255,
                         float roll_deg, float pitch_deg, float yaw_deg);
MF_API int   mf_api_takeoff(void* handle, float alt_cm, float roll_deg, float pitch_deg, float yaw_deg);
MF_API int   mf_api_hover(void* handle);
MF_API int   mf_api_move_rel(void* handle, float d_fwd_cm, float d_right_cm, float d_alt_cm, float vmax_cms);
MF_API int   mf_api_move_enu(void* handle, float target_e_cm, float target_n_cm, float target_alt_cm, float vmax_cms);
MF_API int   mf_api_land(void* handle);
MF_API void  mf_api_emerg_land(void* handle);
MF_API void  mf_api_step(void* handle, uint32_t now_us, float dt_s, int armed,
                         float roll_deg, float pitch_deg, float yaw_deg,
                         float acc_e_cmss, float acc_n_cmss, float acc_u_cmss,
                         float acc_body_z_g,
                         mf_api_output_t* out);
MF_API void  mf_api_get_telemetry(void* handle, mf_api_telemetry_t* tel);

#ifdef __cplusplus
}
#endif

#endif /* MELFIELD_C_API_H */
