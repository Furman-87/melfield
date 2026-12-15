/**
 * @file melfield_traj.h
 * @brief Smooth acceleration- and jerk-limited 3D point-to-point trajectory generator.
 *
 * Generates C^2-continuous (p_ref, v_ref, a_ref) setpoints along straight 2D horizontal
 * segments and independent vertical profiles, providing exact velocity & acceleration
 * feedforward for crisp, dead-stop maneuvers with zero overshoot.
 */
#ifndef MELFIELD_TRAJ_H
#define MELFIELD_TRAJ_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float pos;      /* Current reference position (cm) */
    float vel;      /* Current reference velocity (cm/s) */
    float acc;      /* Current reference acceleration (cm/s^2) */
    float target;   /* Goal position (cm) */
    float v_max;    /* Speed limit (cm/s) */
    float a_max;    /* Acceleration/deceleration limit (cm/s^2) */
    float j_max;    /* Jerk limit (cm/s^3) */
} mf_traj_1d_t;

typedef struct {
    /* 2D horizontal moves run along a synchronized scalar progress s in [0, total_dist]
     * so diagonal moves trace a razor-straight line with synchronized braking. */
    float start_e;
    float start_n;
    float target_e;
    float target_n;
    float dir_e;
    float dir_n;
    float total_dist;
    mf_traj_1d_t horiz_s;

    /* Independent vertical axis */
    mf_traj_1d_t vert_z;

    /* Current 3D reference outputs */
    float ref_e, ref_n, ref_z;
    float vref_e, vref_n, vref_z;
    float aref_e, aref_n, aref_z;
} mf_traj_3d_t;

void mf_traj_init(mf_traj_3d_t *tr, float pos_e, float pos_n, float pos_z);
void mf_traj_set_xy_target(mf_traj_3d_t *tr, float target_e, float target_n,
                           float v_max_cms, float a_max_cmss, float j_max_cmsss);
void mf_traj_set_z_target(mf_traj_3d_t *tr, float target_z,
                          float v_max_cms, float a_max_cmss, float j_max_cmsss);
void mf_traj_snap_xy(mf_traj_3d_t *tr, float pos_e, float pos_n);
void mf_traj_snap_z(mf_traj_3d_t *tr, float pos_z);
void mf_traj_step(mf_traj_3d_t *tr, float dt_s);
bool mf_traj_xy_done(const mf_traj_3d_t *tr, float tol_cm);
bool mf_traj_z_done(const mf_traj_3d_t *tr, float tol_cm);

#ifdef __cplusplus
}
#endif

#endif /* MELFIELD_TRAJ_H */
