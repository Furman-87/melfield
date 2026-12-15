/**
 * @file melfield_traj.c
 * @brief Smooth jerk-limited 3D point-to-point trajectory generator.
 */
#include "melfield_traj.h"

#include <math.h>
#include <string.h>

static float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void traj1d_init(mf_traj_1d_t *t, float pos) {
    t->pos = pos;
    t->vel = 0.0f;
    t->acc = 0.0f;
    t->target = pos;
    t->v_max = 45.0f;
    t->a_max = 120.0f;
    t->j_max = 600.0f;
}

/* Smooth acceleration- and jerk-limited 1D step with zero-overshoot braking curve. */
static void traj1d_step(mf_traj_1d_t *t, float dt) {
    if (dt <= 0.0f) return;

    const float err = t->target - t->pos;
    const float abs_err = fabsf(err);
    const float amax = (t->a_max > 1.0f) ? t->a_max : 1.0f;
    const float jmax = (t->j_max > 1.0f) ? t->j_max : 100.0f;
    const float vmax = (t->v_max > 1.0f) ? t->v_max : 1.0f;

    /* Snap cleanly when essentially arrived */
    if (abs_err < 0.05f && fabsf(t->vel) < 0.5f) {
        t->pos = t->target;
        t->vel = 0.0f;
        t->acc = 0.0f;
        return;
    }

    /* Exact braking speed envelope including jerk ramp-down time tau_j = a_max / j_max:
     * d_stop(v) = v^2 / (2*a_eff) + 0.5 * v * tau_j  (using a_eff = 0.85 * a_max for clean margin) */
    const float a_brake = 0.85f * amax;
    const float tau_j = a_brake / jmax;
    const float b = 0.5f * a_brake * tau_j;
    const float v_brake = sqrtf(b * b + 2.0f * a_brake * abs_err) - b;
    /* Linear terminal gain near target prevents chattering on the final centimeter */
    const float v_lin = 3.0f * abs_err;
    float v_des = fminf(vmax, fminf(v_brake, v_lin));
    if (err < 0.0f) v_des = -v_des;

    /* Desired acceleration to track v_des smoothly */
    const float tau_v = fmaxf(0.12f, tau_j * 0.8f);
    float a_des = clampf((v_des - t->vel) / tau_v, -amax, amax);

    /* Apply jerk limit */
    const float max_da = jmax * dt;
    t->acc += clampf(a_des - t->acc, -max_da, max_da);
    t->acc = clampf(t->acc, -amax, amax);

    /* Integrate velocity & position (semi-implicit trapezoidal) */
    const float v_prev = t->vel;
    t->vel = clampf(t->vel + t->acc * dt, -vmax, vmax);
    t->pos += 0.5f * (v_prev + t->vel) * dt;

    /* Prevent crossing target on the final tick */
    const float new_err = t->target - t->pos;
    if ((err > 0.0f && new_err < 0.0f) || (err < 0.0f && new_err > 0.0f)) {
        t->pos = t->target;
        t->vel = 0.0f;
        t->acc = 0.0f;
    }
}

void mf_traj_init(mf_traj_3d_t *tr, float pos_e, float pos_n, float pos_z) {
    memset(tr, 0, sizeof(*tr));
    tr->start_e = tr->target_e = tr->ref_e = pos_e;
    tr->start_n = tr->target_n = tr->ref_n = pos_n;
    tr->dir_e = 1.0f;
    tr->dir_n = 0.0f;
    tr->total_dist = 0.0f;
    traj1d_init(&tr->horiz_s, 0.0f);
    traj1d_init(&tr->vert_z, pos_z);
    tr->ref_z = pos_z;
}

void mf_traj_set_xy_target(mf_traj_3d_t *tr, float target_e, float target_n,
                           float v_max_cms, float a_max_cmss, float j_max_cmsss) {
    const float cur_e = tr->ref_e;
    const float cur_n = tr->ref_n;
    const float de = target_e - cur_e;
    const float dn = target_n - cur_n;
    const float dist = sqrtf(de * de + dn * dn);

    tr->start_e = cur_e;
    tr->start_n = cur_n;
    tr->target_e = target_e;
    tr->target_n = target_n;
    tr->total_dist = dist;

    if (dist > 0.1f) {
        const float new_dir_e = de / dist;
        const float new_dir_n = dn / dist;
        /* Project existing horizontal velocity/acc onto new line for smooth retargeting */
        const float proj_v = tr->vref_e * new_dir_e + tr->vref_n * new_dir_n;
        const float proj_a = tr->aref_e * new_dir_e + tr->aref_n * new_dir_n;
        tr->dir_e = new_dir_e;
        tr->dir_n = new_dir_n;
        tr->horiz_s.pos = 0.0f;
        tr->horiz_s.vel = clampf(proj_v, -v_max_cms, v_max_cms);
        tr->horiz_s.acc = clampf(proj_a, -a_max_cmss, a_max_cmss);
        tr->horiz_s.target = dist;
    } else {
        tr->horiz_s.pos = 0.0f;
        tr->horiz_s.vel = 0.0f;
        tr->horiz_s.acc = 0.0f;
        tr->horiz_s.target = 0.0f;
    }
    tr->horiz_s.v_max = v_max_cms;
    tr->horiz_s.a_max = a_max_cmss;
    tr->horiz_s.j_max = j_max_cmsss;
}

void mf_traj_set_z_target(mf_traj_3d_t *tr, float target_z,
                          float v_max_cms, float a_max_cmss, float j_max_cmsss) {
    tr->vert_z.target = target_z;
    tr->vert_z.v_max = v_max_cms;
    tr->vert_z.a_max = a_max_cmss;
    tr->vert_z.j_max = j_max_cmsss;
}

void mf_traj_snap_xy(mf_traj_3d_t *tr, float pos_e, float pos_n) {
    tr->start_e = tr->target_e = tr->ref_e = pos_e;
    tr->start_n = tr->target_n = tr->ref_n = pos_n;
    tr->total_dist = 0.0f;
    tr->horiz_s.pos = 0.0f;
    tr->horiz_s.vel = 0.0f;
    tr->horiz_s.acc = 0.0f;
    tr->horiz_s.target = 0.0f;
    tr->vref_e = tr->vref_n = 0.0f;
    tr->aref_e = tr->aref_n = 0.0f;
}

void mf_traj_snap_z(mf_traj_3d_t *tr, float pos_z) {
    tr->vert_z.pos = tr->vert_z.target = tr->ref_z = pos_z;
    tr->vert_z.vel = tr->vref_z = 0.0f;
    tr->vert_z.acc = tr->aref_z = 0.0f;
}

void mf_traj_step(mf_traj_3d_t *tr, float dt_s) {
    traj1d_step(&tr->horiz_s, dt_s);
    traj1d_step(&tr->vert_z, dt_s);

    if (tr->total_dist > 0.1f) {
        tr->ref_e  = tr->start_e + tr->dir_e * tr->horiz_s.pos;
        tr->ref_n  = tr->start_n + tr->dir_n * tr->horiz_s.pos;
        tr->vref_e = tr->dir_e * tr->horiz_s.vel;
        tr->vref_n = tr->dir_n * tr->horiz_s.vel;
        tr->aref_e = tr->dir_e * tr->horiz_s.acc;
        tr->aref_n = tr->dir_n * tr->horiz_s.acc;
    } else {
        tr->ref_e = tr->target_e;
        tr->ref_n = tr->target_n;
        tr->vref_e = tr->vref_n = 0.0f;
        tr->aref_e = tr->aref_n = 0.0f;
    }

    tr->ref_z  = tr->vert_z.pos;
    tr->vref_z = tr->vert_z.vel;
    tr->aref_z = tr->vert_z.acc;
}

bool mf_traj_xy_done(const mf_traj_3d_t *tr, float tol_cm) {
    const float de = tr->target_e - tr->ref_e;
    const float dn = tr->target_n - tr->ref_n;
    return (de * de + dn * dn) <= (tol_cm * tol_cm) && fabsf(tr->horiz_s.vel) < 1.0f;
}

bool mf_traj_z_done(const mf_traj_3d_t *tr, float tol_cm) {
    return fabsf(tr->vert_z.target - tr->vert_z.pos) <= tol_cm && fabsf(tr->vert_z.vel) < 1.0f;
}
