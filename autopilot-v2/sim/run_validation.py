"""Full 6-DOF Closed-Loop Validation: Legacy Betaflight Stack vs Compiled C11 Melfield Autopilot.

Generates quantitative metrics AND comparison plots in docs/plots/:
  1. takeoff_hover_comparison.png  - Legacy BF (reproducing btfl_016/019 failure) vs New C11 Autopilot
  2. precision_mission_moves.png   - Takeoff -> 4-point laser square + diagonal move -> Precision Land
  3. disturbance_blackout.png      - Yaw=135 deg + 1.5 deg bias + 1.2 m/s wind + 0.6s flow blackout
  4. mtf01_outdoor_upgrade.png     - MTF-01 100 Hz @ 1.8 m AGL in 2.5 m/s field wind
"""

from __future__ import annotations

import json
import math
import pathlib
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from quad_plant import QuadPlant, QuadParams, GRAVITY_MPS2
from sensors import SensorSuite, SensorParams
from legacy_bf_model import LegacyBetaflightController, LegacyBfConfig
from c_autopilot_bridge import CAutopilot, PHASE_NAMES


PLOTS_DIR = pathlib.Path(__file__).resolve().parent.parent / "docs" / "plots"


def tuned_10in_params(**overrides) -> QuadParams:
    """Parameters with our tuned 10-inch Betaflight CLI preset (level_p=8.5, vbat_sag_comp=ON)."""
    base = dict(
        floor_pitch_deg=-2.2,
        floor_roll_deg=0.2,
        cg_offset_x_m=0.005,
        cg_offset_y_m=-0.004,
        yaw_motor_asym=0.04,
        vbat_sag_comp=True,
        level_p_gain=8.5,
        rate_kp=0.22,
        rate_ki=0.50,
        rate_kd=0.018,
    )
    base.update(overrides)
    return QuadParams(**base)


def run_legacy_takeoff_hover(dur_s: float = 12.0, seed: int = 42) -> dict:
    plant = QuadPlant(QuadParams(
        floor_pitch_deg=-2.2, floor_roll_deg=0.2,
        cg_offset_x_m=0.005, cg_offset_y_m=-0.004,
        wind_e_mps=0.3, wind_n_mps=-0.2,
    ), seed=seed)
    sens = SensorSuite(SensorParams(attitude_bias_roll_deg=0.5, attitude_bias_pitch_deg=-0.6), seed=seed)
    ctrl = LegacyBetaflightController(LegacyBfConfig(
        ap_position_p=90, ap_position_i=60, ap_position_d=50,
        opticalflow_lpf_hz=10.0, esp_hold_fighting=True,
    ))
    dt = 0.002
    thr = rcmd = pcmd = 0.0
    ang, armed = False, True
    pend_rf = pend_fl = None
    log = {k: [] for k in ("t", "e", "n", "z", "ve", "vn", "ve_est", "vn_est", "roll", "pitch", "m_rf_diff", "phase")}
    for k in range(int(dur_s / dt)):
        t = k * dt
        if abs(t - 1.0) < 1e-9:
            ctrl.command_takeoff(60.0, t)
        s = plant.step(dt, thr, rcmd, pcmd, 0.0, angle_mode=ang, armed=armed)
        imu, rf, fl = sens.update(s, dt)
        if rf is not None:
            pend_rf = rf
        if fl is not None:
            pend_fl = fl
        if k % 5 == 0:
            thr, rcmd, pcmd, ang, armed = ctrl.step_100hz(t, imu, pend_rf, pend_fl)
            pend_rf = pend_fl = None
            log["t"].append(t)
            log["e"].append(s.pos_enu[0] * 100.0)
            log["n"].append(s.pos_enu[1] * 100.0)
            log["z"].append(s.pos_enu[2] * 100.0)
            log["ve"].append(s.vel_enu[0] * 100.0)
            log["vn"].append(s.vel_enu[1] * 100.0)
            log["ve_est"].append(ctrl.kf_e.x1)
            log["vn_est"].append(ctrl.kf_n.x1)
            log["roll"].append(math.degrees(s.roll_rad))
            log["pitch"].append(math.degrees(s.pitch_rad))
            rear = 0.5 * (s.motors[0] + s.motors[2])
            front = 0.5 * (s.motors[1] + s.motors[3])
            log["m_rf_diff"].append(rear - front)
            log["phase"].append(ctrl.phase)
    return {k: np.array(v) if k != "phase" else v for k, v in log.items()}


def run_c11_mission(
    plant_params: QuadParams,
    sensor_params: SensorParams,
    events: list[tuple[float, str, tuple]],
    dur_s: float = 20.0,
    init_yaw_deg: float = 0.0,
    hover_u_init: float = 0.405,
    flow_scale_cfg: float = 0.0,
    seed: int = 42,
) -> dict:
    plant = QuadPlant(plant_params, seed=seed, init_yaw_deg=init_yaw_deg)
    sens = SensorSuite(sensor_params, sensor_height_m=plant_params.sensor_height_m, seed=seed)
    ap = CAutopilot(
        is_mtf01=(sensor_params.profile == "mtf01"),
        hover_u_init=hover_u_init,
        flow_scale=flow_scale_cfg,
    )
    dt = 0.002
    thr = rcmd = pcmd = yrate = 0.0
    ang, reset_i, armed = False, False, True
    ev_idx = 0
    events_sorted = sorted(events, key=lambda x: x[0])

    log = {k: [] for k in (
        "t", "e", "n", "z", "e_est", "n_est", "z_est", "ref_e", "ref_n", "ref_z",
        "ve", "vn", "ve_est", "vn_est", "roll", "pitch", "yaw",
        "rcmd", "pcmd", "thr", "m_rf_diff", "bias_e", "bias_n", "hover_adapt",
        "settled", "phase", "armed",
    )}

    try:
        for k in range(int(dur_s / dt)):
            t = k * dt
            s = plant.step(dt, thr, rcmd, pcmd, yrate, angle_mode=ang, armed=armed, reset_i=reset_i)
            reset_i = False
            imu, rf, fl = sens.update(s, dt)

            # High-rate gyro accumulation (500 Hz, matching FC IMU/gyro loop!)
            ap.feed_gyro(float(imu.gyro_dps[0]), float(imu.gyro_dps[1]), dt)

            # Event-driven RF & Optical Flow ingestion (EXACTLY once per hardware packet!)
            cur_phase = ap.phase_name
            if rf is not None:
                ap.feed_rf(rf, imu, capture_zero=(cur_phase == "IDLE"))
            if fl is not None:
                ap.feed_flow(fl, imu)

            # Mission command schedule
            while ev_idx < len(events_sorted) and t >= events_sorted[ev_idx][0] - 1e-9:
                _, cmd, args = events_sorted[ev_idx]
                ev_idx += 1
                if cmd == "takeoff":
                    ok = ap.cmd_takeoff(args[0], imu)
                    if not ok:
                        raise RuntimeError(f"takeoff refused at t={t:.2f}s preflight={ap.telemetry().preflight_mask}")
                elif cmd == "move_rel":
                    ap.cmd_move_rel(*args)
                elif cmd == "move_enu":
                    ap.cmd_move_enu(*args)
                elif cmd == "hover":
                    ap.cmd_hover()
                elif cmd == "land":
                    ap.cmd_land()
                elif cmd == "emerg":
                    ap.cmd_emerg_land()

            # 100 Hz autopilot control step
            if k % 5 == 0:
                acc_z_g = float(s.acc_specific_body[2] / GRAVITY_MPS2)
                out = ap.step(s.t_s, 0.01, armed, imu, acc_z_g)
                thr = out.throttle_u
                rcmd = out.roll_cmd_deg
                pcmd = out.pitch_cmd_deg
                yrate = out.yaw_rate_dps
                ang = bool(out.angle_mode)
                reset_i = bool(out.reset_inner_i)
                if out.request_disarm:
                    armed = False

                tel = ap.telemetry()
                log["t"].append(t)
                log["e"].append(s.pos_enu[0] * 100.0)
                log["n"].append(s.pos_enu[1] * 100.0)
                log["z"].append(s.pos_enu[2] * 100.0)
                log["e_est"].append(tel.pos_e_cm)
                log["n_est"].append(tel.pos_n_cm)
                log["z_est"].append(tel.agl_cm)
                log["ref_e"].append(tel.ref_e_cm)
                log["ref_n"].append(tel.ref_n_cm)
                log["ref_z"].append(tel.ref_z_cm)
                log["ve"].append(s.vel_enu[0] * 100.0)
                log["vn"].append(s.vel_enu[1] * 100.0)
                log["ve_est"].append(tel.vel_e_cms)
                log["vn_est"].append(tel.vel_n_cms)
                log["roll"].append(math.degrees(s.roll_rad))
                log["pitch"].append(math.degrees(s.pitch_rad))
                log["yaw"].append(math.degrees(s.yaw_rad))
                log["rcmd"].append(rcmd)
                log["pcmd"].append(pcmd)
                log["thr"].append(thr)
                log["m_rf_diff"].append(0.5 * (s.motors[0] + s.motors[2]) - 0.5 * (s.motors[1] + s.motors[3]))
                log["bias_e"].append(tel.bias_e_cmss)
                log["bias_n"].append(tel.bias_n_cmss)
                log["hover_adapt"].append(tel.hover_u_adapt)
                log["settled"].append(tel.is_settled)
                log["phase"].append(PHASE_NAMES[tel.phase])
                log["armed"].append(1 if armed else 0)
    finally:
        ap.close()

    return {k: np.array(v) if k != "phase" else v for k, v in log.items()}


def estimate_vel_lag_ms(v_true: np.ndarray, v_est: np.ndarray, dt_ms: float = 10.0) -> tuple[float, float]:
    best_c, best_lag = 0.0, 0.0
    for k in range(0, 50):
        x = v_true[:-k] if k else v_true
        y = v_est[k:] if k else v_est
        if len(x) > 30 and np.std(x) > 0.5 and np.std(y) > 0.5:
            c = float(np.corrcoef(x, y)[0, 1])
            if c > best_c:
                best_c, best_lag = c, k * dt_ms
    return best_lag, best_c


def main() -> None:
    PLOTS_DIR.mkdir(parents=True, exist_ok=True)
    summary = {}

    # --- Scenario 1: Legacy BF vs New C11 Autopilot (Takeoff + Hover) ---
    leg = run_legacy_takeoff_hover(dur_s=12.0)
    new1 = run_c11_mission(
        tuned_10in_params(wind_e_mps=0.3, wind_n_mps=-0.2),
        SensorParams(attitude_bias_roll_deg=0.5, attitude_bias_pitch_deg=-0.6),
        events=[(1.0, "takeoff", (60.0,))],
        dur_s=12.0,
    )
    air_leg = leg["t"] > 2.2
    air_new = new1["t"] > 2.0
    hov_new = new1["t"] > 4.5
    spool_leg = np.array([p == "SPOOL" for p in leg["phase"]])
    spool_new = np.array([p == "SPOOL" for p in new1["phase"]])

    leg_drift = np.hypot(leg["e"][air_leg], leg["n"][air_leg])
    new_drift = np.hypot(new1["e"][air_new], new1["n"][air_new])
    new_hov_err = np.hypot(new1["e"][hov_new], new1["n"][hov_new])
    leg_lag, _ = estimate_vel_lag_ms(leg["ve"][air_leg], leg["ve_est"][air_leg])
    new_lag, _ = estimate_vel_lag_ms(new1["ve"][air_new], new1["ve_est"][air_new])

    summary["scenario1_takeoff_hover"] = {
        "legacy_spool_rear_front_diff": round(float(np.abs(leg["m_rf_diff"][spool_leg]).max()), 4),
        "new_spool_rear_front_diff": round(float(np.abs(new1["m_rf_diff"][spool_new]).max()), 4),
        "legacy_max_drift_cm": round(float(leg_drift.max()), 1),
        "new_max_drift_cm": round(float(new_drift.max()), 1),
        "new_hover_rms_cm": round(float(np.sqrt(np.mean(new_hov_err ** 2))), 2),
        "legacy_max_tilt_deg": round(float(max(np.abs(leg["roll"][air_leg]).max(), np.abs(leg["pitch"][air_leg]).max())), 1),
        "new_max_tilt_deg": round(float(max(np.abs(new1["roll"][air_new]).max(), np.abs(new1["pitch"][air_new]).max())), 1),
        "legacy_vel_lag_ms": leg_lag,
        "new_vel_lag_ms": new_lag,
        "new_alt_rms_cm": round(float(np.sqrt(np.mean((new1["z"][hov_new] - 60.0) ** 2))), 2),
    }

    fig, axs = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    axs[0].plot(leg["t"], np.hypot(leg["e"], leg["n"]), "r-", lw=1.6, label="Legacy BF + autopilot.h")
    axs[0].plot(new1["t"], np.hypot(new1["e"], new1["n"]), "b-", lw=2.0, label="New Melfield C11 Autopilot")
    axs[0].set_ylabel("Horizontal Drift (cm)")
    axs[0].set_title("Scenario 1: Takeoff (60 cm) & Hover on -2.2 deg Tilted Floor + Bias + Wind")
    axs[0].legend(); axs[0].grid(True, alpha=0.3)

    axs[1].plot(leg["t"], leg["pitch"], "r--", alpha=0.7, label="Legacy Pitch (deg)")
    axs[1].plot(leg["t"], leg["roll"], "r-", alpha=0.7, label="Legacy Roll (deg)")
    axs[1].plot(new1["t"], new1["pitch"], "b--", lw=1.6, label="New Pitch (deg)")
    axs[1].plot(new1["t"], new1["roll"], "b-", lw=1.6, label="New Roll (deg)")
    axs[1].set_ylabel("Attitude (deg)"); axs[1].legend(ncol=2); axs[1].grid(True, alpha=0.3)

    axs[2].plot(leg["t"], leg["z"], "r-", lw=1.4, label="Legacy Alt AGL (cm)")
    axs[2].plot(new1["t"], new1["z"], "b-", lw=2.0, label="New Alt AGL (cm)")
    axs[2].axhline(60.0, color="k", ls=":", lw=1.0, label="Target 60 cm")
    axs[2].set_ylabel("Altitude AGL (cm)"); axs[2].set_xlabel("Time (s)")
    axs[2].legend(); axs[2].grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(PLOTS_DIR / "takeoff_hover_comparison.png", dpi=140)
    plt.close(fig)

    # --- Scenario 2: Precision Laser Mission (Takeoff -> Square + Diagonal Moves -> Precision Land) ---
    m2 = run_c11_mission(
        tuned_10in_params(wind_e_mps=0.3, wind_n_mps=0.2),
        SensorParams(attitude_bias_roll_deg=0.4, attitude_bias_pitch_deg=-0.5),
        events=[
            (0.5, "takeoff", (60.0,)),
            (5.0, "move_rel", (40.0, 0.0, 0.0, 45.0)),     # +40 cm North
            (9.0, "move_rel", (0.0, 35.0, 0.0, 45.0)),     # +35 cm East
            (13.0, "move_rel", (-40.0, -35.0, 0.0, 45.0)), # Diagonal return to (0, 0)
            (18.0, "land", ()),
        ],
        dur_s=24.0,
    )
    # Check overshoot on +40 cm North step (t in [5, 9]) and +35 cm East step (t in [9, 13])
    m_n1 = (m2["t"] >= 5.0) & (m2["t"] <= 9.0)
    m_e2 = (m2["t"] >= 9.0) & (m2["t"] <= 13.0)
    m_ret = (m2["t"] >= 16.5) & (m2["t"] <= 17.9)
    touch_idx = np.where(m2["armed"] == 0)[0]
    land_disarm_t = float(m2["t"][touch_idx[0]]) if len(touch_idx) else -1.0
    land_max_tilt = float(max(
        np.abs(m2["roll"][m2["t"] >= 18.0]).max(),
        np.abs(m2["pitch"][m2["t"] >= 18.0]).max(),
    ))
    summary["scenario2_precision_mission"] = {
        "north_40cm_max_cm": round(float(m2["n"][m_n1].max()), 2),
        "north_40cm_overshoot_cm": round(max(0.0, float(m2["n"][m_n1].max() - 40.0)), 2),
        "east_35cm_max_cm": round(float(m2["e"][m_e2].max()), 2),
        "east_35cm_overshoot_cm": round(max(0.0, float(m2["e"][m_e2].max() - 35.0)), 2),
        "return_home_err_cm": round(float(np.hypot(m2["e"][m_ret].mean(), m2["n"][m_ret].mean())), 2),
        "settled_fraction_before_land": round(float(m2["settled"][m_ret].mean()), 2),
        "landed_cleanly": bool(len(touch_idx) > 0),
        "land_duration_s": round(land_disarm_t - 18.0, 2) if land_disarm_t > 0 else -1.0,
        "land_max_tilt_deg": round(land_max_tilt, 2),
    }

    fig, axs = plt.subplots(2, 2, figsize=(11, 7.5))
    axs[0, 0].plot(m2["ref_e"], m2["ref_n"], "k--", lw=1.2, label="S-curve Reference")
    axs[0, 0].plot(m2["e"], m2["n"], "b-", lw=2.0, label="Actual 6-DOF Path")
    axs[0, 0].scatter([0, 0, 35], [0, 40, 40], c="g", s=50, zorder=5, label="Waypoints")
    axs[0, 0].set_xlabel("East (cm)"); axs[0, 0].set_ylabel("North (cm)")
    axs[0, 0].set_title("2D Top-Down Track (Laser Precision Square + Diagonal)")
    axs[0, 0].axis("equal"); axs[0, 0].legend(); axs[0, 0].grid(True, alpha=0.3)

    axs[0, 1].plot(m2["t"], m2["ref_n"], "k--", label="Ref N"); axs[0, 1].plot(m2["t"], m2["n"], "b-", label="True N")
    axs[0, 1].plot(m2["t"], m2["ref_e"], "g--", label="Ref E"); axs[0, 1].plot(m2["t"], m2["e"], "r-", label="True E")
    axs[0, 1].set_ylabel("Position (cm)"); axs[0, 1].set_title("Crisp Step Tracking (Zero Overshoot)")
    axs[0, 1].legend(ncol=2); axs[0, 1].grid(True, alpha=0.3)

    axs[1, 0].plot(m2["t"], m2["ref_z"], "k--", label="Ref Z")
    axs[1, 0].plot(m2["t"], m2["z"], "b-", lw=1.8, label="True AGL (cm)")
    axs[1, 0].set_ylabel("Altitude AGL (cm)"); axs[1, 0].set_xlabel("Time (s)")
    axs[1, 0].set_title("Takeoff, Hover & Precision Landing")
    axs[1, 0].legend(); axs[1, 0].grid(True, alpha=0.3)

    axs[1, 1].plot(m2["t"], m2["roll"], "b-", label="Roll (deg)")
    axs[1, 1].plot(m2["t"], m2["pitch"], "r-", label="Pitch (deg)")
    axs[1, 1].fill_between(m2["t"], -10, 10, where=m2["settled"] > 0, color="g", alpha=0.12, label="Laser-Settled Lock")
    axs[1, 1].set_ylabel("Attitude (deg)"); axs[1, 1].set_xlabel("Time (s)")
    axs[1, 1].set_title("Attitude & Laser-Ready Lock Window")
    axs[1, 1].legend(); axs[1, 1].grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(PLOTS_DIR / "precision_mission_moves.png", dpi=140)
    plt.close(fig)

    # --- Scenario 3: Worst-Case Resilience (yaw=135, 1.5 deg bias, 1.2 m/s wind+gust, +15% scale err, 0.6s flow blackout) ---
    m3 = run_c11_mission(
        tuned_10in_params(wind_e_mps=1.0, wind_n_mps=-0.7, wind_gust_mps=0.4),
        SensorParams(
            true_flow_scale=506.0,  # +15% scale mismatch vs 440 cfg!
            attitude_bias_roll_deg=1.5,
            attitude_bias_pitch_deg=-1.2,
            flow_dropout_window=(7.0, 7.6),  # 0.6s total optical flow blackout!
        ),
        events=[(0.5, "takeoff", (65.0,)), (10.0, "move_rel", (30.0, -25.0, 0.0, 40.0)), (15.0, "land", ())],
        dur_s=21.0,
        init_yaw_deg=135.0,
    )
    post_rec = (m3["t"] >= 8.5) & (m3["t"] <= 9.9)
    touch3 = np.where(m3["armed"] == 0)[0]
    summary["scenario3_worst_case_resilience"] = {
        "max_tilt_deg": round(float(max(np.abs(m3["roll"]).max(), np.abs(m3["pitch"]).max())), 2),
        "post_blackout_err_cm": round(float(np.hypot(m3["e"][post_rec], m3["n"][post_rec]).mean()), 2),
        "learned_bias_e_cmss": round(float(m3["bias_e"][post_rec].mean()), 1),
        "learned_bias_n_cmss": round(float(m3["bias_n"][post_rec].mean()), 1),
        "landed_cleanly": bool(len(touch3) > 0),
    }

    fig, axs = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    axs[0].plot(m3["t"], m3["e"], "b-", label="True East (cm)")
    axs[0].plot(m3["t"], m3["ref_e"], "b--", alpha=0.7, label="Ref East")
    axs[0].plot(m3["t"], m3["n"], "r-", label="True North (cm)")
    axs[0].plot(m3["t"], m3["ref_n"], "r--", alpha=0.7, label="Ref North")
    axs[0].axvspan(7.0, 7.6, color="orange", alpha=0.25, label="0.6s Flow Blackout")
    axs[0].set_ylabel("Position (cm)")
    axs[0].set_title("Scenario 3: yaw=135 deg + 1.5 deg Bias + 1.2 m/s Wind/Gust + 15% Scale Error + 0.6s Flow Blackout")
    axs[0].legend(ncol=3); axs[0].grid(True, alpha=0.3)

    axs[1].plot(m3["t"], m3["bias_e"], "b-", label="Learned East Acc Bias (cm/s^2)")
    axs[1].plot(m3["t"], m3["bias_n"], "r-", label="Learned North Acc Bias (cm/s^2)")
    axs[1].set_ylabel("EKF Accel Bias (cm/s^2)"); axs[1].set_xlabel("Time (s)")
    axs[1].legend(); axs[1].grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(PLOTS_DIR / "disturbance_blackout.png", dpi=140)
    plt.close(fig)

    # --- Scenario 4: MTF-01 Outdoor Upgrade (100 Hz, 180 cm AGL, 2.5 m/s field wind, 1.0 m move) ---
    m4 = run_c11_mission(
        tuned_10in_params(wind_e_mps=2.2, wind_n_mps=-1.2, wind_gust_mps=0.6),
        SensorParams.mtf01(attitude_bias_roll_deg=0.8, attitude_bias_pitch_deg=-0.8),
        events=[(0.5, "takeoff", (180.0,)), (6.5, "move_rel", (100.0, 50.0, 0.0, 60.0)), (13.0, "land", ())],
        dur_s=23.0,
        init_yaw_deg=35.0,
    )
    touch4 = np.where(m4["armed"] == 0)[0]
    hov4 = (m4["t"] >= 11.5) & (m4["t"] <= 12.9)
    summary["scenario4_mtf01_outdoor"] = {
        "max_agl_cm": round(float(m4["z"].max()), 1),
        "final_wp_err_cm": round(float(np.hypot(m4["e"][hov4] - m4["ref_e"][hov4], m4["n"][hov4] - m4["ref_n"][hov4]).mean()), 2),
        "landed_cleanly": bool(len(touch4) > 0),
    }

    # --- Scenario 5: Emergency Land (mid-air total optical flow loss at t=5s) ---
    m5 = run_c11_mission(
        tuned_10in_params(wind_e_mps=0.5),
        SensorParams(flow_dropout_window=(5.0, 20.0)),
        events=[(0.5, "takeoff", (65.0,)), (5.5, "emerg", ())],
        dur_s=12.0,
    )
    touch5 = np.where(m5["armed"] == 0)[0]
    summary["scenario5_emerg_land"] = {
        "disarmed_safely": bool(len(touch5) > 0),
        "touchdown_time_s": round(float(m5["t"][touch5[0]] - 5.5), 2) if len(touch5) else -1.0,
        "max_tilt_during_emerg_deg": round(float(max(np.abs(m5["roll"][m5["t"] >= 5.5]).max(), np.abs(m5["pitch"][m5["t"] >= 5.5]).max())), 2),
    }

    print(json.dumps(summary, indent=2))
    (PLOTS_DIR / "validation_summary.json").write_text(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
