"""Automated pytest verification suite for the 6-DOF Digital Twin & Compiled C11 Autopilot."""

from __future__ import annotations

import math
import pathlib
import sys
import numpy as np
import pytest

SIM_DIR = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM_DIR))

from quad_plant import QuadPlant, QuadParams, body_to_enu_matrix
from sensors import SensorSuite, SensorParams
from run_validation import run_legacy_takeoff_hover, run_c11_mission, tuned_10in_params, estimate_vel_lag_ms


def test_body_to_enu_rotation_signs():
    """Verify exact Betaflight ENU sign conventions: +roll -> +East, +pitch -> +North at yaw=0."""
    # Positive roll (+10 deg right wing down) tilts thrust vector toward +East at yaw=0
    r_roll = body_to_enu_matrix(math.radians(10.0), 0.0, 0.0)
    t_e, t_n, t_u = r_roll @ np.array([0.0, 0.0, 1.0])
    assert t_e > 0.17 and abs(t_n) < 1e-6 and t_u > 0.98

    # Positive pitch (+10 deg nose down) tilts thrust vector toward +North at yaw=0
    r_pitch = body_to_enu_matrix(0.0, math.radians(10.0), 0.0)
    t_e, t_n, t_u = r_pitch @ np.array([0.0, 0.0, 1.0])
    assert abs(t_e) < 1e-6 and t_n > 0.17 and t_u > 0.98

    # At yaw=90 deg (facing East), +pitch (nose down) tilts thrust toward +East!
    r_yaw90 = body_to_enu_matrix(0.0, math.radians(10.0), math.radians(90.0))
    t_e, t_n, t_u = r_yaw90 @ np.array([0.0, 0.0, 1.0])
    assert t_e > 0.17 and abs(t_n) < 1e-6


def test_legacy_reproduces_real_blackbox_instability():
    """Verify the calibrated digital twin reproduces real Dec 14 btfl_016/019 defects."""
    leg = run_legacy_takeoff_hover(dur_s=11.0, seed=42)
    spool = np.array([p == "SPOOL" for p in leg["phase"]])
    air = leg["t"] > 2.2

    # 1. Ground spool pitch windup surges rear motors over front (btfl_019/020)
    assert np.abs(leg["m_rf_diff"][spool]).max() > 0.05
    # 2. Airborne limit-cycle tilt oscillation > 12 deg & drift > 25 cm (btfl_016/019)
    max_tilt = max(np.abs(leg["roll"][air]).max(), np.abs(leg["pitch"][air]).max())
    max_drift = np.hypot(leg["e"][air], leg["n"][air]).max()
    assert max_tilt > 12.0
    assert max_drift > 25.0
    # 3. Severe velocity estimation lag > 150 ms due to 10x mis-timed LPF & 100Hz KF hammering
    lag_ms, _ = estimate_vel_lag_ms(leg["ve"][air], leg["ve_est"][air])
    assert lag_ms >= 150.0


def test_c11_takeoff_zero_ground_windup_and_tight_hover():
    """New C11 autopilot eliminates spool motor surge, drift, tilt oscillation, and lag."""
    log = run_c11_mission(
        tuned_10in_params(wind_e_mps=0.4, wind_n_mps=-0.3),
        SensorParams(attitude_bias_roll_deg=0.6, attitude_bias_pitch_deg=-0.7),
        events=[(0.6, "takeoff", (60.0,))],
        dur_s=10.0,
        seed=7,
    )
    spool = np.array([p == "SPOOL" for p in log["phase"]])
    air = log["t"] > 1.8
    hov = log["t"] > 4.2

    # Near-zero ground spool motor surge (eliminates forward pitch-over on -2.2 deg legs!)
    assert np.abs(log["m_rf_diff"][spool]).max() < 0.015
    # Tight takeoff & hover accuracy
    assert np.hypot(log["e"][air], log["n"][air]).max() < 10.0
    assert float(np.sqrt(np.mean(log["e"][hov] ** 2 + log["n"][hov] ** 2))) < 4.5
    assert max(np.abs(log["roll"][air]).max(), np.abs(log["pitch"][air]).max()) < 8.0
    # Altitude tightly held
    assert float(np.sqrt(np.mean((log["z"][hov] - 60.0) ** 2))) < 5.0
    # Low velocity lag even on 10 Hz Matek 3901-L0X
    lag_ms, _ = estimate_vel_lag_ms(log["ve"][air], log["ve_est"][air])
    assert lag_ms <= 70.0


def test_c11_precision_moves_and_clean_touchdown():
    """Verify crisp S-curve laser moves, arbitrary heading, and flat automatic landing."""
    log = run_c11_mission(
        tuned_10in_params(wind_e_mps=0.3, wind_n_mps=0.2),
        SensorParams(attitude_bias_roll_deg=0.4, attitude_bias_pitch_deg=-0.4),
        events=[
            (0.5, "takeoff", (60.0,)),
            (5.0, "move_rel", (40.0, 0.0, 0.0, 45.0)),
            (9.0, "move_rel", (-40.0, 0.0, 0.0, 45.0)),
            (13.0, "land", ()),
        ],
        dur_s=20.0,
        init_yaw_deg=60.0,
        seed=11,
    )
    end_hov = (log["t"] >= 11.8) & (log["t"] <= 12.9)
    # Returned cleanly to origin
    assert float(np.hypot(log["e"][end_hov].mean(), log["n"][end_hov].mean())) < 5.0
    # Reached laser-settled lock before landing
    assert float(log["settled"][end_hov].mean()) > 0.3
    # Disarmed safely on touchdown without tip-over
    assert (log["armed"] == 0).any()
    assert max(np.abs(log["roll"][log["t"] >= 13.0]).max(), np.abs(log["pitch"][log["t"] >= 13.0]).max()) < 8.0


def test_c11_survives_midair_flow_blackout_and_emerg_land():
    """Verify resilience to 0.6 s flow blackout AND safe emergency landing under total flow loss."""
    # Case A: 0.6 s flow blackout during hover + gusty wind -> recovers tightly
    log_bo = run_c11_mission(
        tuned_10in_params(wind_e_mps=0.9, wind_n_mps=-0.6, wind_gust_mps=0.3),
        SensorParams(
            true_flow_scale=495.0,
            attitude_bias_roll_deg=1.2,
            attitude_bias_pitch_deg=-1.0,
            flow_dropout_window=(6.0, 6.6),
        ),
        events=[(0.5, "takeoff", (65.0,)), (10.5, "land", ())],
        dur_s=17.0,
        init_yaw_deg=135.0,
        seed=99,
    )
    rec = (log_bo["t"] >= 8.0) & (log_bo["t"] <= 10.2)
    assert float(np.hypot(log_bo["e"][rec], log_bo["n"][rec]).mean()) < 6.0
    assert (log_bo["armed"] == 0).any()

    # Case B: total optical flow loss -> emergency land disarms cleanly & level
    log_em = run_c11_mission(
        tuned_10in_params(wind_e_mps=0.5),
        SensorParams(flow_dropout_window=(4.5, 20.0)),
        events=[(0.5, "takeoff", (65.0,)), (5.0, "emerg", ())],
        dur_s=12.0,
        seed=101,
    )
    assert (log_em["armed"] == 0).any()
    assert max(np.abs(log_em["roll"][log_em["t"] >= 5.0]).max(), np.abs(log_em["pitch"][log_em["t"] >= 5.0]).max()) < 6.0
