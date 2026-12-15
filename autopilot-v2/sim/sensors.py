"""Realistic Sensor Models calibrated to 2026-12-11 & 2026-12-14 Blackbox Logs.

Models:
  1. Matek 3901-L0X (PMW3901 + VL53L0X over MSPv2):
     - Optical flow packet rate: 10.0 Hz (dt = 100 ms, verified in btfl_001/002!)
     - PMW3901 integrates true optical flow (translational + rotational) over the
       exact 100 ms interval and emits integer counts scaled by ~440 counts/rad
       (so 1 count / 100ms = 22.7 mrad/s; BF flowscale400 divides by 400 -> 25 mrad/s).
     - VL53L0X ToF LiDAR packet rate: ~30 Hz (dt = 33 ms), valid range 5..120 cm
       indoors (returns -1 out-of-range above max_range_cm), noise sigma ~0.8 cm.
  2. MicoAir MTF-01 / MTF-01P (optional upgrade profile):
     - Optical flow + LiDAR at 100 Hz (dt = 10 ms), scale = 200 counts/rad,
       max range 800 cm (8 m), transport lag ~20 ms.
  3. IMU (MPU6500 / ICM42688P):
     - Realistic airborne vibration noise on accelerometer (~0.09g @ 500 Hz),
       static accelerometer tilt/bias error (configurable, e.g. +/-0.5..2.0 deg),
       and gyro white noise + bias.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
import numpy as np

from quad_plant import QuadState, GRAVITY_MPS2, body_to_enu_matrix


@dataclass
class SensorParams:
    # Sensor profile: "matek3901" (10Hz, 1.2m) or "mtf01" (100Hz, 8m)
    profile: str = "matek3901"
    flow_dt_s: float = 0.100             # 10 Hz for Matek 3901-L0X (measured 100.1ms!)
    rf_dt_s: float = 0.033               # ~30 Hz for VL53L0X (measured 30-40ms!)
    true_flow_scale: float = 440.0       # true counts per rad (Matek 3901-L0X ~440)
    flow_noise_counts: float = 0.35      # pixel count RMS noise per packet
    flow_quality_nom: int = 200          # raw MSP quality [0..255] -> 78%
    flow_min_alt_cm: float = 8.0
    rf_max_range_cm: float = 120.0       # Matek VL53L0X indoor limit (~1.2m)
    rf_noise_cm: float = 0.8
    flow_dropout_prob: float = 0.0       # probability of low-quality packet
    flow_dropout_window: tuple[float, float] | None = None  # forced blackout [t0, t1]

    # IMU imperfections
    acc_noise_mps2: float = 0.85         # matches ~0.09g RMS airborne vibration!
    acc_bias_body_mps2: tuple[float, float, float] = (0.0, 0.0, 0.0)
    attitude_bias_roll_deg: float = 0.0  # static level/acc calibration error
    attitude_bias_pitch_deg: float = 0.0
    gyro_noise_dps: float = 1.5

    @classmethod
    def mtf01(cls, **overrides) -> "SensorParams":
        base = dict(
            profile="mtf01",
            flow_dt_s=0.010,
            rf_dt_s=0.010,
            true_flow_scale=200.0,
            flow_noise_counts=0.25,
            rf_max_range_cm=800.0,
            rf_noise_cm=0.5,
        )
        base.update(overrides)
        return cls(**base)


@dataclass
class FlowPacket:
    timestamp_s: float
    dt_s: float
    motion_x: int         # raw integer MSP2_SENSOR_OPTICALFLOW_MT motionX (Left+ in BF)
    motion_y: int         # raw integer MSP2_SENSOR_OPTICALFLOW_MT motionY (Fwd+ in BF)
    quality_255: int      # 0..255
    valid: bool = True


@dataclass
class RangePacket:
    timestamp_s: float
    distance_mm: int      # -1 if out of range
    quality_255: int


@dataclass
class ImuSample:
    timestamp_s: float
    roll_deg: float       # estimated attitude (+right wing down), includes static bias
    pitch_deg: float      # estimated attitude (+nose down), includes static bias
    yaw_deg: float        # CW from North [0, 360)
    gyro_dps: np.ndarray  # [gRoll(+R), gPitch(+noseDown), gYaw(+CCW)] deg/s
    acc_enu_cmss: np.ndarray  # specific force rotated to ENU minus gravity, cm/s^2


class SensorSuite:
    """Simulates Matek 3901-L0X (or MTF-01) + IMU from true QuadState at 500 Hz."""

    def __init__(self, params: SensorParams | None = None, sensor_height_m: float = 0.225, seed: int = 123):
        self.p = params or SensorParams()
        self.sensor_height_m = sensor_height_m
        self.rng = np.random.default_rng(seed)
        self.reset()

    def reset(self) -> None:
        self._flow_acc_x = 0.0
        self._flow_acc_y = 0.0
        self._flow_acc_dt = 0.0
        self._last_flow_t = 0.0
        self._last_rf_t = 0.0
        self.latest_rf: RangePacket | None = None
        self.latest_flow: FlowPacket | None = None

    def update(self, state: QuadState, dt: float) -> tuple[ImuSample, RangePacket | None, FlowPacket | None]:
        p = self.p
        t = state.t_s

        # 1. True optical height from downward-looking lens to floor
        cos_tilt = max(0.3, math.cos(state.roll_rad) * math.cos(state.pitch_rad))
        true_z_m = state.pos_enu[2] + self.sensor_height_m
        slant_z_m = true_z_m / cos_tilt

        # 2. Body velocity in (Fwd, Right, Up) frame
        cy, sy = math.cos(state.yaw_rad), math.sin(state.yaw_rad)
        v_fwd = state.vel_enu[0] * sy + state.vel_enu[1] * cy
        v_right = state.vel_enu[0] * cy - state.vel_enu[1] * sy

        # 3. Exact physical optical flow rate (rad/s) matching Betaflight / Matek 3901-L0X conventions:
        #   - flow_x is LEFT-positive:  v_left / z + gRoll_rad  = -v_right / z + omega_x
        #   - flow_y is FWD-positive:   v_fwd  / z - gPitch_rad = +v_fwd   / z - omega_y
        # Verified directly against btfl_001/002/016/017 Blackbox logs!
        z_eff = max(0.08, true_z_m)
        omega_x = state.omega_body[0]   # +right wing down
        omega_y = state.omega_body[1]   # +nose down
        rate_x = (-v_right / z_eff) + omega_x
        rate_y = (v_fwd / z_eff) - omega_y

        # Integrate over PMW3901 accumulation window
        self._flow_acc_x += rate_x * dt
        self._flow_acc_y += rate_y * dt
        self._flow_acc_dt += dt

        new_rf: RangePacket | None = None
        if t - self._last_rf_t >= p.rf_dt_s - 1e-6 or self.latest_rf is None:
            self._last_rf_t = t
            slant_cm = slant_z_m * 100.0 + self.rng.normal(0.0, p.rf_noise_cm)
            if slant_cm < 2.0 or slant_cm > p.rf_max_range_cm:
                new_rf = RangePacket(t, -1, 0)
            else:
                new_rf = RangePacket(t, int(round(slant_cm * 10.0)), 255)
            self.latest_rf = new_rf

        new_flow: FlowPacket | None = None
        if self._flow_acc_dt >= p.flow_dt_s - 1e-6:
            in_blackout = (
                p.flow_dropout_window is not None
                and p.flow_dropout_window[0] <= t <= p.flow_dropout_window[1]
            )
            dropped = in_blackout or (p.flow_dropout_prob > 0 and self.rng.random() < p.flow_dropout_prob)
            if dropped or true_z_m * 100.0 < p.flow_min_alt_cm or true_z_m * 100.0 > p.rf_max_range_cm:
                mx, my, qual, valid = 0, 0, 10, False
                self._flow_acc_x = 0.0
                self._flow_acc_y = 0.0
            else:
                # Real optical flow sensors track texture continuously across frames:
                # carry over sub-pixel fractional remainder rather than creating a deadzone.
                raw_cx = self._flow_acc_x * p.true_flow_scale
                raw_cy = self._flow_acc_y * p.true_flow_scale
                ix = int(round(raw_cx))
                iy = int(round(raw_cy))
                self._flow_acc_x = (raw_cx - ix) / p.true_flow_scale
                self._flow_acc_y = (raw_cy - iy) / p.true_flow_scale
                mx = int(round(ix + self.rng.normal(0.0, p.flow_noise_counts)))
                my = int(round(iy + self.rng.normal(0.0, p.flow_noise_counts)))
                qual = int(np.clip(p.flow_quality_nom + self.rng.normal(0, 12), 40, 255))
                valid = True
            new_flow = FlowPacket(t, self._flow_acc_dt, mx, my, qual, valid)
            self.latest_flow = new_flow
            self._flow_acc_dt = 0.0
            self._last_flow_t = t

        # 4. IMU sample (attitude with static calibration bias + noisy gyro & specific force)
        r_meas = state.roll_rad + math.radians(p.attitude_bias_roll_deg)
        p_meas = state.pitch_rad + math.radians(p.attitude_bias_pitch_deg)
        y_meas = state.yaw_rad

        vib_scale = 0.12 if state.on_ground and float(np.mean(state.motors)) < 0.12 else 1.0
        acc_b = (
            state.acc_specific_body
            + np.array(p.acc_bias_body_mps2)
            + self.rng.normal(0.0, p.acc_noise_mps2 * vib_scale, 3)
        )
        # Rotate measured specific force using FC's estimated attitude (with attitude bias!)
        r_est = body_to_enu_matrix(r_meas, p_meas, y_meas)
        acc_enu = (r_est @ acc_b) - np.array([0.0, 0.0, GRAVITY_MPS2])
        gyro_dps = np.degrees(state.omega_body) + self.rng.normal(0.0, p.gyro_noise_dps * vib_scale, 3)

        imu = ImuSample(
            timestamp_s=t,
            roll_deg=math.degrees(r_meas),
            pitch_deg=math.degrees(p_meas),
            yaw_deg=math.degrees(y_meas) % 360.0,
            gyro_dps=gyro_dps,
            acc_enu_cmss=acc_enu * 100.0,
        )
        return imu, new_rf, new_flow
