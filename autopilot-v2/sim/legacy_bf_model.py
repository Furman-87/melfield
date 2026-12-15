"""Faithful Replica of Legacy Betaflight 2026.6.2 + ESP8266 autopilot.h Stack.

Used to validate our 6-DOF digital twin against the real 2026-12-14 Blackbox
failures (btfl_016 / btfl_017 / btfl_019 / btfl_020):
  1. rangefinder_lidarmt.c: MTF01_OPTICAL_FLOW_SCALE = 400, gyroSampleDelay = 7
     (600 ms stale gyro subtraction at Matek 3901-L0X's 10 Hz update rate!)
  2. opticalflow.c: PT2 LPF gain computed for 100 Hz (0.01 s) but run at 10 Hz!
  3. position_estimator.c: feedOpticalFlowMeasurements() runs at 100 Hz hammering
     the SAME stale flow sample 10x into a 2-state [p, v] Kalman filter!
  4. autopilot_multirotor.c: 3 Hz PT3 filter on P+A+F, ap_position_p/i/d=90/60/50.
  5. autopilot.h: ANGLE + POS_HOLD enabled during ground SPOOL (causing I-term
     windup on the -2.2 deg floor), slow alt_hold_climb_rate=3, and optional
     ESP8266 holdPoint() stick fighting!
"""

from __future__ import annotations

import math
from dataclasses import dataclass
import numpy as np

from sensors import ImuSample, RangePacket, FlowPacket


class Pt2Filter:
    def __init__(self, cutoff_hz: float, dt_s: float):
        # Exact Betaflight pt2FilterGain
        order = 2.0
        cutoff_corr = 1.0 / math.sqrt(2.0 ** (1.0 / order) - 1.0)
        rc = 1.0 / (2.0 * math.pi * cutoff_corr * cutoff_hz)
        self.k = dt_s / (rc + dt_s)
        self.s1 = 0.0
        self.s2 = 0.0

    def apply(self, x: float) -> float:
        self.s1 += self.k * (x - self.s1)
        self.s2 += self.k * (self.s1 - self.s2)
        return self.s2


class Pt3Filter:
    def __init__(self, cutoff_hz: float, dt_s: float):
        order = 3.0
        cutoff_corr = 1.0 / math.sqrt(2.0 ** (1.0 / order) - 1.0)
        rc = 1.0 / (2.0 * math.pi * cutoff_corr * cutoff_hz)
        self.k = dt_s / (rc + dt_s)
        self.s1 = self.s2 = self.s3 = 0.0

    def apply(self, x: float) -> float:
        self.s1 += self.k * (x - self.s1)
        self.s2 += self.k * (self.s1 - self.s2)
        self.s3 += self.k * (self.s2 - self.s3)
        return self.s3


class BfKalman1D:
    """Exact replica of Betaflight 2026.6.2 position_filter.c."""

    def __init__(self, q_accel: float):
        self.q = q_accel
        self.reset()

    def reset(self) -> None:
        self.x0 = 0.0
        self.x1 = 0.0
        self.p00 = 10000.0
        self.p01 = 0.0
        self.p10 = 0.0
        self.p11 = 10000.0

    def predict(self, dt: float, accel: float) -> None:
        dt2 = dt * dt
        hdt2 = 0.5 * dt2
        self.x0 += self.x1 * dt + hdt2 * accel
        self.x1 += dt * accel
        p00, p01, p10, p11 = self.p00, self.p01, self.p10, self.p11
        self.p00 = p00 + dt * (p10 + p01) + dt2 * p11 + 0.25 * dt2 * dt2 * self.q
        self.p01 = p01 + dt * p11 + hdt2 * dt * self.q
        self.p10 = p10 + dt * p11 + hdt2 * dt * self.q
        self.p11 = p11 + dt2 * self.q

    def update_pos(self, z: float, r: float) -> None:
        s = self.p00 + r
        if s < 1e-9:
            return
        k0, k1 = self.p00 / s, self.p10 / s
        y = z - self.x0
        self.x0 += k0 * y
        self.x1 += k1 * y
        p00, p01, p10, p11 = self.p00, self.p01, self.p10, self.p11
        self.p00 = (1.0 - k0) * p00
        self.p01 = (1.0 - k0) * p01
        self.p10 = p10 - k1 * p00
        self.p11 = p11 - k1 * p01

    def update_vel(self, v: float, r: float) -> None:
        s = self.p11 + r
        if s < 1e-9:
            return
        k0, k1 = self.p01 / s, self.p11 / s
        y = v - self.x1
        self.x0 += k0 * y
        self.x1 += k1 * y
        p00, p01, p10, p11 = self.p00, self.p01, self.p10, self.p11
        self.p00 = p00 - k0 * p10
        self.p01 = p01 - k0 * p11
        self.p10 = (1.0 - k1) * p10
        self.p11 = (1.0 - k1) * p11


@dataclass
class LegacyBfConfig:
    ap_position_p: float = 90.0
    ap_position_i: float = 60.0
    ap_position_d: float = 50.0
    ap_position_a: float = 30.0
    ap_position_cutoff_hz: float = 3.0
    ap_max_angle: float = 20.0
    ap_hover_throttle: float = 1400.0
    opticalflow_lpf_hz: float = 10.0     # BF opticalflow_lpf = 1000 -> 10Hz @ 100Hz = 1Hz @ 10Hz!
    flow_scale: float = 400.0
    gyro_sample_delay: int = 7           # BUG: 6 * 100ms = 600ms stale gyro!
    esp_hold_fighting: bool = True       # ESP8266 holdPoint() sticks > 25cm


class LegacyBetaflightController:
    """Runs the 100 Hz legacy BF 2026.6.2 estimator + POS_HOLD + ALTHOLD + ESP8266 autopilot."""

    def __init__(self, cfg: LegacyBfConfig | None = None):
        self.cfg = cfg or LegacyBfConfig()
        self.reset()

    def reset(self) -> None:
        c = self.cfg
        self.kf_e = BfKalman1D(50000.0)
        self.kf_n = BfKalman1D(50000.0)
        self.kf_u = BfKalman1D(20000.0)
        # Bug: PT2 filter gain uses 0.010s (100Hz), executed at 10Hz!
        self.lpf_x = Pt2Filter(c.opticalflow_lpf_hz, 0.010)
        self.lpf_y = Pt2Filter(c.opticalflow_lpf_hz, 0.010)
        self.pos_lpf_e = Pt3Filter(c.ap_position_cutoff_hz, 0.010)
        self.pos_lpf_n = Pt3Filter(c.ap_position_cutoff_hz, 0.010)

        self.gyro_buf_x = [0.0] * c.gyro_sample_delay
        self.gyro_buf_y = [0.0] * c.gyro_sample_delay
        self.gyro_idx = 0

        self.proc_flow_x = 0.0
        self.proc_flow_y = 0.0
        self.flow_qual = 0
        self.rf_alt_cm = 22.5
        self.rf_offset_cm: float | None = None

        self.target_e = 0.0
        self.target_n = 0.0
        self.dist_i_e = 0.0
        self.dist_i_n = 0.0
        self.prev_ve = 0.0
        self.prev_vn = 0.0
        self.ap_roll = 0.0
        self.ap_pitch = 0.0

        # Altitude hold state
        self.alt_target_cm = 0.0
        self.alt_i = 0.0
        self.alt_active = False
        self.pos_active = False

        # ESP8266 phase state
        self.phase = "GROUND"
        self.phase_t0 = 0.0
        self.target_alt_cm = 50.0
        self.base_alt_cm = 0.0
        self.esp_steering = False
        self.hover_u_cfg = (c.ap_hover_throttle - 1050.0) / 950.0

    def command_takeoff(self, alt_cm: float, t_s: float) -> None:
        self.target_alt_cm = alt_cm
        self.phase = "SPOOL"
        self.phase_t0 = t_s

    def command_land(self, t_s: float) -> None:
        self.phase = "LAND"
        self.phase_t0 = t_s

    def step_100hz(
        self,
        t_s: float,
        imu: ImuSample,
        rf: RangePacket | None,
        flow: FlowPacket | None,
    ) -> tuple[float, float, float, bool, bool]:
        """Returns (throttle_u, roll_deg, pitch_deg, angle_mode, armed)."""
        dt = 0.01
        c = self.cfg

        # 1. Process rangefinder (tilt compensated)
        if rf is not None and rf.distance_mm >= 0:
            cos_t = math.cos(math.radians(imu.roll_deg)) * math.cos(math.radians(imu.pitch_deg))
            self.rf_alt_cm = (rf.distance_mm / 10.0) * max(0.5, cos_t)
            if self.rf_offset_cm is None:
                self.rf_offset_cm = self.rf_alt_cm

        # 2. Process optical flow ONLY on new packet (10 Hz) -> BUG #1 (600ms gyro) & BUG #2 (10x slow LPF)!
        if flow is not None:
            raw_x = flow.motion_x / c.flow_scale / max(flow.dt_s, 0.005)
            raw_y = flow.motion_y / c.flow_scale / max(flow.dt_s, 0.005)
            self.gyro_idx = (self.gyro_idx + 1) % c.gyro_sample_delay
            self.gyro_buf_x[self.gyro_idx] = imu.gyro_dps[0]
            self.gyro_buf_y[self.gyro_idx] = -imu.gyro_dps[1]
            del_idx = (self.gyro_idx + 1) % c.gyro_sample_delay
            derot_x = raw_x - math.radians(self.gyro_buf_x[del_idx])
            derot_y = raw_y - math.radians(self.gyro_buf_y[del_idx])
            self.proc_flow_x = self.lpf_x.apply(derot_x)
            self.proc_flow_y = self.lpf_y.apply(derot_y)
            self.flow_qual = int(flow.quality_255 * 100 / 255) if flow.valid else 0

        # 3. Position estimator at 100 Hz (BUG #3: hammers stale flow 10x per packet!)
        self.kf_u.predict(dt, imu.acc_enu_cmss[2])
        if self.rf_offset_cm is not None:
            self.kf_u.update_pos(self.rf_alt_cm - self.rf_offset_cm, 100.0)

        self.kf_e.predict(dt, imu.acc_enu_cmss[0])
        self.kf_n.predict(dt, imu.acc_enu_cmss[1])
        if self.flow_qual > 30 and 10.0 <= self.rf_alt_cm <= 120.0:
            cos_r = math.cos(math.radians(imu.roll_deg))
            cos_p = math.cos(math.radians(imu.pitch_deg))
            v_left = self.proc_flow_x * self.rf_alt_cm * cos_r
            v_fwd = self.proc_flow_y * self.rf_alt_cm * cos_p
            yw = math.radians(imu.yaw_deg)
            ve_flow = v_fwd * math.sin(yw) - v_left * math.cos(yw)
            vn_flow = v_fwd * math.cos(yw) + v_left * math.sin(yw)
            q_norm = max(0.01, min(1.0, (self.flow_qual - 30.0) / 70.0))
            r_flow = 400.0 / q_norm
            self.kf_e.update_vel(ve_flow, r_flow)
            self.kf_n.update_vel(vn_flow, r_flow)

        # 4. ESP8266 Phase machine (exact replica of autopilot.h)
        alt_cm = self.kf_u.x0
        rel_cm = alt_cm - self.base_alt_cm
        angle_mode = self.phase in ("SPOOL", "TAKEOFF", "HOVER", "LAND")
        althold_on = self.phase in ("TAKEOFF", "HOVER", "LAND")
        poshold_on = angle_mode  # BUG #5: POS_HOLD turned ON during ground SPOOL!

        rc_roll_stick = 0.0
        rc_pitch_stick = 0.0
        thr_out = 0.0
        armed = True

        if self.phase == "GROUND":
            return 0.0, 0.0, 0.0, False, True
        elif self.phase == "SPOOL":
            el = t_s - self.phase_t0
            h_u = max(0.05, self.hover_u_cfg - 0.05)
            thr_out = h_u if el >= 0.8 else (0.10 + (h_u - 0.10) * (el / 0.8))
            if el >= 1.1:
                self.base_alt_cm = alt_cm
                self.phase = "TAKEOFF"
                self.phase_t0 = t_s
        elif self.phase == "TAKEOFF":
            if abs(self.target_alt_cm - rel_cm) <= 5.0 or (t_s - self.phase_t0) > 4.0:
                self.phase = "HOVER"
                self.phase_t0 = t_s
        elif self.phase == "LAND":
            if (rel_cm < 10.0 and abs(self.kf_u.x1) < 15.0 and (t_s - self.phase_t0) > 1.5) or (t_s - self.phase_t0) > 12.0:
                self.phase = "GROUND"
                armed = False

        # ESP8266 holdPoint() stick fighting (BUG #6)
        if c.esp_hold_fighting and self.phase in ("TAKEOFF", "HOVER") and rel_cm >= 6.0:
            dist = math.hypot(self.kf_e.x0, self.kf_n.x0)
            spd = math.hypot(self.kf_e.x1, self.kf_n.x1)
            if not self.esp_steering and dist > 25.0 and (spd < 15.0 or dist > 40.0):
                self.esp_steering = True
            if self.esp_steering:
                if dist <= 5.0:
                    self.esp_steering = False
                else:
                    # Steer back toward (0,0) with sticks (deflects > 5% -> trips ANCHOR_OFF!)
                    yw = math.radians(imu.yaw_deg)
                    dn, de = -self.kf_n.x0, -self.kf_e.x0
                    bf = dn * math.cos(yw) + de * math.sin(yw)
                    br = -dn * math.sin(yw) + de * math.cos(yw)
                    rc_pitch_stick = (bf / dist) * 0.13
                    rc_roll_stick = (br / dist) * 0.13

        # 5. Betaflight ALTHOLD
        if althold_on:
            if not self.alt_active:
                self.alt_active = True
                self.alt_target_cm = alt_cm
                self.alt_i = 0.0
            if self.phase == "LAND":
                v_cmd = -18.0
            else:
                err_z = self.target_alt_cm - rel_cm
                if abs(err_z) <= 5.0:
                    v_cmd = 0.0
                else:
                    v_cmd = float(np.clip(err_z, -15.0, 20.0)) if rel_cm >= 6.0 else 30.0
            if abs(alt_cm - self.alt_target_cm) < 30.0:
                self.alt_target_cm += v_cmd * dt
            e_z = self.alt_target_cm - alt_cm
            p_z = e_z * (30.0 * 0.005)
            self.alt_i = float(np.clip(self.alt_i + e_z * (30.0 * 0.002) * dt, -150.0, 150.0))
            d_z = (v_cmd - self.kf_u.x1) * (30.0 * 0.01)
            f_z = v_cmd * 0.1
            cos_t = max(0.5, math.cos(math.radians(imu.roll_deg)) * math.cos(math.radians(imu.pitch_deg)))
            pwm_off = (p_z + self.alt_i + d_z + f_z + (c.ap_hover_throttle - 1000.0)) / cos_t
            pwm = float(np.clip(1000.0 + pwm_off, 1100.0, 1900.0))
            thr_out = float(np.clip((pwm - 1050.0) / 950.0, 0.0, 1.0))
        else:
            self.alt_active = False

        # 6. Betaflight POS HOLD (exact autopilot_multirotor.c math)
        if poshold_on:
            if not self.pos_active:
                self.pos_active = True
                self.target_e = self.kf_e.x0
                self.target_n = self.kf_n.x0
                self.dist_i_e = self.dist_i_n = 0.0
                self.prev_ve = self.kf_e.x1
                self.prev_vn = self.kf_n.x1

            sticks_active = abs(rc_roll_stick) > 0.05 or abs(rc_pitch_stick) > 0.05
            kp = c.ap_position_p * 0.0015
            ki = c.ap_position_i * 0.00015
            kd = c.ap_position_d * 0.003
            ka = c.ap_position_a * 0.0006

            if sticks_active:
                yw = math.radians(imu.yaw_deg)
                sp_p = rc_pitch_stick * 150.0
                sp_r = rc_roll_stick * 150.0
                tv_n = sp_p * math.cos(yw) - sp_r * math.sin(yw)
                tv_e = sp_p * math.sin(yw) + sp_r * math.cos(yw)
                self.target_e = self.kf_e.x0
                self.target_n = self.kf_n.x0
                de_e = (tv_e - self.kf_e.x1) * 0.5
                de_n = (tv_n - self.kf_n.x1) * 0.5
            else:
                tv_e = tv_n = 0.0
                de_e = self.target_e - self.kf_e.x0
                de_n = self.target_n - self.kf_n.x0
                self.dist_i_e = float(np.clip(self.dist_i_e + de_e * dt, -2000.0, 2000.0))
                self.dist_i_n = float(np.clip(self.dist_i_n + de_n * dt, -2000.0, 2000.0))

            acc_e = (self.prev_ve - self.kf_e.x1) * 100.0
            acc_n = (self.prev_vn - self.kf_n.x1) * 100.0
            self.prev_ve = self.kf_e.x1
            self.prev_vn = self.kf_n.x1

            noisy_e = self.pos_lpf_e.apply(de_e * kp + acc_e * ka + tv_e * kd)
            noisy_n = self.pos_lpf_n.apply(de_n * kp + acc_n * ka + tv_n * kd)
            sum_e = self.dist_i_e * ki - self.kf_e.x1 * kd + noisy_e
            sum_n = self.dist_i_n * ki - self.kf_n.x1 * kd + noisy_n

            yw = math.radians(imu.yaw_deg)
            pitch_cmd = sum_n * math.cos(yw) + sum_e * math.sin(yw)
            roll_cmd = sum_e * math.cos(yw) - sum_n * math.sin(yw)
            mag = math.hypot(roll_cmd, pitch_cmd)
            if mag > c.ap_max_angle:
                roll_cmd *= c.ap_max_angle / mag
                pitch_cmd *= c.ap_max_angle / mag
            self.ap_roll = roll_cmd
            self.ap_pitch = pitch_cmd
        else:
            self.pos_active = False
            self.ap_roll = 0.0
            self.ap_pitch = 0.0

        return thr_out, self.ap_roll, self.ap_pitch, angle_mode, armed
