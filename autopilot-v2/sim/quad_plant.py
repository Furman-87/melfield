"""Calibrated 6-DOF Quadrotor Physics Plant for Melfield 10-inch Laser Drone.

Physical parameters are identified directly from the December 2026 Blackbox
flight logs (DAKEFPVF722, ReadyToSky 3115 900KV, HQProp 10x5x3, ~2.8 kg AUW):
  - Hover throttle fraction: u_hover ~ 0.405 (TWR ~ 2.9-3.1 at nominal Vbat)
  - Resting ground sensor height: 22.5 cm (tall legs)
  - Resting leg/floor tilt: pitch = -2.2 deg, roll = +0.2 deg
  - Motor lag: tau_m ~ 30 ms
  - Battery sag: ~6% voltage drop from idle to hover
  - Ground effect: Cheeseman-Bennett thrust augmentation below ~1.5 * prop_diam
  - Inner Betaflight-style attitude (ANGLE) + rate (PID) loop with configurable
    gains so we can simulate both stock 5-inch PIDs (lag ~135 ms) and tuned
    10-inch PIDs (lag ~55 ms), including realistic I-term windup on the ground.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
import numpy as np

GRAVITY_MPS2 = 9.80665
GRAVITY_CMSS = 980.665


@dataclass
class QuadParams:
    mass_kg: float = 2.80
    arm_len_m: float = 0.27          # 10-inch X-frame half-diagonal
    prop_diam_m: float = 0.254       # 10 inch
    ixx: float = 0.048               # kg*m^2 (heavy 10" frame + laser payload)
    iyy: float = 0.052
    izz: float = 0.088
    hover_u: float = 0.405           # normalized motor command at 1g hover (nom Vbat)
    thrust_exp: float = 1.55         # T ~ u^1.55 (realistic BLDC+prop)
    motor_tau_s: float = 0.030       # 30 ms ESC + 10" rotor spin-up time constant
    drag_xy: float = 0.35            # N / (m/s) linear translational drag
    drag_z: float = 0.45
    sensor_height_m: float = 0.225   # Matek 3901-L0X height above floor on legs

    # Disturbances & imperfections (defaults match real 2026-12-14 logs!)
    floor_pitch_deg: float = -2.2    # resting pitch on legs (tail low)
    floor_roll_deg: float = 0.2      # resting roll on legs
    cg_offset_x_m: float = 0.004     # forward CG shift (m)
    cg_offset_y_m: float = -0.003    # left CG shift (m)
    yaw_motor_asym: float = 0.04     # CW vs CCW torque asymmetry (~+60..90 motor diff)
    vbat_nom_v: float = 35.3
    vbat_sag_per_u: float = 4.6      # ~1.9V drop at u=0.41 -> 33.4V
    vbat_sag_comp: bool = False      # Betaflight vbat_sag_compensation
    wind_e_mps: float = 0.0          # ambient horizontal wind (East, m/s)
    wind_n_mps: float = 0.0          # ambient horizontal wind (North, m/s)
    wind_gust_mps: float = 0.0       # random gust amplitude (m/s)
    ground_effect_strength: float = 0.14  # Cheeseman-Bennett extra thrust near floor

    # Inner FC attitude + rate loop tuning
    # Stock 5" defaults in 2026-12-14 logs: level_p=5.0 rad/s/rad -> ~135ms angle lag
    # Tuned 10" preset: level_p=9.5 rad/s/rad, tighter rate PID -> ~55ms angle lag
    level_p_gain: float = 5.0        # deg/s per deg error (BF level_p / 10)
    rate_kp: float = 0.14            # normalized torque per rad/s rate error
    rate_ki: float = 0.35            # integral torque per rad error
    rate_kd: float = 0.012           # derivative damping
    yaw_kp: float = 0.25
    yaw_ki: float = 0.30
    angle_i_limit: float = 0.35      # max motor differential from I-term
    max_rate_dps: float = 250.0
    zero_i_on_ground_acro: bool = True


@dataclass
class QuadState:
    pos_enu: np.ndarray = field(default_factory=lambda: np.zeros(3))     # [E, N, U] m (U=0 on legs)
    vel_enu: np.ndarray = field(default_factory=lambda: np.zeros(3))     # [vE, vN, vU] m/s
    roll_rad: float = 0.0                                                # +right wing down
    pitch_rad: float = 0.0                                               # +nose down
    yaw_rad: float = 0.0                                                 # CW from North (BF convention)
    omega_body: np.ndarray = field(default_factory=lambda: np.zeros(3))  # [gRoll(+R), gPitch(+noseDown), gYaw(+CCW)] rad/s
    motors: np.ndarray = field(default_factory=lambda: np.full(4, 0.055))
    rate_i: np.ndarray = field(default_factory=lambda: np.zeros(3))
    prev_omega: np.ndarray = field(default_factory=lambda: np.zeros(3))
    acc_specific_body: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, GRAVITY_MPS2]))
    vbat_v: float = 35.3
    on_ground: bool = True
    t_s: float = 0.0


def body_to_enu_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Rotation matrix mapping Body (X=Fwd, Y=Right, Z=Up) -> Earth (E, N, U).

    Sign conventions match Betaflight 2026.6.2:
      - roll > 0  => right wing down => +thrust projected toward Body +Right
      - pitch > 0 => nose down       => +thrust projected toward Body +Fwd
      - yaw > 0   => clockwise from North (0 = North, +pi/2 = East)
    """
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    # First rotate Body(F, R, U) by roll & pitch into leveled heading frame (F_h, R_h, U_h)
    # Check: thrust along Body +U = (0, 0, 1):
    #   pitch > 0 (nose down) tilts +U forward  -> F_h = +sin(pitch)*cos(roll)
    #   roll  > 0 (right down) tilts +U right   -> R_h = +sin(roll)
    #   U_h = cos(pitch)*cos(roll)
    r_rp = np.array([
        [cp,      sp * sr,  sp * cr],
        [0.0,     cr,      -sr     ],
        [-sp,     cp * sr,  cp * cr],
    ])
    # Wait: check +roll (right wing down) on vector (0, 0, 1):
    # With right-hand rule around Fwd (+X), +roll rotates +Right toward -Up and +Up toward +Right!
    # So (0, 0, 1) -> R_h = +sin(roll), U_h = +cos(roll)!
    r_rp = np.array([
        [cp,   0.0,  sp],
        [0.0,  1.0, 0.0],
        [-sp,  0.0,  cp],
    ]) @ np.array([
        [1.0,  0.0, 0.0],
        [0.0,   cr,  sr],
        [0.0,  -sr,  cr],
    ])
    # Now rotate leveled heading frame (F_h, R_h, U_h) to ENU (E, N, U) with CW yaw from North:
    #   F_h -> (sin(yaw), cos(yaw), 0)
    #   R_h -> (cos(yaw), -sin(yaw), 0)
    #   U_h -> (0, 0, 1)
    r_yaw = np.array([
        [sy,  cy, 0.0],
        [cy, -sy, 0.0],
        [0.0, 0.0, 1.0],
    ])
    return r_yaw @ r_rp


class QuadPlant:
    """6-DOF quadrotor plant stepped at dt = 0.002 s (500 Hz)."""

    def __init__(self, params: QuadParams | None = None, seed: int = 42, init_yaw_deg: float = 0.0):
        self.p = params or QuadParams()
        self.rng = np.random.default_rng(seed)
        self.state = QuadState()
        self.reset(init_yaw_deg=init_yaw_deg)
        self._gust_e = 0.0
        self._gust_n = 0.0

    def reset(self, init_yaw_deg: float = 0.0) -> None:
        self.state = QuadState(
            pos_enu=np.zeros(3),
            vel_enu=np.zeros(3),
            roll_rad=math.radians(self.p.floor_roll_deg),
            pitch_rad=math.radians(self.p.floor_pitch_deg),
            yaw_rad=math.radians(init_yaw_deg),
            omega_body=np.zeros(3),
            motors=np.full(4, 0.055),
            rate_i=np.zeros(3),
            prev_omega=np.zeros(3),
            acc_specific_body=np.array([0.0, 0.0, GRAVITY_MPS2]),
            vbat_v=self.p.vbat_nom_v,
            on_ground=True,
            t_s=0.0,
        )
        self._gust_e = 0.0
        self._gust_n = 0.0

    def _thrust_for_u(self, u: np.ndarray, vbat_v: float, agl_m: float) -> np.ndarray:
        """Per-motor thrust (N), scaled by hover calibration, Vbat, and ground effect."""
        u_clip = np.clip(u, 0.0, 1.0)
        v_scale = (vbat_v / self.p.vbat_nom_v) ** 1.35
        # At u = hover_u and nominal Vbat (with sag at hover!), 4 motors = m*g
        v_hov = self.p.vbat_nom_v - self.p.vbat_sag_per_u * self.p.hover_u
        v_hov_scale = (v_hov / self.p.vbat_nom_v) ** 1.35
        k_t = (self.p.mass_kg * GRAVITY_MPS2 / 4.0) / ((self.p.hover_u ** self.p.thrust_exp) * v_hov_scale)
        # Cheeseman-Bennett ground effect (height from rotor plane to floor)
        z_rotor = max(0.18, agl_m + self.p.sensor_height_m)
        r_prop = self.p.prop_diam_m * 0.5
        ge = 1.0 + self.p.ground_effect_strength * (r_prop / (2.0 * z_rotor)) ** 2
        return k_t * (u_clip ** self.p.thrust_exp) * v_scale * ge

    def step(
        self,
        dt: float,
        throttle_cmd: float,
        roll_target_deg: float,
        pitch_target_deg: float,
        yaw_rate_target_dps: float,
        angle_mode: bool = True,
        armed: bool = True,
        reset_i: bool = False,
    ) -> QuadState:
        """Advance plant by dt (recommended 0.002 s).

        throttle_cmd: normalized 0..1 motor collective (above idle 0.055)
        roll_target_deg: desired roll (+right wing down) if angle_mode else roll rate dps
        pitch_target_deg: desired pitch (+nose down) if angle_mode else pitch rate dps
        """
        s = self.state
        p = self.p

        if reset_i:
            s.rate_i[:] = 0.0

        # Smooth wind gust Ornstein-Uhlenbeck process
        if p.wind_gust_mps > 0.0:
            alpha_w = dt / 1.5
            self._gust_e += -alpha_w * self._gust_e + math.sqrt(2 * alpha_w) * p.wind_gust_mps * self.rng.standard_normal()
            self._gust_n += -alpha_w * self._gust_n + math.sqrt(2 * alpha_w) * p.wind_gust_mps * self.rng.standard_normal()

        if not armed:
            s.motors += (0.0 - s.motors) * min(1.0, dt / p.motor_tau_s)
            s.rate_i[:] = 0.0
        else:
            # 1. Outer angle loop (Betaflight pidLevel)
            if angle_mode:
                err_roll_deg = roll_target_deg - math.degrees(s.roll_rad)
                err_pitch_deg = pitch_target_deg - math.degrees(s.pitch_rad)
                sp_roll_dps = np.clip(err_roll_deg * p.level_p_gain, -p.max_rate_dps, p.max_rate_dps)
                sp_pitch_dps = np.clip(err_pitch_deg * p.level_p_gain, -p.max_rate_dps, p.max_rate_dps)
            else:
                sp_roll_dps = roll_target_deg
                sp_pitch_dps = pitch_target_deg

            sp_rad = np.array([
                math.radians(sp_roll_dps),
                math.radians(sp_pitch_dps),
                math.radians(yaw_rate_target_dps),
            ])

            # 2. Inner rate PID
            err = sp_rad - s.omega_body
            d_omega = (s.omega_body - s.prev_omega) / max(dt, 1e-6)
            s.prev_omega = s.omega_body.copy()

            # Zero I on low throttle in ACRO on ground (matches Betaflight anti-windup)
            if s.on_ground and not angle_mode and p.zero_i_on_ground_acro and throttle_cmd < 0.15:
                s.rate_i[:] *= max(0.0, 1.0 - 5.0 * dt)
            elif throttle_cmd > 0.05:
                s.rate_i[0] = float(np.clip(s.rate_i[0] + err[0] * p.rate_ki * dt, -p.angle_i_limit, p.angle_i_limit))
                s.rate_i[1] = float(np.clip(s.rate_i[1] + err[1] * p.rate_ki * dt, -p.angle_i_limit, p.angle_i_limit))
                s.rate_i[2] = float(np.clip(s.rate_i[2] + err[2] * p.yaw_ki * dt, -p.angle_i_limit, p.angle_i_limit))

            u_roll = p.rate_kp * err[0] + s.rate_i[0] - p.rate_kd * d_omega[0]
            u_pitch = p.rate_kp * err[1] + s.rate_i[1] - p.rate_kd * d_omega[1]
            u_yaw = p.yaw_kp * err[2] + s.rate_i[2]

            # Optional Betaflight vbat_sag_compensation
            u_coll = float(np.clip(throttle_cmd, 0.0, 1.0))
            if p.vbat_sag_comp and s.vbat_v > 10.0:
                u_coll *= (p.vbat_nom_v / s.vbat_v) ** 0.85

            # Quad X mixer (Betaflight Props In):
            # M1 (idx 0): Rear-Right  (CW)  -> +pitch(nose down), -roll(right down), +yaw(CCW body)
            # M2 (idx 1): Front-Right (CCW) -> -pitch,            -roll,             -yaw
            # M3 (idx 2): Rear-Left   (CCW) -> +pitch,            +roll,             -yaw
            # M4 (idx 3): Front-Left  (CW)  -> -pitch,            +roll,             +yaw
            u_base = 0.055 + 0.945 * u_coll
            u_cmd = np.array([
                u_base - u_roll + u_pitch + u_yaw,  # M1 RR CW
                u_base - u_roll - u_pitch - u_yaw,  # M2 FR CCW
                u_base + u_roll + u_pitch - u_yaw,  # M3 RL CCW
                u_base + u_roll - u_pitch + u_yaw,  # M4 FL CW
            ])
            u_cmd = np.clip(u_cmd, 0.055, 1.0)
            s.motors += (u_cmd - s.motors) * min(1.0, dt / p.motor_tau_s)

        # 3. Battery voltage under load
        mean_u = float(np.mean(s.motors))
        v_target = p.vbat_nom_v - p.vbat_sag_per_u * max(0.0, mean_u - 0.055)
        s.vbat_v += (v_target - s.vbat_v) * min(1.0, dt / 0.15)

        # 4. Forces & torques from 4 motors
        t_m = self._thrust_for_u(s.motors, s.vbat_v, s.pos_enu[2])
        total_thrust = float(np.sum(t_m))
        l_arm = p.arm_len_m / math.sqrt(2.0)

        # Roll torque (+right wing down): Left (M3+M4) - Right (M1+M2) + CG offset
        tau_roll = l_arm * ((t_m[2] + t_m[3]) - (t_m[0] + t_m[1])) + total_thrust * p.cg_offset_y_m
        # Pitch torque (+nose down): Rear (M1+M3) - Front (M2+M4) + CG offset
        tau_pitch = l_arm * ((t_m[0] + t_m[2]) - (t_m[1] + t_m[3])) + total_thrust * p.cg_offset_x_m
        # Yaw torque (+CCW): CW motors (M1+M4) produce CCW reaction torque; include mechanical asymmetry
        k_q = 0.025
        tau_yaw = k_q * ((t_m[0] + t_m[3]) - (t_m[1] + t_m[2])) - k_q * total_thrust * p.yaw_motor_asym

        # Rotational damping from props
        tau_roll -= 0.025 * s.omega_body[0]
        tau_pitch -= 0.025 * s.omega_body[1]
        tau_yaw -= 0.035 * s.omega_body[2]

        # 5. Translational dynamics in ENU
        r_b2e = body_to_enu_matrix(s.roll_rad, s.pitch_rad, s.yaw_rad)
        thrust_enu = r_b2e @ np.array([0.0, 0.0, total_thrust])
        v_air_e = s.vel_enu[0] - (p.wind_e_mps + self._gust_e)
        v_air_n = s.vel_enu[1] - (p.wind_n_mps + self._gust_n)
        drag_enu = np.array([-p.drag_xy * v_air_e, -p.drag_xy * v_air_n, -p.drag_z * s.vel_enu[2]])
        force_enu = thrust_enu + drag_enu + np.array([0.0, 0.0, -p.mass_kg * GRAVITY_MPS2])
        acc_enu = force_enu / p.mass_kg

        # 6. Realistic 4-leg ground contact & rocking physics!
        # Floor exerts upward normal force when z <= 0 and opposes rolling/pitching past floor plane,
        # while allowing partial lift of rear/front legs when thrust differential exceeds gravity moment!
        floor_r = math.radians(p.floor_roll_deg)
        floor_p = math.radians(p.floor_pitch_deg)
        leg_half = 0.16  # 16 cm leg stance half-width

        if s.pos_enu[2] <= 0.002 and (acc_enu[2] <= 0.05 or s.vel_enu[2] <= 0.0):
            # Weight still resting on floor (net downward force N_gnd >= 0)
            n_gnd = max(0.0, p.mass_kg * GRAVITY_MPS2 - thrust_enu[2])
            if n_gnd > 0.05:
                s.on_ground = True
                # Floor restoring torque resists tilting into the floor up to n_gnd * leg_half!
                # If rear motors push nose-down torque > n_gnd * leg_half, rear legs lift & drone pitches forward!
                max_gnd_tau = n_gnd * leg_half
                k_floor = 45.0
                c_floor = 3.5
                tau_gnd_r = np.clip(-k_floor * (s.roll_rad - floor_r) - c_floor * s.omega_body[0], -max_gnd_tau, max_gnd_tau)
                tau_gnd_p = np.clip(-k_floor * (s.pitch_rad - floor_p) - c_floor * s.omega_body[1], -max_gnd_tau, max_gnd_tau)
                tau_roll += tau_gnd_r
                tau_pitch += tau_gnd_p
                tau_yaw -= np.clip(25.0 * s.omega_body[2], -n_gnd * 0.12, n_gnd * 0.12)

                # Vertical ground reaction prevents sinking below z=0
                if s.pos_enu[2] <= 0.0 and acc_enu[2] < 0.0:
                    acc_enu[2] = 0.0
                    s.vel_enu[2] = max(0.0, s.vel_enu[2])
                    s.pos_enu[2] = 0.0
                # Coulomb + viscous floor friction (legs can slide when thrust is close to weight!)
                mu = 0.35
                f_horiz = math.hypot(force_enu[0], force_enu[1])
                f_fric_max = mu * n_gnd
                v_horiz = math.hypot(s.vel_enu[0], s.vel_enu[1])
                if v_horiz < 0.01 and f_horiz <= f_fric_max:
                    acc_enu[0] = 0.0
                    acc_enu[1] = 0.0
                    s.vel_enu[0] = 0.0
                    s.vel_enu[1] = 0.0
                elif v_horiz >= 0.01:
                    acc_enu[0] -= (f_fric_max / p.mass_kg) * (s.vel_enu[0] / v_horiz)
                    acc_enu[1] -= (f_fric_max / p.mass_kg) * (s.vel_enu[1] / v_horiz)
                else:
                    scale_f = max(0.0, (f_horiz - f_fric_max) / max(f_horiz, 1e-6))
                    acc_enu[0] *= scale_f
                    acc_enu[1] *= scale_f
            else:
                s.on_ground = False
        else:
            s.on_ground = False

        # Specific force measured by accelerometer in Body(F, R, U) frame: f_b = R^T * (a_enu - g_enu)
        # Note: Betaflight accBF uses FLU (F, Left, Up) => acc_y_flu = -acc_y_fru
        specific_enu = acc_enu - np.array([0.0, 0.0, -GRAVITY_MPS2])
        s.acc_specific_body = r_b2e.T @ specific_enu

        # Integrate kinematics
        s.vel_enu += acc_enu * dt
        s.pos_enu += s.vel_enu * dt
        if s.pos_enu[2] < 0.0:
            s.pos_enu[2] = 0.0
            if s.vel_enu[2] < 0.0:
                # Impact spike visible to accelerometer on touchdown!
                s.acc_specific_body[2] += min(15.0, abs(s.vel_enu[2]) * 18.0)
                s.vel_enu[2] = 0.0
                s.on_ground = True

        s.omega_body[0] += (tau_roll / p.ixx) * dt
        s.omega_body[1] += (tau_pitch / p.iyy) * dt
        s.omega_body[2] += (tau_yaw / p.izz) * dt

        # Euler angle kinematics (small/moderate angles)
        s.roll_rad += s.omega_body[0] * dt
        s.pitch_rad += s.omega_body[1] * dt
        # Betaflight yaw is CW-positive while gyro Z is CCW-positive
        s.yaw_rad = (s.yaw_rad - s.omega_body[2] * dt) % (2.0 * math.pi)

        # Clamp roll/pitch on ground to prevent interpenetration past +/-35 deg (tip-over)
        if s.on_ground:
            s.roll_rad = float(np.clip(s.roll_rad, math.radians(-35.0), math.radians(35.0)))
            s.pitch_rad = float(np.clip(s.pitch_rad, math.radians(-35.0), math.radians(35.0)))

        s.t_s += dt
        return s
