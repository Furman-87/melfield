# Melfield Autopilot v2 — System Architecture

## 1. Architectural Strategy

Instead of fighting Betaflight from a 57600-baud SoftwareSerial ESP8266 over simulated RC sticks, **Melfield Autopilot v2** runs a single, deterministic, 6-DOF-verified **C11 flight core** natively on the `DAKEFPVF722` (STM32F722) right next to the 8 kHz IMU and 115200 UART4 sensor bus, while the ESP companion acts as a clean mission/mesh/laser coordinator sending direct 3D setpoints over MSP.

```mermaid
flowchart LR
    Station["station_v2.py / 04-swarm UI"] <-->|ESP-NOW Mesh| ESP["Companion ESP8266 / ESP32\n(mission, failsafe, laser interlock)"]
    ESP -->|"MSP 197 SET_TARGET (direct 3D)\nMSP 200 RC (centered sticks!)"| FC["DAKEFPVF722 (Betaflight 2026.6.2 + C11 Core)"]
    FC -->|"MSP 199 POSITION (18B)\nMSP 198 DIAG (16B)"| ESP
    Sensor["Matek 3901-L0X / MTF-01\n(UART4 MSPv2 115200)"] -->|"Event-driven RF & Flow"| EKF["500 Hz Gyro Int +\n3-State ENU EKF"]
    IMU["MPU6500 IMU\n(500 Hz Gyro/Acc)"] --> EKF
    EKF --> CTRL["S-Curve Traj +\nCascaded P-pos / PI-vel / Alt"]
    CTRL -->|"angleTarget & throttle"| PID["Tuned 10-inch Inner\nANGLE + Rate PID + DShot300"]
    ESP -->|"D1 / GPIO5 (Interlocked)"| Laser["Laser Head"]
```

## 2. Core Algorithms (`core/`)

### 2.1 Event-Driven Gyro-Integrated 3-State ENU EKF (`melfield_ekf.c`)
1. **Exact Window-Integrated Gyro De-Rotation**:
   - At 500 Hz (`imuUpdateAttitude`), body roll and pitch rates are integrated over `[t_prev_flow, t_now_flow]`.
   - When a new optical flow packet arrives, the exact window average $\bar{\omega}_x, \bar{\omega}_y$ is subtracted from sensor-rotated flow rates — **0 ms gyro-delay mismatch** regardless of whether the sensor runs at 10 Hz (Matek 3901-L0X) or 100 Hz (MTF-01).
2. **Exact Midpoint-to-Now Acceleration Moment Compensation**:
   - Integrating sensors like PMW3901 report the *window-averaged* velocity over `[t - Δt, t]`, introducing a `50 ms` half-window lag at 10 Hz.
   - Using integration by parts, $\;v(t) - \bar{v} = \frac{1}{\Delta t}\int_0^{\Delta t} \tau\,a(\tau)\,d\tau\;$, accumulated at 100 Hz from bias-corrected ENU acceleration. Adding this term brings effective velocity lag down to **~20–30 ms** (vs `270–480 ms` in legacy Betaflight!).
3. **3-State `[pos, vel, acc_bias]` Joseph-Form KF per ENU Axis**:
   - State vector $x = [p,\; v,\; b_a]^T$ continuously learns static accelerometer/attitude bias online (`±150 cm/s²` range) while keeping covariance strictly symmetric positive-definite via Joseph-form updates.
   - **Event-driven updates**: Each optical flow and rangefinder packet updates the EKF **exactly once** (eliminating 100 Hz stale-sample hammering), guarded by a 4-sigma Mahalanobis outlier gate (with graceful re-lock after consecutive rejections) and 5-sample median LiDAR de-spiking.
   - **Ground zero-velocity anchor**: While on legs (`IDLE`, `SPOOL`, `TOUCHDOWN`), XY states stay anchored at `(0, 0, 0)` so floor vibration and `-2.2°` leg tilt never corrupt the origin.

### 2.2 Jerk-Limited S-Curve 3D Trajectory Generator (`melfield_traj.c`)
- Synchronized 2D straight-line motion along `(start -> target)` with bounded velocity (`45 cm/s`), acceleration (`90 cm/s²`), and jerk (`380 cm/s³`).
- Exact jerk-aware braking envelope $d_{\text{stop}}(v) = \frac{v^2}{2 a_{\text{eff}}} + \frac{1}{2} v \tau_j$ plus smooth linear terminal ramp delivers crisp stops with minimal overshoot.
- Provides coherent `(ref, vref, aref)` feedforward directly into the horizontal and vertical loops.

### 2.3 Cascaded Position/Velocity/Altitude Controller & State Machine (`melfield_ctrl.c`)
- **Horizontal Loop**:
  $$v_{\text{cmd}} = v_{\text{ref}} + \operatorname{clamp}\big(k_{p,p}(p_{\text{ref}} - \hat{p})\big), \quad a_{\text{des}} = a_{\text{ref}} + k_{p,v}(v_{\text{cmd}} - \hat{v}) + I_v + k_d v_{\text{cmd}}$$
  - Deadbeat damping (`kp_pos = 1.5`, `kp_vel = 4.2`, $\zeta \approx 0.84$), yaw-rotated into body frame and mapped via exact physics $\theta = \operatorname{atan2}(a_{\text{fwd}}, g)$, $\phi = \operatorname{atan2}(a_{\text{right}}, g)$, circularly limited to `12°` (`4°` below `10 cm` AGL during landing).
  - Move-transient I-term softening (`0.15×` during active S-curve accel/brake) prevents arrival windup.
- **Vertical Loop**:
  - Nonlinear thrust-curve inversion $u = u_{\text{hover}} \big(\frac{1 + a_{z,\text{des}}/g}{\cos\phi\cos\theta}\big)^{1/\gamma}$ ($\gamma = 1.55$) with online `hover_u_adapt` learning during calm hover.
- **Anti-Windup Flight State Machine**:

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> SPOOL : TAKEOFF (preflight=0, armed)
    SPOOL --> LIFTOFF : 0.50 s ACRO spool (inner I=0!)
    LIFTOFF --> CLIMB : AGL >= 8 cm (XY locked at 0,0)
    LIFTOFF --> TOUCHDOWN : tilt > 16 deg or timeout 1.5 s (ABORT)
    CLIMB --> HOVER : Z traj done & |err| <= 6 cm
    HOVER --> MOVE : MOVE_TO (S-curve)
    MOVE --> HOVER : arrived (|err| <= 5 cm)
    HOVER --> LAND : LAND / deadman timeout
    MOVE --> LAND : LAND / deadman timeout
    LAND --> TOUCHDOWN : AGL <= 4.5 cm still OR acc_z > 1.38g
    HOVER --> EMERG_LAND : EMERG_LAND (level blind descent)
    EMERG_LAND --> TOUCHDOWN : impact / AGL <= 4 cm / 6 s
    TOUCHDOWN --> IDLE : instant disarm
```

## 3. MSP Binary Protocol (`core/include/melfield_protocol.h`)

Uses unused Betaflight 2026.6.2 IDs **`197–199`** (explicitly avoiding `208 = MSP_RESET_CONF` and `209 = MSP_SET_WP`!).

| MSP ID | Direction | Size | Contents |
|---|---|---|---|
| `197` (`MSP_MELFIELD_SET_TARGET`) | ESP → FC | 12 B | `cmd_mode`, `seq`, `target_n_cm`, `target_e_cm`, `target_alt_cm`, `max_vel_cms`, `target_yaw_deg` |
| `198` (`MSP_MELFIELD_DIAG`) | FC → ESP | 16 B | `acc_bias_n/e/u`, `rf_raw_cm`, `flow_dt_ms`, `flow_reject_cnt`, `pos_err_cm`, `preflight_mask` |
| `199` (`MSP_MELFIELD_POSITION`) | FC → ESP | 18 B | Legacy 10 B (`pos_n/e`, `vel_n/e`, `flags`, `trust_xy`) + Extended 8 B (`agl_cm`, `vel_u`, `ap_phase`, `flow_quality`, `hover_thr_pwm`) |

## 4. Defense-in-Depth Safety Interlocks
1. **Preflight Gate**: Blocks takeoff if LiDAR unhealthy/out-of-range (`5..60 cm`), optical flow unhealthy, tilt `> 8°`, or `hover_u` out of bounds.
2. **Human Stick Override**: Deflecting roll or pitch sticks `> 15%` immediately cancels FC autonomous mode and returns manual control.
3. **Ground-Tip Abort**: Tilt `> 16°` before clearing `8 cm` AGL triggers instant disarm.
4. **Laser Fire Interlock**: Armed firing allowed ONLY when FC link is alive, `phase == HOVER`, `MF_FLAG_SETTLED` is locked (Schmitt hysteresis: enter `≤ 5 cm / ≤ 10 cm/s / ≤ 6°` for `0.25 s`, hold `≤ 7 cm / ≤ 14 cm/s / ≤ 8°`), `AGL ∈ [35, 250] cm`, tilt `≤ 10°`, and deadman heartbeat `< 0.7 s`.
5. **Deadman & Mesh Failsafe**: Heartbeat loss `> 1.8 s` or gateway loss `> 1.5 s` commands precision XY-held `LAND` → automatic touchdown disarm.
