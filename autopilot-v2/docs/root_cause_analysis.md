# Forensic Root-Cause Analysis: Melfield 10-inch Laser Drone Instability

This report documents the exact physical and software causes of takeoff drift, lateral oscillation ("уносит влево/вправо/назад/вперёд"), pitch-over, and unsafe landings identified from the real December 2026 flight logs (`VLishchenko/melfield`) and upstream Betaflight `2026.6.2` source code.

## 1. Identified Hardware Baseline (From `btfl_001..020.bbl` & CLI Dumps)

| Parameter | Measured Value | Evidence Source |
|---|---|---|
| Frame / Props / Motors | 10" X-frame, ReadyToSky 3115 900KV, HQProp 10×5×3, BLHeli_S `DSHOT300` | `build.md`, `diff-all-2026-12-14.txt` |
| Flight Controller | `DAKEFPVF722` (STM32F722, MPU6500), Betaflight `2026.6.2` | Blackbox headers `btfl_010..020` |
| Optical Flow + LiDAR | **Matek 3901-L0X** (PMW3901 @ **10.0 Hz / 100.1 ms** + VL53L0X @ **~30 Hz**, indoor max ~1.2 m) on UART4 MSPv2 115200 | `btfl_001/002` `DEBUG_OPTICALFLOW` |
| Companion | NodeMCU ESP8266 on UART1 SoftwareSerial 57600 (`feature RX_MSP`) | `04-swarm/src/scout_fc.h` |
| Hover Collective | `u_hover = 0.402–0.415` (`motor_avg = 852–877`, `ap_hover_throttle ≈ 1405–1415`) | `btfl_011..020` airborne hover |
| Resting Sensor Height | `surfaceRaw = 22–23 cm` (tall landing legs) | `btfl_011..020` pre-liftoff |
| Resting Floor Tilt | `roll = +0.2..+0.5°`, **`pitch = -1.9°..-2.5°`** (tail low on legs) | `btfl_016/019/020` IMU quaternions |
| Battery Telemetry | `35.3 V` idle → `33.1–33.5 V` hover (`vbat_scale = 160`, verify with multimeter!) | `btfl_016/019` `vbatLatest` |
| Mechanical Yaw Trim | `CW(M1+M4) − CCW(M2+M3) = +56..+95` motor units (`axisI[yaw] ≈ +25`) across all flights | `btfl_011..020` motor channels |
| Gyro FFT Spectrum | Frame wobble `3.3–5.8 Hz` (`3–6 dps`), motor fundamental `115–123 Hz`, 3-blade pass `345–360 Hz` | `btfl_016` airborne gyro FFT |

---

## 2. All 9 Proven Root Causes

### Root Cause 1 (CRITICAL): 610 ms Stale Gyro De-Rotation Bug in Betaflight
- **Location**: `src/main/drivers/rangefinder/rangefinder_lidarmt.c:153` (`dev->gyroSampleDelay = 7;`) and `src/main/sensors/opticalflow.c:191-211`.
- **Mechanism**: Betaflight assumes an MTF-01 sending optical flow at **100 Hz (10 ms)**, so a 7-slot gyro ring buffer represents ~60 ms delay. However, the installed **Matek 3901-L0X** emits optical flow at **10.0 Hz (100.1 ms)**! Because Betaflight only advances the gyro ring buffer when a *new* flow packet arrives, it subtracts the gyroscope rate from **610 ms ago** (`t = 7.87 s: gY = +209` → `t = 8.48 s: BF_delGY = +208` proved directly in `btfl_001.bbl`).
- **Effect**: When the quad tilts to stop drift, de-rotation fails at `t = 0` (making tilt look like opposite horizontal velocity), then injects a massive opposite phantom velocity spike **610 ms later**. In `btfl_016.bbl`, roll gyro rate correlates negatively with raw flow velocity (`r = -0.751`), creating a textbook positive-feedback limit cycle (`0.35–0.82 Hz`, `±22°`).
- **Secondary bug in same function**: `opticalflow.c:201` erroneously rotates `delayedGyroRaw` by `applySensorRotation()` — body gyro is already in body frame and must NOT be rotated by sensor mounting orientation.

### Root Cause 2 (CRITICAL): 10× Mis-Timed PT2 Optical Flow Low-Pass Filter
- **Location**: `src/main/sensors/opticalflow.c:155` (`pt2FilterGain(flowCutoffHz, dev.delayMs / 1000.0f)`).
- **Mechanism**: The PT2 gain is computed using `delayMs = 10 ms` (100 Hz), while `applyLPF()` runs only when new Matek packets arrive at **10 Hz (100 ms)**. Thus every CLI cutoff is **10× lower than configured**:
  - Default `opticalflow_lpf = 100` (1.0 Hz) → actual **0.10 Hz** (~1.6 s lag!).
  - Tuned `opticalflow_lpf = 1000` (10 Hz) → actual **1.0 Hz** (~280 ms phase lag!).
  - Raising to `3000` in `btfl_020` reduced LPF lag only to expose Root Cause #1 at full amplitude → **34.7° roll crash**.
- **Bonus driver bug**: `rangefinder_lidarmt.c:171` used `rfFresh <= 5000 * delayMs` (`50 ms`), falsely flagging valid 30 Hz VL53L0X packets (33–60 ms jitter) as `OPTICALFLOW_HARDWARE_FAILURE`.

### Root Cause 3 (CRITICAL): 100 Hz Stale-Sample KF Hammering + Missing Accel Bias State
- **Location**: `src/main/flight/position_estimator.c:494-563`.
- **Mechanism**: `feedOpticalFlowMeasurements()` executes at **100 Hz** (`TASK_ALTITUDE_RATE_HZ`) without checking whether `flow->timeStampUs` changed. Every single 100 ms Matek packet is fused **10 consecutive times**, artificially crushing velocity covariance `P[1][1]` by ~10× so the filter ignores zero-lag IMU accelerometer prediction. Furthermore, Betaflight's 2-state `[pos, vel]` KF has **no accelerometer bias state**, so a static 1–2° accelerometer/level bias injects continuous `17–35 cm/s²` drift.
- **Measured result**: Velocity estimation lag in `btfl_016/017` was **320–480 ms** (linear regression fit `R² = 0.974`, scale factor `c_v = +1.13` vs `400`, proving true Matek 3901-L0X scale is **`~440 counts/rad`**).

### Root Cause 4: Total Position-Loop Phase Lag > 270°
- Summing phase delays around the closed loop:
  - Flow + mis-timed PT2 LPF + hammered KF: `~350 ms`
  - `posNoisyPidsLpf` (3 Hz PT3 in `autopilot_multirotor.c:219`): `~140 ms`
  - Stock 5" inner PIDs (`level_p = 50`, low rate P/I on heavy 10" inertia): `~140 ms`
  - **Total lag ≈ 630 ms** → at `0.5 Hz` this is `113°` of pure transport lag on top of `180°` double-integrator plant phase = **> 290° total phase lag** (guaranteed sustained oscillation).

### Root Cause 5 (TAKEOFF KILLER): Ground-Spool I-Term Windup & Forward Pitch-Over
- **Location**: `04-swarm/src/autopilot.h:759-765` and `scout_fc.h:354`.
- **Mechanism**: During the 1.1 s ground `SPOOL` phase, the drone sits on `-2.2°` tail-low legs while both `ANGLE` and `POS HOLD` are already switched ON. Betaflight's inner angle+rate PID desperately tries to pitch the nose down to `0°` against the immovable floor, winding `axisI[pitch]` up to **`+66..+81`** and surging rear motors (`M1, M3 = 820–950`) against front motors (`M2, M4 = 325–516`).
- **Effect**: The instant collective thrust nears `m·g`, the rear legs lift first and pitch the quad violently forward (`+1.4°..+7.8°`), sliding sideways off the floor while `POS HOLD` locks a corrupted ground anchor. Low `alt_hold_climb_rate = 3` (`30 cm/s`) then traps the drone inside turbulent ground effect.

### Root Cause 6: Dual-Controller Fighting (ESP `holdPoint()` vs Betaflight `POS HOLD`)
- **Location**: `04-swarm/src/autopilot.h:282-301`.
- **Mechanism**: Whenever horizontal drift exceeded 25 cm, the ESP8266 injected RC pitch/roll sticks to "help" return to origin. That deflected RC sticks past `pos_hold_deadband`, flipping Betaflight's internal `POS HOLD` from `ANCHOR_HOLD (st=3)` to `ANCHOR_OFF (st=28)` and wiping the hold anchor — directly causing the **±28° pitch oscillation** in `btfl_019.bbl`.

### Root Cause 7: Stock 5-inch PIDs on Heavy 10-inch Inertia + No Voltage Sag Compensation
- Stock 5" PIDs (`p_roll=45, p_pitch=47, level_p=50`) are significantly under-damped and sluggish on a 2.8 kg 10" quad with `3115 900KV` motors; `vbat_sag_compensation = 0` allows ~6% hover voltage sag to shift collective authority mid-flight.

### Root Cause 8: Unsafe Landing Logic & 5V BEC Brownout
- `kLand` kept Betaflight `POS HOLD` active all the way onto the floor (causing ground-contact tip-over in `2026-12-14_163348_02.csv`) and stalled around 40 cm AGL under battery sag.
- On `btfl_019`, high motor current surge (`1558`) triggered an ESP8266 power-rail brownout reboot mid-flight (`bootReason = 1`).

### Root Cause 9: Hardware Link & Sensor Ceilings
- **VL53L0X ceiling**: ~1.2 m indoor maximum (safe autonomous flight ceiling capped at `95 cm` on Matek 3901-L0X; `250 cm` with MTF-01 upgrade).
- **ESP8266 SoftwareSerial 57600 baud**: Limits MSP telemetry rate; solved immediately by packing all pose/AGL/phase/quality/hover data into a single 18-byte `MSP_MELFIELD_POSITION (199)` packet, with a drop-in `esp32_laser` HardwareSerial2 115200 build path ready.
