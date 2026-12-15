# Melfield Autopilot v2 (10" Laser Drone)

Production-ready, 6-DOF SIL-verified stabilization and precision-positioning autopilot for the **Melfield 10-inch laser drone** (`DAKEFPVF722` + **Matek 3901-L0X** / optional **MicoAir MTF-01** + **NodeMCU ESP8266** / optional **ESP32**).

Directly engineered from a forensic analysis of the real December 2026 Blackbox logs (`btfl_001..020.bbl`) and flight telemetry in [`VLishchenko/melfield`](https://github.com/VLishchenko/melfield), eliminating all 9 proven root causes of takeoff pitch-over, lateral drift, and hover oscillation.

---

## Key Problems Solved

| Legacy Failure (Dec 2026 Logs) | Root Cause Proven in Logs & Betaflight Source | Melfield Autopilot v2 Fix |
|---|---|---|
| Violent forward pitch-over & rear-motor surge (`M1,M3 = 950` vs `M2,M4 = 325`) during spool | `ANGLE + POS HOLD` active on `-2.2°` tilted legs during 1.1 s spool winds `axisI[pitch]` to `+81` | Anti-windup ground `SPOOL` in ACRO with `pidResetIterm()` + decisive `LIFTOFF` punch out of ground effect |
| Sustained `±22°` lateral oscillation & `30–50 cm` drift (`btfl_016/019`) | `gyroSampleDelay=7` subtracts **610 ms stale gyro** on 10 Hz Matek 3901-L0X (`opticalflow.c:191`) | Exact **500 Hz window-integrated gyro de-rotation** over `[t_prev, t_now]` (0 ms mismatch) |
| `270–480 ms` velocity estimate lag | `opticalflow_lpf` 10× mis-timed (`10 ms` gain at `100 ms` rate) + 100 Hz KF hammering stale packet 10× + no acc-bias state | Event-driven once-per-packet **3-state `[pos, vel, acc_bias]` Joseph-form EKF** + exact midpoint acceleration moment compensation (**20–30 ms lag**) |
| `±28°` pitch swings during hold (`btfl_019`) | ESP `holdPoint()` RC stick injection fought Betaflight `POS HOLD` (`ANCHOR_HOLD -> ANCHOR_OFF`) | Direct 3D ENU setpoints via `MSP_MELFIELD_SET_TARGET (197)` with RC sticks centered (`1500`) |
| Landing tip-over & 40 cm stall | `POS HOLD` stayed active on floor contact + uncompensated battery sag | XY-held precision descent, `4°` low-AGL tilt cap, level final 6 cm, multi-criteria touchdown + instant disarm |
| Unsafe laser shots on unstable hover | Old interlock checked only `kHover` + `tilt <= 12°` | Requires `HOVER` + FC `MF_FLAG_SETTLED` (Schmitt lock `≤ 5 cm / ≤ 10 cm/s / ≤ 6°`) + `AGL ∈ [35, 250] cm` + `tilt ≤ 10°` |

---

## Repository Structure

```text
melfield-autopilot/
├── core/                         # Portable MISRA-clean C11 autopilot core (shared by FC & 6-DOF SIL)
│   ├── include/
│   │   ├── melfield_protocol.h   # MSP 197 (SET_TARGET), 198 (DIAG), 199 (18B POSITION)
│   │   ├── melfield_ekf.h        # 500 Hz gyro-integrated + midpoint-compensated 3-state ENU EKF
│   │   ├── melfield_traj.h       # Jerk-limited S-curve 3D trajectory generator
│   │   └── melfield_ctrl.h       # Deadbeat cascaded P-pos / PI-vel / Alt controller + state machine
│   ├── src/                      # C11 implementation + flat C ABI (melfield_c_api.c)
│   ├── tests/test_core.c         # Unit tests compiled with -Wall -Wextra -Werror -fsanitize=address,undefined
│   └── build/                    # Compiled libmelfield_ap.so & melfield_ap.dll
├── fc-betaflight/                # Betaflight 2026.6.2 firmware for DAKEFPVF722 (STM32F722)
│   ├── patches/                  # 4 clean git patches against upstream tag 2026.6.2
│   ├── cli/                      # Tuned 10-inch CLI presets (Matek 3901-L0X & MTF-01)
│   ├── build/                    # Ready-to-flash .hex binaries + SHA256SUMS.txt
│   ├── build_hex.sh              # Reproducible Docker firmware build script
│   └── Dockerfile.builder        # Ubuntu 24.04 + gcc/mingw/arm-none-eabi-gcc toolchain
├── companion-esp/                # PlatformIO companion firmware (100% 04-swarm ESP-NOW compatible)
│   ├── platformio.ini            # Envs: nodemcu_laser (ESP8266), esp32_laser (ESP32), wrover_scout, gateway
│   ├── src/                      # main.cpp, fc_msp.h, autopilot_mission.h, laser_link.h, laser/
│   └── test/test_mission.cpp     # Native C++17 unit tests (preflight, failsafe, laser interlocks)
├── sim/                          # Calibrated 6-DOF digital twin & automated SIL test suite
│   ├── quad_plant.py             # 6-DOF rigid body + 4-leg tilted-floor contact + Vbat sag + inner PID
│   ├── sensors.py                # Matek 3901-L0X (10 Hz) & MTF-01 (100 Hz) + vibrating MPU6500
│   ├── legacy_bf_model.py        # Faithful replica of buggy BF 2026.6.2 + legacy autopilot.h
│   ├── c_autopilot_bridge.py     # Python ctypes bridge driving compiled C11 core DLL
│   ├── run_validation.py         # 5-scenario validation + comparison plots in docs/plots/
│   ├── run_monte_carlo.py        # 100-trial randomized 6-DOF stress test
│   └── tests/test_sil.py         # Automated pytest SIL verification suite
├── tools/
│   ├── blackbox_audit.py         # Automated .bbl flight log health & defect auditor
│   ├── station_v2.py             # Upgraded ground station CLI + CSV logger (04-swarm compatible)
│   └── apply_to_melfield_repo.py # Safe dry-run sync helper into VLishchenko/melfield
└── docs/
    ├── root_cause_analysis.md    # Quantitative forensic breakdown of Dec 2026 logs
    ├── autopilot_architecture.md # Estimator, controller, protocol & safety design
    ├── flight_test_playbook_ru.md# Step-by-step Russian bench, calibration & tethered flight guide
    └── plots/                    # Generated 6-DOF comparison plots & JSON metrics
```

---

## Verified Results (6-DOF SIL & Hardware Firmware Builds)

### 1. Direct Comparison vs Legacy Stack (`sim/run_validation.py`, -2.2° floor + IMU bias + wind)
| Metric | Legacy BF 2026.6.2 + `autopilot.h` | Melfield Autopilot v2 (C11 Core) | Improvement |
|---|---:|---:|---|
| Ground spool rear–front motor surge | `0.0992` (forward pitch-over) | **`0.0022`** | **45× lower** |
| Max horizontal drift (takeoff + hover) | `42.6 cm` | **`4.9 cm`** | **8.7× tighter** |
| Settled hover RMS error | Oscillates `±22°` | **`3.41 cm`** (`3.4°` max tilt) | **6.4× calmer** |
| Velocity estimate lag (10 Hz Matek) | `270 ms` (real logs `320–480 ms`) | **`60 ms`** (`20–30 ms` dynamic) | **4.5–9× faster** |
| Return-home error after 4-point laser square | N/A | **`1.29 cm`** (`100%` laser-settled lock) | — |
| Clean landing max tilt | Tip-over | **`2.20°`** (auto-disarm in `4.6 s`) | — |
| 0.6 s flow blackout + 1.2 m/s gust + yaw=135° | Crashes | **`2.77 cm`** post-recovery, `8.25°` max tilt | — |
| MTF-01 outdoor upgrade (1.8 m AGL, 2.5 m/s wind) | N/A | **`6.64 cm`** after 112 cm move | — |

### 2. 100-Trial Randomized 6-DOF Monte Carlo (`sim/run_monte_carlo.py`)
Simultaneous randomization of mass (`2.3–3.4 kg`), ±8% wrong `hover_u`, ±4° floor slope, ±12 mm CG, ±1.8° IMU bias, ±18% optical flow scale error, 0–12% dropouts, 1.5 m/s wind+gusts, arbitrary yaw `0–360°`, and 20% sluggish stock 5" PIDs:
- **Pass rate:** **`100 / 100` (`100.0%`)**, 0 crashes, 0 tip-overs, 100/100 clean auto-disarm
- **Takeoff lateral drift:** p50 `7.90 cm` | p95 `11.72 cm` | max `14.24 cm`
- **Hover RMS error:** p50 `4.19 cm` | p95 `7.87 cm` | max `8.53 cm`
- **Altitude RMS error:** p50 `2.88 cm` | p95 `5.45 cm` | max `6.55 cm`
- **Peak flight tilt:** p50 `8.32°` | p95 `12.40°` | max `14.17°`

### 3. Compiled Firmware Artifacts & Verification Gates
- **C11 Core Unit Tests (`-Wall -Wextra -Werror -Wpedantic -fsanitize=address,undefined`):** `6/6 PASS`
- **Companion C++17 Mission & Laser Interlock Tests (`-Werror -fsanitize=address,undefined`):** `4/4 PASS`
- **6-DOF SIL `pytest` Suite (`sim/tests/test_sil.py`):** `5/5 PASS`
- **Betaflight 2026.6.2 `DAKEFPVF722` (STM32F722) `.hex` builds** (`Flash 91.85%`, `DTCM 52.60%`, `SRAM1 32.24%`, 5/5 patches verified with clean `git apply` on tag `2026.6.2`):
  - Matek 3901-L0X (Flight #1 tuned): `betaflight_2026.6.2_DAKEFPVF722_melfield_ap_v2_matek3901.hex` (`SHA256: fb8b7c808bd243ea88dd5730aea747875f73631b0f69c065a0d490da8ff361e6`)
  - MicoAir MTF-01: `betaflight_2026.6.2_DAKEFPVF722_melfield_ap_v2_mtf01.hex` (`SHA256: e05ab643f1f6f252d9007b83db97cfcae0b2e49037f2068f071cfa54c8a39192`)
- **PlatformIO Companion Builds (0 warnings):** `nodemcu_laser` (ESP8266, RAM 39.9% / Flash 28.8%), `esp32_laser` (ESP32, RAM 13.6% / Flash 59.8%), `wrover_scout`, `gateway`.

---

## Live Hardware Bring-Up & Field Tuning Log (2026-12-15)

### Bench Bring-Up & Sensor Verification (`DAKEFPVF722` + Matek 3901-L0X + NodeMCU `02` + GW `78`)
- **6S Battery Voltage Calibration:** Calibrated `vbat_scale = 110` against ToolkitRC M7 (`24.29 V`, 6S balanced `4.055–4.060 V/cell`; previously read `35.27 V / 9S` on board-default `vbat_scale = 160`).
- **Live Matek 3901-L0X Hand Test (`MSP 198 / 199` + `DEBUG_OPTICALFLOW`):**
  - Confirmed `preflight_mask = 0x00 (ALL_OK)`, `flow_dt = 100 ms (10 Hz)`, `rf_raw` smooth `24 → 79 cm`, `flow_q = 45–57%`, `flow_rej = 0`.
  - Confirmed axis polarities (`+Y` forward, `-X` right) and **`83–95%` gyro de-rotation cancellation** at calibrated Matek scale `440 counts/rad`.

### Flight #1 (`2026-12-15_091151_02.csv`, 35 cm takeoff) & Post-Flight Fixes
- **Verified win:** Anti-windup ACRO `SPOOL -> LIFTOFF` produced a razor-straight liftoff (`roll = +0.1°`, `pitch = +0.1°`, lateral drift `1 cm` at `alt 4–12 cm`).
- **Root causes identified & fixed for Flight #2 (patch `05-flight1-ekf-and-10in-gain-tuning.patch`):**
  1. **Hardware vibration isolation:** Installed **rubber vibration-damping grommets under the `DAKEFPVF722` flight controller stack** to isolate the MPU6500 from 10-inch 3115/3-blade vibrations.
  2. **Accelerometer LPF & sanity clamp:** Restored `acc_lpf_hz = 10` (eliminates `acc_z` vibration aliasing down to `0.341 g` observed at `acc_lpf_hz = 100`) and added `±350 cm/s²` linear acceleration sanity clamping in `melfield_ekf.c`.
  3. **Velocity-only EKF position teleport guard (`K[0] <= 0.06 s`):** Bounded position-from-velocity Kalman gain `K[0]` to the physical half-window of 10 Hz optical flow so single-frame innovations cannot jump position (`-7 → -28 cm` jump eliminated), and zeroed ground vertical bias on `on_ground`.
  4. **Calm 10-inch heavy-quad gains & real hover throttle:** Tuned `kp_pos = 1.05`, `kp_vel = 2.35`, `ki_vel = 0.75`, `max_tilt_deg = 8.0°` (Monte Carlo: `0/100` tip-overs, p50 peak tilt `6.35°`, `ctrl_hover_rms` `3.98 cm`), updated `ap_hover_throttle = 1425`, and erased the full 16 MB Blackbox Dataflash (`used = 0`) for 2 kHz logging on Flight #2.
  5. **NodeMCU direct-takeoff auto-arm fix (`autopilot_mission.h`):** Holds `throttle = 1000` and `AUX3 = 1000` while `phase == kTakeoff && !fc.armed` so direct `takeoff` from `OFF` never trips Betaflight `ARMING_DISABLED_THROTTLE`.

---

## Quick Start

1. **Read the Russian safety & test playbook first:** [`docs/flight_test_playbook_ru.md`](docs/flight_test_playbook_ru.md)
2. **Flash `DAKEFPVF722`** with `fc-betaflight/build/betaflight_2026.6.2_DAKEFPVF722_melfield_ap_v2_matek3901.hex` and apply `fc-betaflight/cli/dakefpvf722_10in_matek3901_preset.txt`.
3. **Flash Companion ESP:** `cd companion-esp && pio run -e nodemcu_laser -t upload` (or `-e esp32_laser`).
4. **Audit every test flight:** `python tools/blackbox_audit.py path/to/btfl_XXX.bbl`.
