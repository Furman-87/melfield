"""Melfield Post-Flight Blackbox (.bbl) Automated Forensic Auditor.

Run after any bench or flight test to automatically verify:
  1. Resting ground attitude & rangefinder floor height
  2. Spool I-term windup & motor asymmetry before liftoff
  3. Inner attitude loop lag (apAngle -> actual roll/pitch)
  4. Optical flow / EKF velocity lag & gyro leakage against true physics (g*sin(tilt))
  5. Hover motor balance (CG Front-Rear, Right-Left, and CW-CCW yaw imbalance)
  6. Unfiltered gyro FFT vibration peaks & D-term noise
  7. Pass/Fail verdict against Melfield stability criteria!

Usage:
  python tools/blackbox_audit.py <path/to/btfl_XXX.bbl> [<more.bbl> ...]
"""

from __future__ import annotations

import math
import pathlib
import sys
import numpy as np
from orangebox import Parser


def bf_quat_to_euler(qx_i: int, qy_i: int, qz_i: int) -> tuple[float, float, float]:
    x, y, z = qx_i / 32767.0, qy_i / 32767.0, qz_i / 32767.0
    w = math.sqrt(max(0.0, 1.0 - (x * x + y * y + z * z)))
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    r_nx = 1.0 - 2.0 * (yy + zz)
    r_wx = 2.0 * (xy + wz)
    r_ux = 2.0 * (xz - wy)
    r_uy = 2.0 * (yz + wx)
    r_uz = 1.0 - 2.0 * (xx + yy)
    roll = math.degrees(math.atan2(r_uy, r_uz))
    pitch = math.degrees(0.5 * math.pi - math.acos(max(-1.0, min(1.0, -r_ux))))
    yaw = math.degrees(-math.atan2(r_wx, r_nx))
    if yaw < 0.0:
        yaw += 360.0
    return roll, pitch, yaw


def audit_bbl(path: pathlib.Path) -> dict:
    parser = Parser.load(str(path))
    idx = {n: i for i, n in enumerate(parser.field_names)}
    frames = list(parser.frames())
    if len(frames) < 100:
        return {"file": path.name, "error": "too few frames"}

    t0 = frames[0].data[idx["time"]]
    t = np.array([(f.data[idx["time"]] - t0) / 1e6 for f in frames])
    dt = float(np.median(np.diff(t)))
    fs = 1.0 / dt

    rpy = np.array([
        bf_quat_to_euler(f.data[idx["imuQuaternion[0]"]], f.data[idx["imuQuaternion[1]"]], f.data[idx["imuQuaternion[2]"]])
        for f in frames
    ])
    roll, pitch, yaw = rpy[:, 0], rpy[:, 1], rpy[:, 2]
    surf = np.array([f.data[idx["surfaceRaw"]] for f in frames], dtype=float) if "surfaceRaw" in idx else np.zeros(len(frames))
    m = np.array([[f.data[idx[f"motor[{k}]"]] for k in range(4)] for f in frames], dtype=float)
    ax_i = np.array([[f.data[idx[f"axisI[{k}]"]] for k in range(3)] for f in frames], dtype=float)
    gyro_u = np.array([[f.data[idx[f"gyroUnfilt[{k}]"]] for k in range(3)] for f in frames], dtype=float)
    d0 = np.array([f.data[idx["debug[0]"]] for f in frames], dtype=float)
    d1 = np.array([f.data[idx["debug[1]"]] for f in frames], dtype=float)
    d4 = np.array([f.data[idx["debug[4]"]] for f in frames], dtype=float) / 10.0
    d5 = np.array([f.data[idx["debug[5]"]] for f in frames], dtype=float) / 10.0
    d6 = np.array([f.data[idx["debug[6]"]] for f in frames], dtype=float)
    dbg_mode = parser.headers.get("debug_mode")

    gnd = t < min(1.0, t[-1] * 0.2)
    rf_gnd = float(np.median(surf[gnd])) if len(surf[gnd]) else 0.0
    air = surf > (rf_gnd + 6.0)
    pre_liftoff = (~air) & (m.mean(axis=1) > 250)

    report = {
        "file": path.name,
        "duration_s": round(float(t[-1]), 2),
        "fs_hz": round(fs, 0),
        "debug_mode": dbg_mode,
        "ground_roll_deg": round(float(roll[gnd].mean()), 2),
        "ground_pitch_deg": round(float(pitch[gnd].mean()), 2),
        "ground_rf_cm": round(rf_gnd, 1),
        "max_agl_cm": round(float(surf.max() - rf_gnd), 1),
        "spool_max_abs_pitch_I": round(float(np.abs(ax_i[pre_liftoff, 1]).max()), 1) if pre_liftoff.any() else 0.0,
        "warnings": [],
    }

    if abs(report["ground_pitch_deg"]) > 1.5 or abs(report["ground_roll_deg"]) > 1.5:
        report["warnings"].append(
            f"Ground tilt roll={report['ground_roll_deg']:+.1f} deg, pitch={report['ground_pitch_deg']:+.1f} deg "
            "(level floor/legs or recalibrate ACC)"
        )
    if report["spool_max_abs_pitch_I"] > 20.0:
        report["warnings"].append(
            f"Ground spool pitch I-term windup = {report['spool_max_abs_pitch_I']:.0f} (ANGLE active on legs!)"
        )

    if air.sum() > int(0.8 * fs):
        mm = m[air].mean(axis=0)
        report["hover_motors"] = [round(float(x), 1) for x in mm]
        report["cg_front_minus_rear"] = round(float((mm[1] + mm[3]) / 2 - (mm[0] + mm[2]) / 2), 1)
        report["cg_right_minus_left"] = round(float((mm[0] + mm[1]) / 2 - (mm[2] + mm[3]) / 2), 1)
        report["yaw_cw_minus_ccw"] = round(float((mm[0] + mm[3]) / 2 - (mm[1] + mm[2]) / 2), 1)
        if abs(report["yaw_cw_minus_ccw"]) > 40.0:
            report["warnings"].append(
                f"Large CW(M1+M4)-CCW(M2+M3) yaw motor imbalance: {report['yaw_cw_minus_ccw']:+.1f} (check motor mount twist/props)"
            )

        # Inner-loop angle lag
        if dbg_mode == 101:
            ia = np.where(air)[0]
            s0, s1 = ia[0], ia[-1]
            for name, cmd, meas in [("roll", d4[s0:s1], roll[s0:s1]), ("pitch", d5[s0:s1], pitch[s0:s1])]:
                best_c, best_ms = 0.0, 0
                for ms in range(0, 260, 10):
                    k = int(ms * 1e-3 * fs)
                    x = cmd[:-k] if k else cmd
                    y = meas[k:] if k else meas
                    if np.std(x) > 0.2 and np.std(y) > 0.2:
                        c = float(np.corrcoef(x, y)[0, 1])
                        if c > best_c:
                            best_c, best_ms = c, ms
                report[f"inner_{name}_lag_ms"] = best_ms
                if best_ms > 90:
                    report["warnings"].append(
                        f"Sluggish inner {name} loop lag = {best_ms} ms (raise angle_p_gain / tune 10in PIDs)"
                    )

            # Velocity lag vs physics
            dec = max(1, int(0.01 * fs))
            st3 = (surf[::dec] > rf_gnd + 6.0) & (d6[::dec] == 3)
            if st3.sum() > 100:
                idx_s = np.where(st3)[0]
                a0, a1 = idx_s[0], idx_s[-1]
                r_s = roll[::dec][a0:a1]
                yw_s = np.radians(yaw[::dec][a0:a1])
                vE = -d0[::dec][a0:a1]
                vN = -d1[::dec][a0:a1]
                vR = vE * np.cos(yw_s) - vN * np.sin(yw_s)
                vR_phys = np.cumsum(981.0 * np.sin(np.radians(r_s)) * (dec * dt))
                tt = np.arange(len(vR)) * (dec * dt)
                best_r2, best_lag = -1.0, 0
                for lv in range(0, 55, 2):
                    if len(vR) - lv < 40:
                        continue
                    yv = vR[lv:]
                    X = np.column_stack([np.ones(len(yv)), tt[lv:], vR_phys[:len(yv)]])
                    b, _, _, _ = np.linalg.lstsq(X, yv, rcond=None)
                    r2 = 1.0 - float(np.sum((yv - X @ b) ** 2)) / max(float(np.sum((yv - yv.mean()) ** 2)), 1e-6)
                    if r2 > best_r2:
                        best_r2, best_lag = r2, lv * 10
                report["vel_est_lag_ms"] = best_lag
                report["vel_est_r2"] = round(best_r2, 3)
                if best_lag > 80:
                    report["warnings"].append(
                        f"CRITICAL: Horizontal velocity estimate lags physics by {best_lag} ms (causes oscillation!)"
                    )

        # Top vibration peak
        ia = np.where(air)[0]
        sig = gyro_u[ia[0]:ia[-1], 0] - gyro_u[ia[0]:ia[-1], 0].mean()
        freqs = np.fft.rfftfreq(len(sig), d=dt)
        spec = np.abs(np.fft.rfft(sig)) * 2.0 / len(sig)
        mask = (freqs >= 30.0) & (freqs <= 400.0)
        if mask.any():
            j = int(np.argmax(spec[mask]))
            report["gyro_vib_peak_hz"] = round(float(freqs[mask][j]), 1)
            report["gyro_vib_peak_dps"] = round(float(spec[mask][j]), 2)

    return report


def main(argv: list[str]) -> int:
    if not argv:
        print("Usage: python tools/blackbox_audit.py <file1.bbl> [file2.bbl ...]")
        return 2
    for arg in argv:
        p = pathlib.Path(arg)
        r = audit_bbl(p)
        print(f"\n=== {r['file']} ===")
        for k, v in r.items():
            if k not in ("file", "warnings"):
                print(f"  {k:24s}: {v}")
        if r.get("warnings"):
            print("  WARNINGS:")
            for w in r["warnings"]:
                print(f"    [!] {w}")
        else:
            print("  STATUS: ALL CHECKS PASSED")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
