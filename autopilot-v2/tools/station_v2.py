#!/usr/bin/env python3
"""Melfield Autopilot v2 Ground Station CLI (100% compatible with 04-swarm gateway).

Usage:
  python tools/station_v2.py <serial_port>

Interactive commands:
  takeoff <id> [alt_cm=60]            Smooth anti-windup takeoff & XY lock
  move <id> <fwd_cm> <right_cm>       Zero-overshoot S-curve relative move (body frame)
  hover <id>                          Lock current ENU spot & hold
  land <id>                           XY-held precision landing + automatic disarm
  emland <id>                         Level emergency descent (no flow needed)
  hop <id> <alt_cm> <hold_ms>         Timed takeoff -> hover -> precision land
  arm <id> / disarm <id>              Ground arm / immediate disarm
  laser_on <id> / laser_off <id>      Enable / disable laser interlock
  fire <id> <power_pct> <dur_ms>      Fire pulse (only if settled & interlocked)
  set_hover <id> <pwm_1100_1700>      Write ap_hover_throttle to FC EEPROM (disarmed)
  resume <id> / estop                 Clear ESTOP / emergency stop all nodes
  status                              Print live drone registry table
"""

from __future__ import annotations

import csv
import datetime as dt
import pathlib
import sys
import threading
import time

try:
    import serial
except ImportError:
    serial = None  # Allows syntax check / offline help without pyserial


OPS = {
    "goto": 1, "fire": 2, "resume": 3, "takeoff": 4, "hover": 5, "land": 6,
    "nudge": 7, "arm": 8, "disarm": 9, "laser_on": 10, "laser_off": 11,
    "set_hover": 12, "hop": 13, "emland": 14, "move": 15,
}
AP_PHASES = ["GROUND", "TAKEOFF", "HOVER", "MOVE", "LAND", "OFF", "SPOOL", "CLIMB", "EMERG"]
DISARM_REASONS = ["", "command", "hb_lost", "ESTOP", "touchdown", "preflight", "fc_lost", "tilt_abort"]


class StationV2:
    def __init__(self, port_name: str, baud: int = 115200):
        if serial is None:
            raise RuntimeError("pyserial is required: pip install pyserial")
        self.ser = serial.Serial(port_name, baud, timeout=0.05)
        self.lock = threading.Lock()
        self.drones: dict[str, dict] = {}
        self.cmd_id = 0
        self.running = True
        self.hb_targets: set[str] = set()
        self.log_dir = pathlib.Path(__file__).resolve().parent.parent / "flights"
        self.log_dir.mkdir(exist_ok=True)
        ts = dt.datetime.now().strftime("%Y-%m-%d_%H%M%S")
        self.csv_path = self.log_dir / f"station_v2_{ts}.csv"
        self.csv_file = self.csv_path.open("w", newline="", encoding="utf-8")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "t_s", "node", "state", "phase", "armed", "alt_cm", "vario_cms",
            "roll_deg", "pitch_deg", "yaw_deg", "pos_fwd_cm", "pos_right_cm",
            "motors", "hover_pwm", "vbat_v", "flags", "disable_hex",
        ])
        self.t0 = time.monotonic()

    def send_raw(self, line: str) -> None:
        with self.lock:
            self.ser.write((line.strip() + "\n").encode("ascii"))

    def send_cmd(self, node_hex: str, op_name: str, x: int = 0, y: int = 0, dur: int = 0, yaw: int = 0) -> None:
        op = OPS[op_name]
        self.cmd_id = (self.cmd_id + 1) % 65000 + 1
        self.hb_targets.add(node_hex.upper())
        self.send_raw(f"CMD {node_hex} {self.cmd_id} {op} {x} {y} {dur} {yaw}")
        print(f"-> CMD {node_hex} id={self.cmd_id} {op_name} ({x}, {y})")

    def reader_loop(self) -> None:
        while self.running:
            raw = self.ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if not line:
                continue
            if line.startswith("FC "):
                self._parse_fc(line)
            elif line.startswith(("ACK ", "OK ", "ERR ", "DIAG ")):
                print(f"[{time.monotonic() - self.t0:6.2f}s] {line}")

    def hb_loop(self) -> None:
        while self.running:
            for node in list(self.hb_targets):
                self.send_raw(f"HB {node} 0")
            time.sleep(0.1)  # 10 Hz deadman heartbeat

    def _parse_fc(self, line: str) -> None:
        p = line.split()
        # Exact field indices from gatewayData() in main.cpp:
        # 0:FC 1:src 2:id 3:hops 4:state 5:roll 6:pitch 7:extra(yaw) 8:batt_mv 9:flags
        # 10:rssi 11:adf 12:alt_cm 13:vario 14:ap_phase 15:path 16:nbr
        # 17:motor_avg 18:hover_motor 19:fwd_cm 20:right_cm 21:acc_z 22:gas
        if len(p) < 23:
            return
        node = p[1].upper()
        self.hb_targets.add(node)
        flags = int(p[9])
        ap_raw = int(p[14])
        phase_idx = ap_raw & 0x0F
        dr_idx = (ap_raw >> 4) & 0x07
        rec = {
            "t": round(time.monotonic() - self.t0, 2),
            "state": p[4],
            "phase": AP_PHASES[phase_idx] if phase_idx < len(AP_PHASES) else f"?{phase_idx}",
            "disarm": DISARM_REASONS[dr_idx] if dr_idx < len(DISARM_REASONS) else "",
            "armed": bool(flags & 1),
            "fc_ok": bool(flags & 2),
            "laser_en": bool(flags & 128),
            "roll": int(p[5]) / 10.0,
            "pitch": int(p[6]) / 10.0,
            "yaw": int(p[7]) & 0x1FF,
            "vbat_v": int(p[8]) / 1000.0,
            "alt_cm": int(p[12]),
            "vario": int(p[13]),
            "motors": int(p[17]),
            "hover": int(p[18]),
            "fwd_cm": int(p[19]),
            "right_cm": int(p[20]),
            "disable": p[11],
        }
        self.drones[node] = rec
        self.csv_writer.writerow([
            rec["t"], node, rec["state"], rec["phase"], int(rec["armed"]), rec["alt_cm"], rec["vario"],
            rec["roll"], rec["pitch"], rec["yaw"], rec["fwd_cm"], rec["right_cm"],
            rec["motors"], rec["hover"], rec["vbat_v"], flags, rec["disable"],
        ])

    def print_status(self) -> None:
        if not self.drones:
            print("No drones heard yet.")
            return
        print("NODE STATE    PHASE    ARM  ALT  VARIO  FWD  RGT   ROLL  PITCH  VBAT   MOT  HOV  DIS")
        for n, d in sorted(self.drones.items()):
            print(
                f"{n:4s} {d['state']:8s} {d['phase']:8s} {int(d['armed']):3d} "
                f"{d['alt_cm']:4d} {d['vario']:6d} {d['fwd_cm']:4d} {d['right_cm']:4d} "
                f"{d['roll']:6.1f} {d['pitch']:6.1f} {d['vbat_v']:5.2f}V {d['motors']:4d} {d['hover']:4d} {d['disable']}"
            )

    def run(self) -> None:
        self.send_raw("GW")
        threading.Thread(target=self.reader_loop, daemon=True).start()
        threading.Thread(target=self.hb_loop, daemon=True).start()
        print(f"Melfield Station v2 ready (logging to {self.csv_path}). Type 'status', 'takeoff <id> 60', 'estop', or Ctrl+C.")
        try:
            for line in sys.stdin:
                parts = line.strip().split()
                if not parts:
                    continue
                cmd = parts[0].lower()
                if cmd == "status":
                    self.print_status()
                elif cmd == "estop":
                    self.cmd_id += 1
                    for a in range(1, 5):
                        self.send_raw(f"ESTOP {self.cmd_id} {a}")
                        time.sleep(0.05)
                    print("!!! ESTOP BROADCAST SENT !!!")
                elif cmd == "takeoff" and len(parts) >= 2:
                    self.send_cmd(parts[1], "takeoff", int(parts[2]) if len(parts) > 2 else 60)
                elif cmd == "move" and len(parts) >= 4:
                    # CMD move: x = right_cm, y = fwd_cm (matches 04-swarm wire convention!)
                    self.send_cmd(parts[1], "move", int(parts[3]), int(parts[2]))
                elif cmd in ("hover", "land", "emland", "arm", "disarm", "laser_on", "laser_off", "resume") and len(parts) >= 2:
                    self.send_cmd(parts[1], cmd)
                elif cmd == "fire" and len(parts) >= 4:
                    self.send_cmd(parts[1], "fire", int(parts[2]), int(parts[3]))
                elif cmd == "hop" and len(parts) >= 4:
                    self.send_cmd(parts[1], "hop", int(parts[2]), int(parts[3]))
                elif cmd == "set_hover" and len(parts) >= 3:
                    self.send_cmd(parts[1], "set_hover", int(parts[2]))
                else:
                    print("Unknown command. Try: status | takeoff <id> [cm] | move <id> <fwd> <right> | hover <id> | land <id> | emland <id> | estop")
        except KeyboardInterrupt:
            pass
        finally:
            self.running = False
            self.csv_file.close()
            self.ser.close()


if __name__ == "__main__":
    if len(sys.argv) < 2 or sys.argv[1] in ("-h", "--help"):
        print(__doc__)
        sys.exit(0)
    StationV2(sys.argv[1]).run()
