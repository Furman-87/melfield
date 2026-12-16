#!/usr/bin/env python3
"""Снимок «что стоит на дроне» перед полётом (Melfield v2).

Сохраняет в mesh-lab/flights/snapshots/<дата_время>/:
  fc_version_diff.txt  — `version` + `diff all` полётника (CLI только читаем, без save);
  firmware.txt         — git-коммит и незакоммиченные файлы, SHA256 прошивок из autopilot-v2.

Запускать ТОЛЬКО на земле, без батареи или дизармленным: выход из CLI перезагружает полётник.
Использование: python flight_snapshot.py /dev/cu.usbmodemXXXX
"""
import hashlib
import pathlib
import subprocess
import sys
import time

import serial

ROOT = pathlib.Path(__file__).resolve().parents[2]
OUT = ROOT / "mesh-lab" / "flights" / "snapshots" / time.strftime("%Y-%m-%d_%H%M%S")
FIRMWARE = [
    *sorted((ROOT / "autopilot-v2" / "fc-betaflight" / "build").glob("*.hex")),
    ROOT / "autopilot-v2" / "companion-esp" / ".pio" / "build" / "nodemcu_laser" / "firmware.bin",
    ROOT / "mesh-lab" / "04-swarm" / ".pio" / "build" / "wrover" / "firmware.bin",
]


def cli(port, cmds):
    s = serial.Serial(port, 115200, timeout=0.3)

    def rd(t):
        end, out = time.time() + t, b""
        while time.time() < end:
            d = s.read(4096)
            if d:
                out += d
                end = max(end, time.time() + 0.6)
        return out.decode(errors="replace")

    s.write(b"#\r\n")
    rd(1.0)
    out = ""
    for c in cmds:
        s.write((c + "\r\n").encode())
        out += rd(2.0)
    s.write(b"exit\r\n")
    time.sleep(0.3)
    s.close()
    return out.replace("\r\n", "\n")


def git(*args):
    return subprocess.run(["git", "-C", str(ROOT), *args], capture_output=True, text=True).stdout.strip()


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "fc_version_diff.txt").write_text(cli(sys.argv[1], ["version", "diff all"]))
    lines = [f"git HEAD: {git('log', '-1', '--format=%h %ad %s', '--date=iso')}",
             "uncommitted:", git("status", "--short") or "  (none)", "", "firmware SHA256 (files on this Mac):"]
    for f in FIRMWARE:
        if f.exists():
            h = hashlib.sha256(f.read_bytes()).hexdigest()
            lines.append(f"  {h}  {f.relative_to(ROOT)}  ({time.ctime(f.stat().st_mtime)})")
    (OUT / "firmware.txt").write_text("\n".join(lines) + "\n")
    print(f"snapshot: {OUT.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
