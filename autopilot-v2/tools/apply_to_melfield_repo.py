#!/usr/bin/env python3
"""Safe sync helper to apply Melfield Autopilot v2 deliverables into a VLishchenko/melfield checkout.

DRY-RUN by default! Prints every planned file copy without touching the target repository.
Pass --apply explicitly only when you are ready to copy files into your working melfield clone.
"""

from __future__ import annotations

import argparse
import pathlib
import shutil
import sys


SRC_ROOT = pathlib.Path(__file__).resolve().parent.parent


def build_copy_plan(dst_root: pathlib.Path) -> list[tuple[pathlib.Path, pathlib.Path]]:
    plan: list[tuple[pathlib.Path, pathlib.Path]] = []
    # 1. Betaflight patches & CLI presets -> mesh-lab/laser-fc/melfield-ap-v2/
    fc_dst = dst_root / "mesh-lab" / "laser-fc" / "melfield-ap-v2"
    for p in sorted((SRC_ROOT / "fc-betaflight" / "patches").glob("*.patch")):
        plan.append((p, fc_dst / "patches" / p.name))
    for p in sorted((SRC_ROOT / "fc-betaflight" / "cli").glob("*.txt")):
        plan.append((p, fc_dst / "cli" / p.name))
    for p in sorted((SRC_ROOT / "fc-betaflight" / "build").glob("*.hex")):
        plan.append((p, fc_dst / p.name))

    # 2. Companion ESP firmware -> mesh-lab/05-autopilot-v2/
    esp_dst = dst_root / "mesh-lab" / "05-autopilot-v2"
    for rel in (
        "platformio.ini",
        "src/main.cpp",
        "src/fc_msp.h",
        "src/autopilot_mission.h",
        "src/laser_link.h",
        "src/laser/output.h",
        "src/laser/protocol.h",
    ):
        src_f = SRC_ROOT / "companion-esp" / rel
        if src_f.exists():
            plan.append((src_f, esp_dst / rel))
    plan.append((SRC_ROOT / "core" / "include" / "melfield_protocol.h", esp_dst / "src" / "melfield_protocol.h"))

    # 3. Tools -> mesh-lab/tools/
    plan.append((SRC_ROOT / "tools" / "blackbox_audit.py", dst_root / "mesh-lab" / "tools" / "blackbox_audit.py"))
    plan.append((SRC_ROOT / "tools" / "station_v2.py", dst_root / "mesh-lab" / "tools" / "station_v2.py"))
    return plan


def main() -> int:
    ap = argparse.ArgumentParser(description="Dry-run / apply Melfield Autopilot v2 into a melfield checkout")
    ap.add_argument("target_repo", type=pathlib.Path, help="Path to local VLishchenko/melfield clone")
    ap.add_argument("--apply", action="store_true", help="Actually copy files (default is dry-run)")
    args = ap.parse_args()

    if not (args.target_repo / "mesh-lab").is_dir():
        print(f"ERROR: {args.target_repo} does not look like a VLishchenko/melfield checkout (missing mesh-lab/)", file=sys.stderr)
        return 2

    plan = build_copy_plan(args.target_repo)
    mode = "APPLY" if args.apply else "DRY-RUN"
    print(f"[{mode}] {len(plan)} files planned for {args.target_repo}:")
    for src, dst in plan:
        print(f"  {src.relative_to(SRC_ROOT)}  ->  {dst.relative_to(args.target_repo)}")
        if args.apply:
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dst)
    if not args.apply:
        print("\nRe-run with --apply to copy these files.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
