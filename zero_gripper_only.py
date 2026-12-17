#!/usr/bin/env python3
"""Safely re-zero ONLY the B601-RS gripper motor (ID 7) at the fully closed pose."""

from __future__ import annotations

import math
import sys
import time
import types
from pathlib import Path

REBOT_SITE_PACKAGES = "/Users/yangzhaofeng/miniconda3/envs/rebot/lib/python3.12/site-packages"
if REBOT_SITE_PACKAGES not in sys.path and Path(REBOT_SITE_PACKAGES).is_dir():
    sys.path.append(REBOT_SITE_PACKAGES)

ROOT = Path(__file__).resolve().parent.parent
PKG_DIR = ROOT / "lerobot-teleoperator-rebot-vr" / "src" / "lerobot_teleoperator_rebot_vr"


def main() -> None:
    pkg = types.ModuleType("lerobot_teleoperator_rebot_vr")
    pkg.__path__ = [str(PKG_DIR)]
    sys.modules["lerobot_teleoperator_rebot_vr"] = pkg
    hw = types.ModuleType("lerobot_teleoperator_rebot_vr.hardware")
    hw.__path__ = [str(PKG_DIR / "hardware")]
    sys.modules["lerobot_teleoperator_rebot_vr.hardware"] = hw

    from lerobot_teleoperator_rebot_vr.hardware.rs import RSConnection

    print("Close the gripper completely by hand (without forcing the mechanical stop).")
    print("Joints 1-6 will NOT be modified.")
    answer = input("Type ZERO to set gripper (ID 7) zero at current position: ")
    if answer.strip() != "ZERO":
        raise SystemExit("Cancelled.")

    conn = RSConnection("can0")
    conn.open()
    try:
        before_rad, _, _ = conn.read_position("gripper", 100)
        print(f"Gripper before zero: {math.degrees(before_rad):+.3f} deg")
        conn.motors["gripper"].disable()
        time.sleep(0.2)
        conn.motors["gripper"].set_zero_position()
        time.sleep(0.2)
        after_rad, _, _ = conn.read_position("gripper", 100)
        after_deg = math.degrees(after_rad)
        print(f"Gripper after zero:  {after_deg:+.3f} deg")
        if abs(after_deg) > 0.5:
            raise RuntimeError(f"Zero readback {after_deg:+.3f} deg outside +/-0.5 deg")
        print("Done! Next run measure_gripper.py and open the gripper to verify full-open angle.")
    finally:
        conn.close()


if __name__ == "__main__":
    main()
