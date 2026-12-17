#!/usr/bin/env python3
"""Read-only live monitor for B601-RS gripper motor angle (no torque enabled)."""

from __future__ import annotations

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
    import math

    conn = RSConnection("can0")
    conn.open()
    print("Connected read-only (no torque). Move gripper by hand between CLOSED and OPEN; Ctrl+C to stop.")
    min_deg = float("inf")
    max_deg = float("-inf")
    try:
        while True:
            val_rad, _, _ = conn.read_position("gripper", 100)
            deg = math.degrees(val_rad)
            min_deg = min(min_deg, deg)
            max_deg = max(max_deg, deg)
            print(f"gripper={deg:+8.2f} deg  (min={min_deg:+8.2f}, max={max_deg:+8.2f})", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        print(f"\nMeasured range: [{min_deg:+.2f}, {max_deg:+.2f}] deg")
    finally:
        conn.close()


if __name__ == "__main__":
    main()
