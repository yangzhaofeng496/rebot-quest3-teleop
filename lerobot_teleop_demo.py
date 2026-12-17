#!/usr/bin/env python3
"""Minimal LeRobot 0.4.x example reading Quest3Teleop actions."""

from __future__ import annotations

import argparse
import time

from lerobot.teleoperators import make_teleoperator_from_config
from lerobot.utils.import_utils import register_third_party_plugins

from lerobot_teleoperator_quest3 import Quest3TeleopConfig


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hand", choices=("left", "right"), default="right")
    parser.add_argument(
        "--mode",
        choices=("rebot_joints", "ee_delta", "ee_pose", "vr_frame"),
        default="rebot_joints",
    )
    parser.add_argument("--rate", type=float, default=15.0)
    parser.add_argument("--duration", type=float, default=0.0, help="0 = run until Ctrl-C")
    args = parser.parse_args()

    register_third_party_plugins()
    cfg = Quest3TeleopConfig(hand=args.hand, output_mode=args.mode)
    teleop = make_teleoperator_from_config(cfg)
    teleop.connect()

    print(
        f"Quest3Teleop connected (hand={args.hand}, mode={args.mode}). "
        "Hold index trigger on Quest 3 controller..."
    )
    t0 = time.monotonic()
    try:
        while args.duration <= 0 or (time.monotonic() - t0) < args.duration:
            action = teleop.get_action()
            print(action, flush=True)
            time.sleep(1.0 / args.rate)
    except KeyboardInterrupt:
        pass
    finally:
        teleop.disconnect()


if __name__ == "__main__":
    main()
