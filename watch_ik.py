#!/usr/bin/env python3
"""Watch live Quest 3 relative pose + rebot-vr SplitIK joint angles from tcp://127.0.0.1:8766."""

from __future__ import annotations

import argparse
import json
import socket
import time


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--hand", choices=("left", "right"), default="right")
    parser.add_argument("--hz", type=float, default=15.0)
    args = parser.parse_args()

    min_dt = 1.0 / args.hz if args.hz > 0 else 0.0
    last_print = 0.0

    with socket.create_connection((args.host, args.port), timeout=5.0) as sock:
        print(f"Connected to tcp://{args.host}:{args.port} (hand={args.hand}). Hold index trigger...", flush=True)
        with sock.makefile("r", encoding="utf-8") as stream:
            for line in stream:
                now = time.monotonic()
                if now - last_print < min_dt:
                    continue
                last_print = now
                pkt = json.loads(line)
                h = (pkt.get("hands") or {}).get(args.hand) or {}
                rel = h.get("relative_pose") or {}
                p = rel.get("pos_m") or [0, 0, 0]
                rpy = rel.get("rpy_deg") or [0, 0, 0]
                ik = h.get("rebot_ik") or {}
                j = ik.get("joint_action_deg") or {}
                state = "ACTIVE" if h.get("active") else str(h.get("state", "idle")).upper()
                print(
                    f"[{args.hand}:{state}] trig={h.get('buttons', {}).get('trigger', 0):.2f} "
                    f"rel_pos=({p[0]:+.4f},{p[1]:+.4f},{p[2]:+.4f})m "
                    f"rel_rpy=({rpy[0]:+.1f},{rpy[1]:+.1f},{rpy[2]:+.1f})deg | "
                    f"q_deg=[{j.get('shoulder_pan.pos', 0):+.1f},{j.get('shoulder_lift.pos', 0):+.1f},"
                    f"{j.get('elbow_flex.pos', 0):+.1f},{j.get('wrist_flex.pos', 0):+.1f},"
                    f"{j.get('wrist_yaw.pos', 0):+.1f},{j.get('wrist_roll.pos', 0):+.1f}|g={j.get('gripper.pos', 0):+.1f}]",
                    flush=True,
                )


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
