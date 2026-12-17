#!/usr/bin/env python3
"""Standalone inverse kinematics (SplitIK + Pinocchio FK) test for reBot B601-RS."""

from __future__ import annotations

import argparse
import json
import sys
import types
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

DEFAULT_REBOT_VR_SRC = (
    Path(__file__).resolve().parent.parent / "lerobot-teleoperator-rebot-vr" / "src"
)


def _load_rebot_vr(src_root: Path):
    pkg_dir = src_root / "lerobot_teleoperator_rebot_vr"
    if "lerobot_teleoperator_rebot_vr" not in sys.modules:
        pkg = types.ModuleType("lerobot_teleoperator_rebot_vr")
        pkg.__path__ = [str(pkg_dir)]
        sys.modules["lerobot_teleoperator_rebot_vr"] = pkg
    if "lerobot_teleoperator_rebot_vr.hardware" not in sys.modules:
        hw_pkg = types.ModuleType("lerobot_teleoperator_rebot_vr.hardware")
        hw_pkg.__path__ = [str(pkg_dir / "hardware")]
        sys.modules["lerobot_teleoperator_rebot_vr.hardware"] = hw_pkg

    from lerobot_teleoperator_rebot_vr.constants import ARM_JOINT_NAMES
    from lerobot_teleoperator_rebot_vr.hardware.profiles import arm_profile
    from lerobot_teleoperator_rebot_vr.ik.kinematics import B601Kinematics
    from lerobot_teleoperator_rebot_vr.ik.split_solver import SplitIKSolver

    return ARM_JOINT_NAMES, arm_profile, B601Kinematics, SplitIKSolver


def run_single_target(
    kinematics,
    solver,
    q_start: np.ndarray,
    delta_pos_m: np.ndarray,
    delta_rpy_deg: np.ndarray,
    *,
    steps: int = 120,
    dt_s: float = 1.0 / 60.0,
) -> dict:
    # SplitIK controls joint4 (wrist_anchor) position and wrist-relative orientation
    anchor_p0, _ = kinematics.wrist_anchor_pose(q_start)
    tcp_p0, tcp_r0 = kinematics.forward_kinematics(q_start)
    delta_r = Rotation.from_euler("xyz", delta_rpy_deg, degrees=True).as_matrix()

    target_anchor_pos = anchor_p0 + delta_pos_m
    target_tcp_rot = delta_r @ tcp_r0

    q = q_start.copy()
    dq = np.zeros(6, dtype=float)
    max_speed = np.array([1.0, 1.0, 1.0, 1.0, 1.0, 1.0], dtype=float)
    max_accel = np.array([2.0, 2.0, 2.0, 2.0, 2.0, 2.0], dtype=float)
    solve_times_ms: list[float] = []
    last_res = None

    for _ in range(steps):
        res = solver.solve(
            target_position=target_anchor_pos,
            target_rotation=target_tcp_rot,
            q_actual=q,
            dq_previous=dq,
            dt=dt_s,
            q_nominal=q,
            max_joint_speed=max_speed,
            max_joint_acceleration=max_accel,
            q_seed=q,
        )
        last_res = res
        solve_times_ms.append(res.solve_time_ms)
        if not res.success:
            break
        q = res.q_target_rad.copy()
        dq = res.joint_velocity_rad_s.copy()

    anchor_pf, _ = kinematics.wrist_anchor_pose(q)
    tcp_pf, tcp_rf = kinematics.forward_kinematics(q)
    anchor_err_m = float(np.linalg.norm(target_anchor_pos - anchor_pf))
    rot_err_deg = float(
        np.rad2deg(Rotation.from_matrix(target_tcp_rot @ tcp_rf.T).magnitude())
    )
    within_limits = bool(
        np.all(q >= solver.lower_position_limit - 1e-6)
        and np.all(q <= solver.upper_position_limit + 1e-6)
    )
    return {
        "success": bool(last_res and last_res.success),
        "reason": last_res.reason if last_res else "no_result",
        "within_limits": within_limits,
        "q_deg": np.rad2deg(q),
        "anchor_err_mm": anchor_err_m * 1000.0,
        "rot_err_deg": rot_err_deg,
        "tcp_delta_mm": (tcp_pf - tcp_p0) * 1000.0,
        "avg_solve_ms": float(np.mean(solve_times_ms)),
    }


def run_benchmark(kinematics, solver, joint_names: tuple[str, ...], q_start: np.ndarray) -> bool:
    anchor_p0, _ = kinematics.wrist_anchor_pose(q_start)
    tcp_p0, tcp_r0 = kinematics.forward_kinematics(q_start)
    tcp_rpy0 = Rotation.from_matrix(tcp_r0).as_euler("xyz", degrees=True)
    print(f"Joints: {joint_names}")
    print(f"Lower limits (deg): {np.round(np.rad2deg(solver.lower_position_limit), 2).tolist()}")
    print(f"Upper limits (deg): {np.round(np.rad2deg(solver.upper_position_limit), 2).tolist()}")
    print(f"Start q (deg): {np.round(np.rad2deg(q_start), 2).tolist()}")
    print(f"Start wrist_anchor pos (m): {np.round(anchor_p0, 4).tolist()}")
    print(f"Start TCP pos (m): {np.round(tcp_p0, 4).tolist()}, rpy (deg): {np.round(tcp_rpy0, 2).tolist()}")
    print("-" * 88)

    cases = [
        ("+X forward 5cm", [0.05, 0.0, 0.0], [0.0, 0.0, 0.0]),
        ("-X back 5cm", [-0.05, 0.0, 0.0], [0.0, 0.0, 0.0]),
        ("+Y left 5cm", [0.0, 0.05, 0.0], [0.0, 0.0, 0.0]),
        ("-Y right 5cm", [0.0, -0.05, 0.0], [0.0, 0.0, 0.0]),
        ("+Z up 5cm", [0.0, 0.0, 0.05], [0.0, 0.0, 0.0]),
        ("-Z down 5cm", [0.0, 0.0, -0.05], [0.0, 0.0, 0.0]),
        ("Roll +15 deg", [0.0, 0.0, 0.0], [15.0, 0.0, 0.0]),
        ("Pitch +15 deg", [0.0, 0.0, 0.0], [0.0, 15.0, 0.0]),
        ("Yaw +15 deg", [0.0, 0.0, 0.0], [0.0, 0.0, 15.0]),
        ("6DoF combined", [0.04, -0.04, 0.04], [10.0, -10.0, 15.0]),
    ]

    all_ok = True
    for name, dp, drpy in cases:
        out = run_single_target(
            kinematics,
            solver,
            q_start,
            np.asarray(dp, dtype=float),
            np.asarray(drpy, dtype=float),
        )
        ok = (
            out["success"]
            and out["within_limits"]
            and out["anchor_err_mm"] < 2.0
            and out["rot_err_deg"] < 1.0
        )
        all_ok = all_ok and ok
        tag = "PASS" if ok else "FAIL"
        print(
            f"[{tag}] {name:16s} | "
            f"anchor_err={out['anchor_err_mm']:5.2f}mm "
            f"rot_err={out['rot_err_deg']:5.2f}deg "
            f"dt={out['avg_solve_ms']:4.2f}ms | "
            f"q_deg={np.round(out['q_deg'], 2).tolist()}"
        )
    return all_ok


def replay_jsonl(kinematics, solver, path: Path, robot_model: str) -> None:
    lines = path.read_text(encoding="utf-8").splitlines()
    active = [json.loads(line) for line in lines if line.strip()]
    matched = 0
    q_prev = None
    max_step_deg = 0.0
    out_of_limits = 0
    for entry in active:
        ik = (entry.get("hands") or {}).get("right", {}).get("rebot_ik")
        if not ik or ik.get("robot_model") != robot_model or not ik.get("joint_action_deg"):
            continue
        matched += 1
        j = ik["joint_action_deg"]
        q_deg = np.array([
            j["shoulder_pan.pos"],
            j["shoulder_lift.pos"],
            j["elbow_flex.pos"],
            j["wrist_flex.pos"],
            j["wrist_yaw.pos"],
            j["wrist_roll.pos"],
        ])
        q_rad = np.deg2rad(q_deg)
        if np.any(q_rad < solver.lower_position_limit - 1e-3) or np.any(
            q_rad > solver.upper_position_limit + 1e-3
        ):
            out_of_limits += 1
        if q_prev is not None:
            max_step_deg = max(max_step_deg, float(np.max(np.abs(q_deg - q_prev))))
        q_prev = q_deg
    print(
        f"\nReplayed {matched} '{robot_model}' frames from {path}: "
        f"out_of_limits={out_of_limits}, max_frame_joint_step={max_step_deg:.3f} deg"
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-model", choices=("b601_rs", "b601_dm"), default="b601_rs")
    parser.add_argument("--dx", type=float, default=None, help="Target delta X (m)")
    parser.add_argument("--dy", type=float, default=0.0, help="Target delta Y (m)")
    parser.add_argument("--dz", type=float, default=0.0, help="Target delta Z (m)")
    parser.add_argument("--droll", type=float, default=0.0, help="Target delta roll (deg)")
    parser.add_argument("--dpitch", type=float, default=0.0, help="Target delta pitch (deg)")
    parser.add_argument("--dyaw", type=float, default=0.0, help="Target delta yaw (deg)")
    parser.add_argument("--replay", type=Path, default=None, help="Optional poses.jsonl to inspect")
    args = parser.parse_args()

    ARM_JOINT_NAMES, arm_profile, B601Kinematics, SplitIKSolver = _load_rebot_vr(DEFAULT_REBOT_VR_SRC)
    profile = arm_profile(args.robot_model)
    kin = B601Kinematics(profile.model_path(), "gripper_end")
    try:
        solver = SplitIKSolver(
            kin,
            solver="scipy",
            position_cost=20.0,
            position_gain=3.0,
            orientation_gain=5.0,
            joint_limit_margin_rad=np.deg2rad(2.0),
            joint_lower_limit_rad=profile.lower_rad,
            joint_upper_limit_rad=profile.upper_rad,
        )
        q_start = np.array([0.0, 0.8, 0.8, 0.0, 0.0, 0.0], dtype=float)
        if args.robot_model == "b601_dm":
            q_start = np.array([0.0, -0.8, -0.8, 0.0, 0.0, 0.0], dtype=float)

        if args.dx is not None:
            out = run_single_target(
                kin,
                solver,
                q_start,
                np.array([args.dx, args.dy, args.dz], dtype=float),
                np.array([args.droll, args.dpitch, args.dyaw], dtype=float),
            )
            print(json.dumps({
                k: (v.tolist() if isinstance(v, np.ndarray) else v)
                for k, v in out.items()
            }, indent=2))
        else:
            ok = run_benchmark(kin, solver, ARM_JOINT_NAMES, q_start)
            if args.replay and args.replay.is_file():
                replay_jsonl(kin, solver, args.replay, args.robot_model)
            if not ok:
                sys.exit(1)
    finally:
        kin.close()


if __name__ == "__main__":
    main()
