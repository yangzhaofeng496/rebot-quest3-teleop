#!/usr/bin/env python3
"""Verify reBot B601-RS inverse kinematics against real motor feedback.

Default mode is READ-ONLY (--probe): it reads the 7 real motor positions via
RSConnection without enabling torque, computes FK at the real pose, and solves
a dry-run SplitIK target offset.

Pass --execute to move the real arm gently through a small Cartesian delta
using rebot-vr's RSFollower + ManagedFollower + MITCommandDispatcher (gravity
compensated) and compare FK(q_actual) against the IK target.
"""

from __future__ import annotations

import argparse
import os
import sys
import time
import types
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

REBOT_SITE_PACKAGES = "/Users/yangzhaofeng/miniconda3/envs/rebot/lib/python3.12/site-packages"
if REBOT_SITE_PACKAGES not in sys.path and Path(REBOT_SITE_PACKAGES).is_dir():
    sys.path.append(REBOT_SITE_PACKAGES)

DEFAULT_REBOT_VR_SRC = (
    Path(__file__).resolve().parent.parent / "lerobot-teleoperator-rebot-vr" / "src"
)


def _setup_rebot_vr_imports(src_root: Path) -> None:
    pkg_dir = src_root / "lerobot_teleoperator_rebot_vr"
    if not pkg_dir.is_dir():
        raise FileNotFoundError(f"lerobot_teleoperator_rebot_vr not found at {pkg_dir}")

    if "lerobot_teleoperator_rebot_vr" not in sys.modules:
        pkg = types.ModuleType("lerobot_teleoperator_rebot_vr")
        pkg.__path__ = [str(pkg_dir)]
        sys.modules["lerobot_teleoperator_rebot_vr"] = pkg
    if "lerobot_teleoperator_rebot_vr.hardware" not in sys.modules:
        hw = types.ModuleType("lerobot_teleoperator_rebot_vr.hardware")
        hw.__path__ = [str(pkg_dir / "hardware")]
        sys.modules["lerobot_teleoperator_rebot_vr.hardware"] = hw
    if "lerobot" not in sys.modules:
        lerobot_mod = types.ModuleType("lerobot")
        teleop_mod = types.ModuleType("lerobot.teleoperators")
        cfg_mod = types.ModuleType("lerobot.teleoperators.config")
        utils_mod = types.ModuleType("lerobot.utils")
        const_mod = types.ModuleType("lerobot.utils.constants")
        const_mod.HF_LEROBOT_CALIBRATION = Path.home() / ".cache/huggingface/lerobot/calibration"
        const_mod.ROBOTS = "robots"

        @dataclass(kw_only=True)
        class TeleoperatorConfig:
            id: str | None = None
            calibration_dir: Path | None = None

            @classmethod
            def register_subclass(cls, _name):
                return lambda sub: sub

        cfg_mod.TeleoperatorConfig = TeleoperatorConfig
        sys.modules["lerobot"] = lerobot_mod
        sys.modules["lerobot.teleoperators"] = teleop_mod
        sys.modules["lerobot.teleoperators.config"] = cfg_mod
        sys.modules["lerobot.utils"] = utils_mod
        sys.modules["lerobot.utils.constants"] = const_mod


def _probe_readonly(port: str, dx: float, dy: float, dz: float, droll: float, dpitch: float, dyaw: float) -> None:
    from lerobot_teleoperator_rebot_vr.constants import ARM_JOINT_NAMES, JOINT_NAMES
    from lerobot_teleoperator_rebot_vr.hardware.profiles import arm_profile
    from lerobot_teleoperator_rebot_vr.hardware.rs import RSConnection
    from lerobot_teleoperator_rebot_vr.ik.kinematics import B601Kinematics
    from lerobot_teleoperator_rebot_vr.ik.split_solver import SplitIKSolver

    profile = profiles_mod.arm_profile("b601_rs")
    kin = B601Kinematics(profile.model_path(), "gripper_end")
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

    conn = RSConnection(port)
    try:
        conn.open()
        results = conn.read_positions(100)
    finally:
        conn.close()

    q_rad = np.zeros(6, dtype=float)
    q_deg_all: dict[str, float] = {}
    for idx, name in enumerate(JOINT_NAMES):
        res = results[name]
        if isinstance(res, Exception):
            raise RuntimeError(f"Failed reading {name}: {res}") from res
        val_rad = float(res[0])
        q_deg_all[name] = float(np.rad2deg(val_rad))
        if idx < 6:
            q_rad[idx] = val_rad

    print("=== Read-Only Real Arm Probe (no torque enabled) ===")
    for name, deg in q_deg_all.items():
        print(f"  {name:14s}: {deg:+8.3f} deg")

    in_limits = True
    for i, name in enumerate(ARM_JOINT_NAMES):
        lo, hi = profile.lower_rad[i], profile.upper_rad[i]
        if not (lo - np.deg2rad(0.5) <= q_rad[i] <= hi + np.deg2rad(0.5)):
            in_limits = False
            print(
                f"  [WARN] {name}={np.rad2deg(q_rad[i]):.2f} deg outside RS URDF limits "
                f"[{np.rad2deg(lo):.1f}, {np.rad2deg(hi):.1f}] deg!"
            )

    q_clipped = np.clip(q_rad, profile.lower_rad, profile.upper_rad)
    tcp_p0, tcp_r0 = kin.forward_kinematics(q_clipped)
    anchor_p0, _ = kin.wrist_anchor_pose(q_clipped)
    rpy0 = Rotation.from_matrix(tcp_r0).as_euler("xyz", degrees=True)
    print(f"\nCurrent FK TCP pos (m): {np.round(tcp_p0, 4).tolist()}, rpy (deg): {np.round(rpy0, 2).tolist()}")
    print(f"Current wrist_anchor (m): {np.round(anchor_p0, 4).tolist()}")

    delta_r = Rotation.from_euler("xyz", [droll, dpitch, dyaw], degrees=True).as_matrix()
    target_anchor = anchor_p0 + np.array([dx, dy, dz], dtype=float)
    target_rot = delta_r @ tcp_r0

    q = q_clipped.copy()
    dq = np.zeros(6, dtype=float)
    max_spd = np.ones(6, dtype=float)
    max_acc = np.full(6, 2.0, dtype=float)
    for _ in range(90):
        res = solver.solve(
            target_position=target_anchor,
            target_rotation=target_rot,
            q_actual=q,
            dq_previous=dq,
            dt=1.0 / 60.0,
            q_nominal=q,
            max_joint_speed=max_spd,
            max_joint_acceleration=max_acc,
            q_seed=q,
        )
        if not res.success:
            raise RuntimeError(f"Dry-run IK failed: {res.reason}")
        q = res.q_target_rad.copy()
        dq = res.joint_velocity_rad_s.copy()

    tcp_pf, tcp_rf = kin.forward_kinematics(q)
    print(f"\nDry-Run SplitIK for delta=({dx:+.3f},{dy:+.3f},{dz:+.3f})m, rpy=({droll:+.1f},{dpitch:+.1f},{dyaw:+.1f})deg:")
    print(f"  Target q (deg): {np.round(np.rad2deg(q), 2).tolist()}")
    print(f"  Joint delta (deg): {np.round(np.rad2deg(q - q_clipped), 2).tolist()}")
    print(f"  Solved TCP delta (mm): {np.round((tcp_pf - tcp_p0) * 1000.0, 2).tolist()}")
    print(f"  Limits check: {'OK' if in_limits else 'WARNING (check zero calibration!)'}")
    kin.close()


def _execute_real_ik(
    port: str,
    robot_id: str,
    zero_confirmed: bool,
    dx: float,
    dy: float,
    dz: float,
    droll: float,
    dpitch: float,
    dyaw: float,
    hold_s: float,
    move_to_working_pose: bool,
) -> None:
    if max(abs(dx), abs(dy), abs(dz)) > 0.08 or max(abs(droll), abs(dpitch), abs(dyaw)) > 25.0:
        raise ValueError("For safety, real execution caps delta <= 0.08m and <= 25 deg")

    from lerobot_teleoperator_rebot_vr.constants import ARM_JOINT_NAMES, GRIPPER_NAME
    from lerobot_teleoperator_rebot_vr.control.joint_command import shape_joint_position_command
    from lerobot_teleoperator_rebot_vr.control.mit import MITCommandDispatcher
    from lerobot_teleoperator_rebot_vr.hardware import profiles as profiles_mod
    from lerobot_teleoperator_rebot_vr.hardware import rs as rs_mod
    from lerobot_teleoperator_rebot_vr.hardware.rs import RSFollower, RSFollowerConfig
    from lerobot_teleoperator_rebot_vr.ik.kinematics import B601Kinematics
    from lerobot_teleoperator_rebot_vr.ik.split_solver import SplitIKSolver
    from lerobot_teleoperator_rebot_vr.runtime.shutdown import ManagedFollower, ShutdownPolicy

    # Allow 0.5 deg encoder tolerance at zero pose (matches RSCalibrationStore)
    if profiles_mod.RS.feedback_tolerance_deg < 0.5:
        from dataclasses import replace
        rs_tolerant = replace(profiles_mod.RS, feedback_tolerance_deg=0.5)
        profiles_mod.RS = rs_tolerant
        rs_mod.RS = rs_tolerant

    answer = input(
        f"About to enable MIT torque on B601-RS ({port}), "
        f"{'lift to working pose [0, 45.8, 45.8, 0, 0, 0] deg, ' if move_to_working_pose else ''}"
        f"move delta=({dx:+.3f},{dy:+.3f},{dz:+.3f})m "
        f"rpy=({droll:+.1f},{dpitch:+.1f},{dyaw:+.1f})deg, and return. Type MOVE to confirm: "
    )
    if answer.strip() != "MOVE":
        raise SystemExit("Cancelled by user.")

    profile = profiles_mod.arm_profile("b601_rs")
    kin = B601Kinematics(profile.model_path(), "gripper_end")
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

    robot_cfg = RSFollowerConfig(
        port=port,
        id=robot_id,
        zero_confirmed=zero_confirmed,
        max_relative_target={name: 3.0 for name in (*ARM_JOINT_NAMES,)} | {GRIPPER_NAME: 12.0},
    )
    robot_cfg.joint_limits["gripper"] = (0.0, 310.12)
    managed = ManagedFollower(
        RSFollower(robot_cfg),
        policy=ShutdownPolicy(attempts=3, interval_s=0.02, feedback_wait_s=0.1, request_feedback=True),
    )
    io = MITCommandDispatcher(
        managed,
        kp=np.array([50.0, 50.0, 50.0, 30.0, 50.0, 50.0]),
        kd=np.array([3.0, 5.0, 5.0, 3.0, 4.0, 4.0]),
        torque_limit_nm=np.array([12.0, 12.0, 12.0, 3.0, 3.0, 3.0]),
        arm_velocity_limit_rad_s=np.full(6, 0.8),
        arm_acceleration_limit_rad_s2=np.full(6, 1.5),
        position_lookahead_s=np.full(6, 0.05),
        joint_limit_margin_rad=np.deg2rad(2.0),
        gravity_scale=1.0,
        gravity_ramp_s=1.5,
        dynamics_urdf=profile.model_path(dynamics=True),
        robot_model="b601_rs",
        gripper_velocity_limit_deg_s=300.0,
    )

    try:
        io.connect(calibrate=False)
        obs0 = io.get_observation()
        q0 = np.deg2rad([obs0[f"{n}.pos"] for n in ARM_JOINT_NAMES])
        gripper0 = float(obs0[f"{GRIPPER_NAME}.pos"])

        def move_joint_pose(target_rad: np.ndarray, label: str, max_spd: float = 0.5) -> None:
            dt = 0.02
            q_cmd = np.clip(
                np.deg2rad([io.get_observation()[f"{n}.pos"] for n in ARM_JOINT_NAMES]),
                profile.lower_rad,
                profile.upper_rad,
            )
            dq_cmd = np.zeros(6, dtype=float)
            io.stop_arm_velocity(immediate=True)
            for step in range(400):
                t_start = time.monotonic()
                obs = io.get_observation()
                q_act = np.deg2rad([obs[f"{n}.pos"] for n in ARM_JOINT_NAMES])
                q_cmd, dq_cmd = shape_joint_position_command(
                    previous_position=q_cmd,
                    previous_velocity=dq_cmd,
                    target_position=target_rad,
                    dt_s=dt,
                    max_speed=np.full(6, max_spd),
                    max_acceleration=np.full(6, 1.0),
                    lower_limit=np.asarray(profile.lower_rad),
                    upper_limit=np.asarray(profile.upper_rad),
                    brake_at_target=True,
                )
                cmd = {f"{n}.pos": float(np.rad2deg(q_cmd[i])) for i, n in enumerate(ARM_JOINT_NAMES)}
                cmd[f"{GRIPPER_NAME}.pos"] = gripper0
                io.send_action(cmd)
                err_deg = float(np.max(np.abs(np.rad2deg(target_rad - q_act))))
                if step % 15 == 0 or err_deg < 2.0:
                    print(f"[{label} {step+1}] max_err={err_deg:.2f}deg q_act={np.round(np.rad2deg(q_act), 2).tolist()}")
                if err_deg < 2.0 and np.max(np.abs(dq_cmd)) < 0.02:
                    break
                elapsed = time.monotonic() - t_start
                if elapsed < dt:
                    time.sleep(dt - elapsed)

        if move_to_working_pose:
            working_q = np.array([0.0, 0.8, 0.8, 0.0, 0.0, 0.0], dtype=float)
            move_joint_pose(working_q, "WORK_POSE")
            obs0 = io.get_observation()
            q0 = np.deg2rad([obs0[f"{n}.pos"] for n in ARM_JOINT_NAMES])

        anchor0, _ = kin.wrist_anchor_pose(q0)
        tcp0, r0 = kin.forward_kinematics(q0)
        delta_r = Rotation.from_euler("xyz", [droll, dpitch, dyaw], degrees=True).as_matrix()

        def track_target(target_anchor: np.ndarray, target_rot: np.ndarray, duration_s: float, label: str) -> None:
            dt = 0.02
            dq_prev = np.zeros(6, dtype=float)
            max_spd = np.full(6, 0.8)
            max_acc = np.full(6, 1.5)
            steps = max(1, int(duration_s / dt))
            for step in range(steps):
                t_start = time.monotonic()
                obs = io.get_observation()
                q_act = np.deg2rad([obs[f"{n}.pos"] for n in ARM_JOINT_NAMES])
                res = solver.solve(
                    target_position=target_anchor,
                    target_rotation=target_rot,
                    q_actual=q_act,
                    dq_previous=dq_prev,
                    dt=dt,
                    q_nominal=q_act,
                    max_joint_speed=max_spd,
                    max_joint_acceleration=max_acc,
                    q_seed=q_act,
                )
                if not res.success:
                    io.stop_arm_velocity(immediate=False)
                    raise RuntimeError(f"IK solver failed ({res.reason})")
                dq_prev = res.joint_velocity_rad_s.copy()
                io.set_arm_velocity(res.joint_velocity_rad_s)
                cmd = {f"{n}.pos": float(np.rad2deg(res.q_target_rad[i])) for i, n in enumerate(ARM_JOINT_NAMES)}
                cmd[f"{GRIPPER_NAME}.pos"] = gripper0
                io.send_action(cmd)
                if step % 10 == 0 or step == steps - 1:
                    anc_act, _ = kin.wrist_anchor_pose(q_act)
                    err_mm = float(np.linalg.norm(target_anchor - anc_act) * 1000.0)
                    print(f"[{label} {step+1}/{steps}] anchor_err={err_mm:.2f}mm q_act={np.round(np.rad2deg(q_act), 2).tolist()}")
                elapsed = time.monotonic() - t_start
                if elapsed < dt:
                    time.sleep(dt - elapsed)

        track_target(anchor0 + np.array([dx, dy, dz]), delta_r @ r0, 2.5, "MOVE")
        track_target(anchor0 + np.array([dx, dy, dz]), delta_r @ r0, hold_s, "HOLD")
        track_target(anchor0, r0, 2.5, "RETURN")
        obs_end = io.get_observation()
        q_end = np.deg2rad([obs_end[f"{n}.pos"] for n in ARM_JOINT_NAMES])
        tcp_end, _ = kin.forward_kinematics(q_end)
        print(f"Done. Working-pose TCP return error: {np.linalg.norm(tcp_end - tcp0)*1000.0:.2f} mm")
        if move_to_working_pose:
            move_joint_pose(np.clip(q0 * 0.0, profile.lower_rad, profile.upper_rad), "ZERO_RETURN", max_spd=0.4)
    finally:
        io.disconnect()
        kin.close()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="can0")
    parser.add_argument("--robot-id", default="rebot_b601_rs_vr")
    parser.add_argument("--dx", type=float, default=0.03, help="Delta X in robot base (m)")
    parser.add_argument("--dy", type=float, default=0.0, help="Delta Y in robot base (m)")
    parser.add_argument("--dz", type=float, default=0.0, help="Delta Z in robot base (m)")
    parser.add_argument("--droll", type=float, default=0.0)
    parser.add_argument("--dpitch", type=float, default=0.0)
    parser.add_argument("--dyaw", type=float, default=0.0)
    parser.add_argument("--hold-s", type=float, default=1.0)
    parser.add_argument("--execute", action="store_true", help="Actually enable motors and move")
    parser.add_argument(
        "--zero-confirmed",
        action="store_true",
        help="Confirm physical zeros were calibrated via Motorbridge Studio if no local JSON record exists",
    )
    parser.add_argument(
        "--no-working-pose",
        action="store_true",
        help="Skip moving to [0, 45.8, 45.8, 0, 0, 0] deg before running the Cartesian delta",
    )
    args = parser.parse_args()

    _setup_rebot_vr_imports(DEFAULT_REBOT_VR_SRC)
    if args.execute:
        _execute_real_ik(
            args.port,
            args.robot_id,
            args.zero_confirmed,
            args.dx,
            args.dy,
            args.dz,
            args.droll,
            args.dpitch,
            args.dyaw,
            args.hold_s,
            not args.no_working_pose,
        )
    else:
        _probe_readonly(
            args.port,
            args.dx,
            args.dy,
            args.dz,
            args.droll,
            args.dpitch,
            args.dyaw,
        )


if __name__ == "__main__":
    main()
