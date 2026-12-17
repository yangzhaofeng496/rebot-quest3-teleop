"""Direct integration with Seeed-Projects/lerobot-teleoperator-rebot-vr Split IK."""

from __future__ import annotations

import os
import sys
import time
import types
from pathlib import Path
from typing import Any

import numpy as np

def _default_rebot_vr_src() -> Path:
    env_src = os.environ.get("REBOT_VR_SRC")
    if env_src:
        return Path(env_src)
    here = Path(__file__).resolve().parent
    vendored = here / "vendor" / "lerobot-teleoperator-rebot-vr" / "src"
    if vendored.is_dir():
        return vendored
    return here.parent / "lerobot-teleoperator-rebot-vr" / "src"


DEFAULT_REBOT_VR_SRC = _default_rebot_vr_src()


def _import_rebot_vr_ik(src_root: Path):
    pkg_dir = src_root / "lerobot_teleoperator_rebot_vr"
    if not pkg_dir.is_dir():
        raise FileNotFoundError(f"lerobot_teleoperator_rebot_vr not found at {pkg_dir}")

    # Load ik/control/vr submodules without triggering top-level lerobot/torch import
    if "lerobot_teleoperator_rebot_vr" not in sys.modules:
        pkg = types.ModuleType("lerobot_teleoperator_rebot_vr")
        pkg.__path__ = [str(pkg_dir)]
        sys.modules["lerobot_teleoperator_rebot_vr"] = pkg
    if "lerobot_teleoperator_rebot_vr.hardware" not in sys.modules:
        hw_pkg = types.ModuleType("lerobot_teleoperator_rebot_vr.hardware")
        hw_pkg.__path__ = [str(pkg_dir / "hardware")]
        sys.modules["lerobot_teleoperator_rebot_vr.hardware"] = hw_pkg

    from lerobot_teleoperator_rebot_vr.control.controller import FullBodyQPIKController
    from lerobot_teleoperator_rebot_vr.control.types import (
        ARM_JOINT_NAMES,
        GRIPPER_NAME,
        CartesianControlConfig,
    )
    from lerobot_teleoperator_rebot_vr.hardware.profiles import arm_profile
    from lerobot_teleoperator_rebot_vr.ik.kinematics import B601Kinematics
    from lerobot_teleoperator_rebot_vr.vr.pose_mapping import DEFAULT_XR_TO_WORLD
    from lerobot_teleoperator_rebot_vr.vr.tracking import ControllerSample

    return {
        "FullBodyQPIKController": FullBodyQPIKController,
        "ARM_JOINT_NAMES": ARM_JOINT_NAMES,
        "GRIPPER_NAME": GRIPPER_NAME,
        "CartesianControlConfig": CartesianControlConfig,
        "arm_profile": arm_profile,
        "B601Kinematics": B601Kinematics,
        "DEFAULT_XR_TO_WORLD": DEFAULT_XR_TO_WORLD,
        "ControllerSample": ControllerSample,
    }


class RebotSplitIKSession:
    """Runs rebot-vr's FullBodyQPIKController (Pinocchio + SplitIK) for one Quest 3 hand."""

    def __init__(
        self,
        *,
        hand: str = "right",
        robot_model: str = "b601_dm",
        clutch_button: str = "trigger",
        press_threshold: float = 0.60,
        release_threshold: float = 0.45,
        position_scale: float = 1.0,
        orientation_scale: float = 1.0,
        rebot_vr_src: Path = DEFAULT_REBOT_VR_SRC,
    ) -> None:
        if hand not in ("left", "right"):
            raise ValueError("hand must be 'left' or 'right'")
        if clutch_button not in ("trigger", "grip"):
            raise ValueError("clutch_button must be 'trigger' or 'grip'")

        self.hand = hand
        self.robot_model = robot_model
        self.clutch_button = clutch_button
        mod = _import_rebot_vr_ik(rebot_vr_src)
        self._ControllerSample = mod["ControllerSample"]
        self._arm_joints = mod["ARM_JOINT_NAMES"]
        self._gripper_name = mod["GRIPPER_NAME"]

        profile = mod["arm_profile"](robot_model)
        self._kinematics = mod["B601Kinematics"](profile.model_path(), "gripper_end")
        if robot_model == "b601_rs":
            cfg = mod["CartesianControlConfig"](
                robot_model="b601_rs",
                grip_press_threshold=press_threshold,
                grip_release_threshold=release_threshold,
                position_scale=position_scale,
                orientation_scale=orientation_scale,
                stale_timeout_s=0.35,
                qp_position_gain=3.0,
                qp_orientation_gain=5.0,
                max_joint_speed_rad_s=1.0,
                max_joint_acceleration_rad_s2=2.0,
                wrist_speed_rad_s=1.0,
                wrist_acceleration_rad_s2=2.0,
                gripper_open_deg=310.12,
                gripper_closed_deg=0.0,
                gripper_max_speed_deg_s=300.0,
                gripper_max_acceleration_deg_s2=1200.0,
            )
            init_gripper_deg = 310.12
        else:
            cfg = mod["CartesianControlConfig"](
                robot_model=robot_model,
                grip_press_threshold=press_threshold,
                grip_release_threshold=release_threshold,
                position_scale=position_scale,
                orientation_scale=orientation_scale,
                stale_timeout_s=0.35,
            )
            init_gripper_deg = -90.0
        self._controller = mod["FullBodyQPIKController"](
            self._kinematics,
            xr_to_base_rotation=mod["DEFAULT_XR_TO_WORLD"],
            config=cfg,
            hand_side=hand,
        )
        self._controller.start()

        q_init = np.array(self._controller.home_q_rad, dtype=float)
        self._obs: dict[str, float] = {
            f"{name}.pos": float(np.rad2deg(q_init[i]))
            for i, name in enumerate(self._arm_joints)
        }
        self._obs[f"{self._gripper_name}.pos"] = init_gripper_deg
        self._last_update_s: float | None = None

    def update(
        self,
        payload: dict[str, Any] | None,
        *,
        external_feedback: dict[str, float] | None = None,
        now_ns: int | None = None,
    ) -> dict[str, Any]:
        now = time.monotonic_ns() if now_ns is None else int(now_ns)
        now_s = time.monotonic()
        dt_s = 1.0 / 60.0 if self._last_update_s is None else max(1e-4, now_s - self._last_update_s)
        self._last_update_s = now_s

        if external_feedback is not None:
            self._obs.update(external_feedback)

        ctrl = ((payload or {}).get("controllers") or {}).get(self.hand)
        sample = None
        if isinstance(ctrl, dict) and isinstance(ctrl.get("grip"), dict):
            btns = ctrl.get("buttons") or []
            trig = float(btns[0]["value"]) if len(btns) > 0 else 0.0
            grip = float(btns[1]["value"]) if len(btns) > 1 else 0.0
            primary = bool(btns[4]["pressed"]) if len(btns) > 4 else False
            secondary = bool(btns[5]["pressed"]) if len(btns) > 5 else False

            # Map the user's chosen clutch button (default: index trigger) to ControllerSample.grip
            sample_grip = trig if self.clutch_button == "trigger" else grip
            sample_trig = grip if self.clutch_button == "trigger" else trig

            sample = self._ControllerSample(
                received_monotonic_ns=int(payload.get("received_monotonic_ns") or now),
                tracking_timestamp_ns=int(payload.get("ts", 0)) * 1_000_000,
                stream_epoch=0,
                side=self.hand,
                position=np.asarray(ctrl["grip"]["pos"], dtype=np.float64),
                quaternion_xyzw=np.asarray(ctrl["grip"]["quat"], dtype=np.float64),
                grip=sample_grip,
                trigger=sample_trig,
                primary_button=primary,
                secondary_button=secondary,
            )

        action, status = self._controller.update(sample, self._obs, dt_s, now_ns=now)
        if action:
            self._obs.update(action)

        return {
            "robot_model": self.robot_model,
            "hand": self.hand,
            "state": status.state.value,
            "active": status.state.value == "active",
            "ik_success": status.ik_success,
            "tcp_position_error_m": (
                None if status.tcp_position_error_m is None else round(float(status.tcp_position_error_m), 6)
            ),
            "tcp_orientation_error_deg": (
                None
                if status.orientation_error_deg is None
                else round(float(status.orientation_error_deg), 4)
            ),
            "joint_action_deg": {k: round(float(v), 4) for k, v in self._obs.items()},
        }

    def close(self) -> None:
        try:
            self._controller.stop()
        finally:
            self._kinematics.close()
