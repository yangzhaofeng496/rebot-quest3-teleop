"""Clutch-relative XR controller pose mapping and robot teleop output formatting.

Coordinate convention aligned with Seeed-Projects/lerobot-teleoperator-rebot-vr:
- WebXR / OpenXR frame: X=right, Y=up, Z=backward
- Robot base world frame: X=forward, Y=left, Z=up
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from enum import Enum
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

# OpenXR/WebXR (X=right, Y=up, Z=backward) -> Robot Base (X=forward, Y=left, Z=up)
DEFAULT_XR_TO_WORLD = np.array(
    [
        [0.0, 0.0, -1.0],
        [-1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
    ],
    dtype=np.float64,
)


class TeleopState(str, Enum):
    WAITING = "waiting"
    IDLE = "idle"
    ACTIVE = "active"
    STALE = "stale"


def _unit_quat_xyzw(q: object) -> np.ndarray:
    arr = np.asarray(q, dtype=np.float64)
    if arr.shape != (4,) or not np.all(np.isfinite(arr)):
        raise ValueError(f"quaternion must be finite [qx, qy, qz, qw], got {arr}")
    norm = float(np.linalg.norm(arr))
    if norm < 1e-8:
        raise ValueError("quaternion norm is too small")
    return arr / norm


def _transform_pose_to_world(
    pos_xr: np.ndarray, quat_xr: np.ndarray, xr_to_world: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    pos_world = xr_to_world @ pos_xr
    rot_xr = Rotation.from_quat(quat_xr).as_matrix()
    rot_world = xr_to_world @ rot_xr @ xr_to_world.T
    return pos_world, Rotation.from_matrix(rot_world).as_quat()


@dataclass
class TeleopConfig:
    hand: str = "right"
    clutch_button: str = "trigger"  # "trigger" (index finger) or "grip" (middle finger)
    press_threshold: float = 0.60
    release_threshold: float = 0.45
    position_scale: float = 1.0
    orientation_scale: float = 1.0
    position_filter_hz: float = 0.0
    orientation_filter_hz: float = 0.0
    position_deadband_m: float = 0.0
    orientation_deadband_rad: float = 0.0
    stale_timeout_s: float = 0.35
    ee_init_pos: tuple[float, float, float] = (0.0, 0.0, 0.0)
    ee_init_quat_xyzw: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)
    accumulate_ee: bool = True


class RelativePoseMapper:
    """Clutch-relative pose mapper for one Quest 3 controller."""

    def __init__(
        self,
        config: TeleopConfig | None = None,
        *,
        xr_to_world: np.ndarray = DEFAULT_XR_TO_WORLD,
    ) -> None:
        self.config = config or TeleopConfig()
        if self.config.hand not in ("left", "right"):
            raise ValueError("hand must be 'left' or 'right'")
        if self.config.clutch_button not in ("trigger", "grip"):
            raise ValueError("clutch_button must be 'trigger' or 'grip'")
        if not 0.0 <= self.config.release_threshold < self.config.press_threshold <= 1.0:
            raise ValueError("thresholds must satisfy 0 <= release < press <= 1")

        self.xr_to_world = np.asarray(xr_to_world, dtype=np.float64).copy()
        self.state = TeleopState.WAITING
        self._require_release = False
        self._ever_tracked = False

        self._ctrl_pos_ref: np.ndarray | None = None
        self._ctrl_rot_ref: np.ndarray | None = None

        self._ee_held_pos = np.asarray(self.config.ee_init_pos, dtype=np.float64)
        self._ee_held_rot = Rotation.from_quat(
            _unit_quat_xyzw(self.config.ee_init_quat_xyzw)
        ).as_matrix()

        self._ee_ref_pos = self._ee_held_pos.copy()
        self._ee_ref_rot = self._ee_held_rot.copy()

        self._filtered_rel_pos: np.ndarray | None = None
        self._filtered_rel_rot: np.ndarray | None = None
        self._last_sample_ns: int | None = None
        self._stream_epoch = 0

    def reset(self) -> None:
        self._clear_clutch()
        self._ee_held_pos = np.asarray(self.config.ee_init_pos, dtype=np.float64)
        self._ee_held_rot = Rotation.from_quat(
            _unit_quat_xyzw(self.config.ee_init_quat_xyzw)
        ).as_matrix()
        self.state = TeleopState.WAITING
        self._require_release = False
        self._ever_tracked = False

    def _clear_clutch(self) -> None:
        self._ctrl_pos_ref = None
        self._ctrl_rot_ref = None
        self._filtered_rel_pos = None
        self._filtered_rel_rot = None
        self._last_sample_ns = None

    @staticmethod
    def _filter_alpha(cutoff_hz: float, dt_s: float) -> float:
        if cutoff_hz <= 0.0 or dt_s <= 0.0:
            return 1.0
        return float(1.0 - np.exp(-2.0 * np.pi * cutoff_hz * dt_s))

    @staticmethod
    def _extract_controller(payload: dict[str, Any], hand: str) -> dict[str, Any] | None:
        ctrls = payload.get("controllers") or {}
        ctrl = ctrls.get(hand)
        if not isinstance(ctrl, dict):
            return None
        grip = ctrl.get("grip")
        if not isinstance(grip, dict):
            return None
        return ctrl

    def update(
        self, payload: dict[str, Any] | None, *, now_ns: int | None = None
    ) -> dict[str, Any]:
        now = time.monotonic_ns() if now_ns is None else int(now_ns)
        ctrl = self._extract_controller(payload, self.config.hand) if payload else None

        if payload is None or ctrl is None:
            self._clear_clutch()
            self.state = TeleopState.STALE if self._ever_tracked else TeleopState.WAITING
            if self._ever_tracked:
                self._require_release = True
            return self._build_output(
                now_ns=now,
                payload=payload,
                ctrl=None,
                clutch_val=0.0,
                rel_pos=np.zeros(3),
                rel_rot=np.eye(3),
                ee_pos=self._ee_held_pos,
                ee_rot=self._ee_held_rot,
                reference_captured=False,
            )

        recv_ns = int(payload.get("received_monotonic_ns") or now)
        if max(0, now - recv_ns) > int(self.config.stale_timeout_s * 1e9):
            self._clear_clutch()
            self.state = TeleopState.STALE
            self._require_release = True
            return self._build_output(
                now_ns=now,
                payload=payload,
                ctrl=ctrl,
                clutch_val=0.0,
                rel_pos=np.zeros(3),
                rel_rot=np.eye(3),
                ee_pos=self._ee_held_pos,
                ee_rot=self._ee_held_rot,
                reference_captured=False,
            )

        self._ever_tracked = True
        buttons = ctrl.get("buttons") or []
        trigger_val = float(buttons[0]["value"]) if len(buttons) > 0 else 0.0
        grip_val = float(buttons[1]["value"]) if len(buttons) > 1 else 0.0
        clutch_val = trigger_val if self.config.clutch_button == "trigger" else grip_val

        pos_xr = np.asarray(ctrl["grip"]["pos"], dtype=np.float64)
        quat_xr = _unit_quat_xyzw(ctrl["grip"]["quat"])
        rot_xr = Rotation.from_quat(quat_xr).as_matrix()

        if self._require_release:
            self.state = TeleopState.IDLE
            self._clear_clutch()
            if clutch_val <= self.config.release_threshold:
                self._require_release = False
            return self._build_output(
                now_ns=recv_ns,
                payload=payload,
                ctrl=ctrl,
                clutch_val=clutch_val,
                rel_pos=np.zeros(3),
                rel_rot=np.eye(3),
                ee_pos=self._ee_held_pos,
                ee_rot=self._ee_held_rot,
                reference_captured=False,
            )

        reference_captured = False
        if self.state is TeleopState.ACTIVE:
            if clutch_val <= self.config.release_threshold:
                self._clear_clutch()
                self.state = TeleopState.IDLE
                return self._build_output(
                    now_ns=recv_ns,
                    payload=payload,
                    ctrl=ctrl,
                    clutch_val=clutch_val,
                    rel_pos=np.zeros(3),
                    rel_rot=np.eye(3),
                    ee_pos=self._ee_held_pos,
                    ee_rot=self._ee_held_rot,
                    reference_captured=False,
                )
        else:
            if clutch_val < self.config.press_threshold:
                self.state = TeleopState.IDLE
                return self._build_output(
                    now_ns=recv_ns,
                    payload=payload,
                    ctrl=ctrl,
                    clutch_val=clutch_val,
                    rel_pos=np.zeros(3),
                    rel_rot=np.eye(3),
                    ee_pos=self._ee_held_pos,
                    ee_rot=self._ee_held_rot,
                    reference_captured=False,
                )
            # Rising edge: capture reference pose at clutch engage!
            self._ctrl_pos_ref = pos_xr.copy()
            self._ctrl_rot_ref = rot_xr.copy()
            if self.config.accumulate_ee:
                self._ee_ref_pos = self._ee_held_pos.copy()
                self._ee_ref_rot = self._ee_held_rot.copy()
            else:
                self._ee_ref_pos = np.asarray(self.config.ee_init_pos, dtype=np.float64)
                self._ee_ref_rot = Rotation.from_quat(
                    _unit_quat_xyzw(self.config.ee_init_quat_xyzw)
                ).as_matrix()
            self._filtered_rel_pos = np.zeros(3, dtype=np.float64)
            self._filtered_rel_rot = np.eye(3, dtype=np.float64)
            self._last_sample_ns = recv_ns
            self.state = TeleopState.ACTIVE
            reference_captured = True

        assert self._ctrl_pos_ref is not None and self._ctrl_rot_ref is not None
        delta_pos_world = self.config.position_scale * (
            self.xr_to_world @ (pos_xr - self._ctrl_pos_ref)
        )
        delta_rot_xr = rot_xr @ self._ctrl_rot_ref.T
        delta_rot_world = self.xr_to_world @ delta_rot_xr @ self.xr_to_world.T
        if not np.isclose(self.config.orientation_scale, 1.0):
            rotvec = Rotation.from_matrix(delta_rot_world).as_rotvec()
            delta_rot_world = Rotation.from_rotvec(
                self.config.orientation_scale * rotvec
            ).as_matrix()

        # Optional deadband and exponential smoothing (mirrors rebot-vr)
        dt_s = (
            0.0
            if self._last_sample_ns is None
            else max(0.0, (recv_ns - self._last_sample_ns) * 1e-9)
        )
        self._last_sample_ns = recv_ns

        prev_pos = (
            np.zeros(3, dtype=np.float64)
            if self._filtered_rel_pos is None
            else self._filtered_rel_pos
        )
        prev_rot = (
            np.eye(3, dtype=np.float64)
            if self._filtered_rel_rot is None
            else self._filtered_rel_rot
        )

        pos_step = delta_pos_world - prev_pos
        if np.linalg.norm(pos_step) < self.config.position_deadband_m:
            pos_step = np.zeros(3, dtype=np.float64)
        rel_pos = prev_pos + self._filter_alpha(self.config.position_filter_hz, dt_s) * pos_step

        rot_step_vec = Rotation.from_matrix(delta_rot_world @ prev_rot.T).as_rotvec()
        if np.linalg.norm(rot_step_vec) < self.config.orientation_deadband_rad:
            rot_step_vec = np.zeros(3, dtype=np.float64)
        rel_rot = (
            Rotation.from_rotvec(
                self._filter_alpha(self.config.orientation_filter_hz, dt_s) * rot_step_vec
            ).as_matrix()
            @ prev_rot
        )

        self._filtered_rel_pos = rel_pos
        self._filtered_rel_rot = rel_rot

        ee_pos = self._ee_ref_pos + rel_pos
        ee_rot = rel_rot @ self._ee_ref_rot
        self._ee_held_pos = ee_pos.copy()
        self._ee_held_rot = ee_rot.copy()

        return self._build_output(
            now_ns=recv_ns,
            payload=payload,
            ctrl=ctrl,
            clutch_val=clutch_val,
            rel_pos=rel_pos,
            rel_rot=rel_rot,
            ee_pos=ee_pos,
            ee_rot=ee_rot,
            reference_captured=reference_captured,
        )

    def _build_output(
        self,
        *,
        now_ns: int,
        payload: dict[str, Any] | None,
        ctrl: dict[str, Any] | None,
        clutch_val: float,
        rel_pos: np.ndarray,
        rel_rot: np.ndarray,
        ee_pos: np.ndarray,
        ee_rot: np.ndarray,
        reference_captured: bool,
    ) -> dict[str, Any]:
        rel_quat = Rotation.from_matrix(rel_rot).as_quat()
        rel_rpy = Rotation.from_matrix(rel_rot).as_euler("xyz", degrees=True)
        rel_rotvec = Rotation.from_matrix(rel_rot).as_rotvec()
        ee_quat = Rotation.from_matrix(ee_rot).as_quat()
        ee_rpy = Rotation.from_matrix(ee_rot).as_euler("xyz", degrees=True)
        ee_rotvec = Rotation.from_matrix(ee_rot).as_rotvec()

        buttons = (ctrl or {}).get("buttons") or []
        axes = (ctrl or {}).get("axes") or []
        trigger_val = float(buttons[0]["value"]) if len(buttons) > 0 else 0.0
        grip_val = float(buttons[1]["value"]) if len(buttons) > 1 else 0.0
        primary_btn = bool(buttons[4]["pressed"]) if len(buttons) > 4 else False
        secondary_btn = bool(buttons[5]["pressed"]) if len(buttons) > 5 else False
        thumbstick = (
            [float(axes[2]), float(axes[3])]
            if len(axes) >= 4
            else [0.0, 0.0]
        )
        gripper_vel = float(primary_btn) - float(secondary_btn)
        if gripper_vel == 0.0 and grip_val > 0.1:
            gripper_vel = -grip_val

        # Compatibility payload shaped like lerobot-teleoperator-rebot-vr VRFrame / raw_action
        if ctrl is not None:
            xr_pos = np.asarray(ctrl["grip"]["pos"], dtype=np.float64)
            pos_world, quat_world = _transform_pose_to_world(
                xr_pos,
                _unit_quat_xyzw(ctrl["grip"]["quat"]),
                self.xr_to_world,
            )
            controller_pose = {
                "tracked": True,
                "xr_pos_m": [round(float(v), 6) for v in xr_pos],
                "world_pos_m": [round(float(v), 6) for v in pos_world],
            }
            lerobot_vr_action: dict[str, Any] = {
                "grip_pos": pos_world.tolist(),
                "grip_quat": quat_world.tolist(),
                "squeeze": grip_val,
                "trigger": trigger_val,
                "is_tracking": True,
                "received_monotonic_ns": now_ns,
                "tracking_timestamp_ns": int((payload or {}).get("ts", 0)) * 1_000_000,
                "stream_epoch": self._stream_epoch,
                "side": self.config.hand,
                "primary_button": primary_btn,
                "secondary_button": secondary_btn,
            }
        else:
            controller_pose = {
                "tracked": False,
                "xr_pos_m": [0.0, 0.0, 0.0],
                "world_pos_m": [0.0, 0.0, 0.0],
            }
            lerobot_vr_action = {
                "grip_pos": [0.0, 0.0, 0.0],
                "grip_quat": [0.0, 0.0, 0.0, 1.0],
                "squeeze": 0.0,
                "trigger": 0.0,
                "is_tracking": False,
                "received_monotonic_ns": now_ns,
                "tracking_timestamp_ns": 0,
                "stream_epoch": self._stream_epoch,
                "side": self.config.hand,
                "primary_button": False,
                "secondary_button": False,
            }

        return {
            "timestamp_ns": now_ns,
            "hand": self.config.hand,
            "state": self.state.value,
            "active": self.state is TeleopState.ACTIVE,
            "reference_captured": reference_captured,
            "clutch_button": self.config.clutch_button,
            "clutch_value": round(clutch_val, 4),
            "coordinate_frame": "robot_base (X=forward, Y=left, Z=up)",
            "controller_pose": controller_pose,
            "relative_pose": {
                "pos_m": [round(float(v), 6) for v in rel_pos],
                "quat_xyzw": [round(float(v), 6) for v in rel_quat],
                "rpy_deg": [round(float(v), 3) for v in rel_rpy],
                "rotvec_rad": [round(float(v), 6) for v in rel_rotvec],
            },
            "ee_target_pose": {
                "pos_m": [round(float(v), 6) for v in ee_pos],
                "quat_xyzw": [round(float(v), 6) for v in ee_quat],
                "rpy_deg": [round(float(v), 3) for v in ee_rpy],
                "rotvec_rad": [round(float(v), 6) for v in ee_rotvec],
            },
            "gripper": {
                "value": round(grip_val if self.config.clutch_button == "trigger" else trigger_val, 4),
                "vel": round(gripper_vel, 4),
                "source": "grip" if self.config.clutch_button == "trigger" else "trigger",
            },
            "buttons": {
                "trigger": round(trigger_val, 4),
                "grip": round(grip_val, 4),
                "primary": primary_btn,
                "secondary": secondary_btn,
                "thumbstick": [round(v, 4) for v in thumbstick],
            },
            "lerobot_ee_action": {
                "enabled": self.state is TeleopState.ACTIVE,
                "target_x": float(rel_pos[0]) if self.state is TeleopState.ACTIVE else 0.0,
                "target_y": float(rel_pos[1]) if self.state is TeleopState.ACTIVE else 0.0,
                "target_z": float(rel_pos[2]) if self.state is TeleopState.ACTIVE else 0.0,
                "target_wx": float(rel_rotvec[0]) if self.state is TeleopState.ACTIVE else 0.0,
                "target_wy": float(rel_rotvec[1]) if self.state is TeleopState.ACTIVE else 0.0,
                "target_wz": float(rel_rotvec[2]) if self.state is TeleopState.ACTIVE else 0.0,
                "gripper_vel": round(gripper_vel, 4),
            },
            "lerobot_ee_pose_action": {
                "ee.x": float(ee_pos[0]),
                "ee.y": float(ee_pos[1]),
                "ee.z": float(ee_pos[2]),
                "ee.wx": float(ee_rotvec[0]),
                "ee.wy": float(ee_rotvec[1]),
                "ee.wz": float(ee_rotvec[2]),
                "ee.gripper_vel": round(gripper_vel, 4),
            },
            "lerobot_vr_action": lerobot_vr_action,
        }
