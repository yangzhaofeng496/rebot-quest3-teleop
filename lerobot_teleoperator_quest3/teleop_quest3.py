"""Meta Quest 3 Teleoperator implementation for LeRobot 0.4.x."""

from __future__ import annotations

import json
import logging
import socket
import threading
import time
from typing import Any

from lerobot.processor import RobotAction
from lerobot.teleoperators.teleoperator import Teleoperator
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected

from .config_quest3 import Quest3TeleopConfig

logger = logging.getLogger(__name__)


class Quest3Teleop(Teleoperator):
    """LeRobot Teleoperator reading clutch-relative 6DoF poses from Quest 3."""

    config_class = Quest3TeleopConfig
    name = "quest3"

    def __init__(self, config: Quest3TeleopConfig) -> None:
        super().__init__(config)
        self.config = config
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._sock: socket.socket | None = None
        self._latest_packet: dict[str, Any] | None = None
        self._latest_recv_mono: float = 0.0
        self._connected = False

    @property
    def action_features(self) -> dict[str, type]:
        if self.config.output_mode == "rebot_joints":
            return {
                "shoulder_pan.pos": float,
                "shoulder_lift.pos": float,
                "elbow_flex.pos": float,
                "wrist_flex.pos": float,
                "wrist_yaw.pos": float,
                "wrist_roll.pos": float,
                "gripper.pos": float,
            }
        if self.config.output_mode == "ee_pose":
            return {
                "ee.x": float,
                "ee.y": float,
                "ee.z": float,
                "ee.wx": float,
                "ee.wy": float,
                "ee.wz": float,
                "ee.gripper_vel": float,
            }
        if self.config.output_mode == "vr_frame":
            return {
                "grip_pos": list,
                "grip_quat": list,
                "squeeze": float,
                "trigger": float,
                "is_tracking": bool,
                "received_monotonic_ns": int,
                "tracking_timestamp_ns": int,
                "stream_epoch": int,
                "side": str,
                "primary_button": bool,
                "secondary_button": bool,
            }
        # Default "ee_delta" matches LeRobot EEReferenceAndDelta / MapPhoneActionToRobotAction
        return {
            "enabled": bool,
            "target_x": float,
            "target_y": float,
            "target_z": float,
            "target_wx": float,
            "target_wy": float,
            "target_wz": float,
            "gripper_vel": float,
        }

    @property
    def feedback_features(self) -> dict[str, type]:
        return {}

    @property
    def is_connected(self) -> bool:
        return self._connected

    @property
    def is_calibrated(self) -> bool:
        return True

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        del calibrate
        self._stop_event.clear()
        self._connected = True
        self._thread = threading.Thread(
            target=self._reader_loop, name="quest3-tcp-reader", daemon=True
        )
        self._thread.start()
        logger.info(
            "Quest3Teleop listening to tcp://%s:%s (hand=%s, mode=%s)",
            self.config.host,
            self.config.tcp_port,
            self.config.hand,
            self.config.output_mode,
        )

    def calibrate(self) -> None:
        pass

    def configure(self) -> None:
        pass

    def send_feedback(self, feedback: dict[str, Any]) -> None:
        del feedback

    @check_if_not_connected
    def get_action(self) -> RobotAction:
        with self._lock:
            pkt = self._latest_packet
            age_s = time.monotonic() - self._latest_recv_mono

        if pkt is None or age_s > self.config.stale_timeout_s:
            return self._safe_default_action()

        hand_data = (pkt.get("hands") or {}).get(self.config.hand)
        if not isinstance(hand_data, dict):
            return self._safe_default_action()

        if self.config.output_mode == "rebot_joints":
            ik = hand_data.get("rebot_ik")
            if isinstance(ik, dict) and isinstance(ik.get("joint_action_deg"), dict):
                return {k: float(v) for k, v in ik["joint_action_deg"].items()}
            return self._safe_default_action()

        if self.config.output_mode == "ee_pose":
            raw = hand_data.get("lerobot_ee_pose_action")
            if isinstance(raw, dict):
                return {
                    "ee.x": float(raw["ee.x"]) * self.config.position_scale,
                    "ee.y": float(raw["ee.y"]) * self.config.position_scale,
                    "ee.z": float(raw["ee.z"]) * self.config.position_scale,
                    "ee.wx": float(raw["ee.wx"]) * self.config.orientation_scale,
                    "ee.wy": float(raw["ee.wy"]) * self.config.orientation_scale,
                    "ee.wz": float(raw["ee.wz"]) * self.config.orientation_scale,
                    "ee.gripper_vel": float(raw["ee.gripper_vel"]),
                }
            return self._safe_default_action()

        if self.config.output_mode == "vr_frame":
            raw = hand_data.get("lerobot_vr_action")
            if isinstance(raw, dict):
                return dict(raw)
            return self._safe_default_action()

        raw = hand_data.get("lerobot_ee_action")
        if not isinstance(raw, dict):
            return self._safe_default_action()
        enabled = bool(raw["enabled"])
        return {
            "enabled": enabled,
            "target_x": float(raw["target_x"]) * self.config.position_scale if enabled else 0.0,
            "target_y": float(raw["target_y"]) * self.config.position_scale if enabled else 0.0,
            "target_z": float(raw["target_z"]) * self.config.position_scale if enabled else 0.0,
            "target_wx": float(raw["target_wx"]) * self.config.orientation_scale if enabled else 0.0,
            "target_wy": float(raw["target_wy"]) * self.config.orientation_scale if enabled else 0.0,
            "target_wz": float(raw["target_wz"]) * self.config.orientation_scale if enabled else 0.0,
            "gripper_vel": float(raw["gripper_vel"]),
        }

    def _safe_default_action(self) -> RobotAction:
        if self.config.output_mode == "rebot_joints":
            if self.config.robot_model == "b601_rs":
                return {
                    "shoulder_pan.pos": 0.0,
                    "shoulder_lift.pos": 45.8366,
                    "elbow_flex.pos": 45.8366,
                    "wrist_flex.pos": 0.0,
                    "wrist_yaw.pos": 0.0,
                    "wrist_roll.pos": 0.0,
                    "gripper.pos": 310.12,
                }
            return {
                "shoulder_pan.pos": 0.0,
                "shoulder_lift.pos": -45.8366,
                "elbow_flex.pos": -45.8366,
                "wrist_flex.pos": 0.0,
                "wrist_yaw.pos": 0.0,
                "wrist_roll.pos": 0.0,
                "gripper.pos": -90.0,
            }
        if self.config.output_mode == "ee_pose":
            return {
                "ee.x": 0.0,
                "ee.y": 0.0,
                "ee.z": 0.0,
                "ee.wx": 0.0,
                "ee.wy": 0.0,
                "ee.wz": 0.0,
                "ee.gripper_vel": 0.0,
            }
        if self.config.output_mode == "vr_frame":
            return {
                "grip_pos": [0.0, 0.0, 0.0],
                "grip_quat": [0.0, 0.0, 0.0, 1.0],
                "squeeze": 0.0,
                "trigger": 0.0,
                "is_tracking": False,
                "received_monotonic_ns": time.monotonic_ns(),
                "tracking_timestamp_ns": 0,
                "stream_epoch": 0,
                "side": self.config.hand,
                "primary_button": False,
                "secondary_button": False,
            }
        return {
            "enabled": False,
            "target_x": 0.0,
            "target_y": 0.0,
            "target_z": 0.0,
            "target_wx": 0.0,
            "target_wy": 0.0,
            "target_wz": 0.0,
            "gripper_vel": 0.0,
        }

    @check_if_not_connected
    def disconnect(self) -> None:
        self._connected = False
        self._stop_event.set()
        sock = self._sock
        self._sock = None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.5)
        self._thread = None

    def _reader_loop(self) -> None:
        while not self._stop_event.is_set():
            sock: socket.socket | None = None
            try:
                sock = socket.create_connection(
                    (self.config.host, self.config.tcp_port),
                    timeout=self.config.connect_timeout_s,
                )
                sock.settimeout(1.0)
                self._sock = sock
                with sock.makefile("r", encoding="utf-8") as stream:
                    while not self._stop_event.is_set():
                        try:
                            line = stream.readline()
                        except socket.timeout:
                            continue
                        if not line:
                            break
                        try:
                            pkt = json.loads(line)
                        except json.JSONDecodeError:
                            continue
                        with self._lock:
                            self._latest_packet = pkt
                            self._latest_recv_mono = time.monotonic()
            except OSError:
                time.sleep(0.25)
            finally:
                self._sock = None
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass
