"""Configuration for the Meta Quest 3 LeRobot teleoperator."""

from __future__ import annotations

from dataclasses import dataclass

from lerobot.teleoperators.config import TeleoperatorConfig


@TeleoperatorConfig.register_subclass("quest3")
@dataclass(kw_only=True)
class Quest3TeleopConfig(TeleoperatorConfig):
    """Configuration for connecting LeRobot to the Quest 3 pose server."""

    host: str = "127.0.0.1"
    tcp_port: int = 8766
    hand: str = "right"  # "left" or "right"
    robot_model: str = "b601_rs"  # "b601_rs" or "b601_dm"
    output_mode: str = "rebot_joints"  # "rebot_joints", "ee_delta", "ee_pose", or "vr_frame"
    stale_timeout_s: float = 0.5
    connect_timeout_s: float = 2.0
    position_scale: float = 1.0
    orientation_scale: float = 1.0

    def __post_init__(self) -> None:
        if self.hand not in ("left", "right"):
            raise ValueError("hand must be 'left' or 'right'")
        if self.robot_model not in ("b601_rs", "b601_dm"):
            raise ValueError("robot_model must be 'b601_rs' or 'b601_dm'")
        if self.output_mode not in ("rebot_joints", "ee_delta", "ee_pose", "vr_frame"):
            raise ValueError(
                "output_mode must be 'rebot_joints', 'ee_delta', 'ee_pose', or 'vr_frame'"
            )
