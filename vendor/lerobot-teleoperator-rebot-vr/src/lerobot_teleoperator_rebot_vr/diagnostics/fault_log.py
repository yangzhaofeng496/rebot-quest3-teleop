"""Flight-recorder and fault diagnostic logging for teleoperation sessions."""

from __future__ import annotations

from collections import deque
from datetime import datetime
import json
import logging
import math
from pathlib import Path
import time
import traceback
from typing import Any

from ..constants import JOINT_NAMES

logger = logging.getLogger(__name__)

_ROBSTRIDE_FAULT_BITS: tuple[tuple[int, str], ...] = (
    (0, "motor_overtemp (过温 >=145C)"),
    (1, "driver_ic_fault (驱动芯片/过流/欠压保护 0x02)"),
    (2, "undervoltage (母线欠压)"),
    (3, "overvoltage (母线过压)"),
    (4, "phase_a_overcurrent (A相过流)"),
    (5, "phase_b_overcurrent (B相过流)"),
    (6, "phase_c_overcurrent (C相过流)"),
    (7, "encoder_uncalibrated (编码器未标定)"),
    (14, "stall_overload (堵转/I2t过载)"),
)


def decode_robstride_fault_bits(bits: int | None) -> list[str]:
    """Decode RobStride status/fault bitfield into human-readable labels."""
    if not bits:
        return []
    val = int(bits)
    labels = [desc for bit, desc in _ROBSTRIDE_FAULT_BITS if val & (1 << bit)]
    known_mask = sum(1 << bit for bit, _ in _ROBSTRIDE_FAULT_BITS)
    unknown = val & ~known_mask
    if unknown:
        labels.append(f"unknown_bits(0x{unknown:x})")
    return labels


def _sanitize_json(obj: Any) -> Any:
    if obj is None or isinstance(obj, (bool, int, str)):
        return obj
    if isinstance(obj, float):
        return obj if math.isfinite(obj) else None
    if isinstance(obj, Path):
        return str(obj)
    if isinstance(obj, dict):
        return {str(k): _sanitize_json(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_sanitize_json(v) for v in obj]
    if hasattr(obj, "tolist"):
        return _sanitize_json(obj.tolist())
    return str(obj)


class SessionFaultLogger:
    """Persist runtime logs, ring-buffer frames, and post-fault hardware dumps."""

    def __init__(self, log_dir: Path | None, *, ring_size: int = 150) -> None:
        self.log_dir = None if log_dir is None else Path(log_dir)
        self._frames: deque[dict[str, Any]] = deque(maxlen=ring_size)
        self._events_fp = None
        self._file_handler: logging.FileHandler | None = None
        self._ever_nonzero_status: set[str] = set()
        self._unexpected_disable_logged: set[str] = set()
        self._fault_streak = 0
        self._closed = False
        self._fault_summary: list[dict[str, Any]] = []

        if self.log_dir is not None:
            self.log_dir.mkdir(parents=True, exist_ok=True)
            self._events_fp = (self.log_dir / "events.jsonl").open(
                "a", encoding="utf-8", buffering=1
            )
            handler = logging.FileHandler(
                self.log_dir / "session.log", encoding="utf-8"
            )
            handler.setFormatter(
                logging.Formatter("%(asctime)s %(levelname)s %(name)s: %(message)s")
            )
            logging.getLogger("lerobot_teleoperator_rebot_vr").addHandler(handler)
            self._file_handler = handler

    @property
    def enabled(self) -> bool:
        return self.log_dir is not None

    def record_event(self, kind: str, **fields: Any) -> None:
        """Append one timestamped JSONL event immediately."""
        payload = {
            "ts_iso": datetime.now().isoformat(timespec="milliseconds"),
            "ts_ns": time.time_ns(),
            "mono_ns": time.monotonic_ns(),
            "event": kind,
            **_sanitize_json(fields),
        }
        if kind in ("feedback_failure", "unexpected_motor_disabled", "robot_connect_failed"):
            self._fault_summary.append(payload)
            if len(self._fault_summary) > 40:
                self._fault_summary = self._fault_summary[-40:]
        if self._events_fp is None:
            return
        try:
            self._events_fp.write(json.dumps(payload, ensure_ascii=False) + "\n")
            self._events_fp.flush()
        except Exception:
            logger.exception("failed writing diagnostic event %s", kind)

    def reset_motor_enable_tracking(self) -> None:
        """Reset enabled-motor baseline across intentional B-button torque toggles."""
        self._ever_nonzero_status.clear()
        self._unexpected_disable_logged.clear()

    def _collect_live_details(self, robot) -> dict[str, dict[str, Any]]:
        if robot is None:
            return {}
        details = getattr(robot, "last_feedback_details", None)
        if isinstance(details, dict) and details:
            return {str(k): dict(v) for k, v in details.items()}
        snap = getattr(robot, "snapshot_cached_states", None)
        if callable(snap):
            return snap()
        return {}

    def observe_frame(
        self,
        *,
        status,
        feedback_read_ms: float,
        send_action_ms: float,
        robot,
        torque_disabled: bool,
        mit_feedforward_nm: list[float] | None = None,
    ) -> None:
        """Record one control cycle into the ring buffer and check status drops."""
        details = self._collect_live_details(robot)
        if status.feedback_valid:
            self._fault_streak = 0

        if not torque_disabled:
            for joint, info in details.items():
                st_code = info.get("status_code")
                fault_code = info.get("fault_code")
                if st_code is not None and int(st_code) != 0:
                    self._ever_nonzero_status.add(joint)
                    self._unexpected_disable_logged.discard(joint)
                elif (
                    st_code is not None
                    and int(st_code) == 0
                    and joint in self._ever_nonzero_status
                    and joint not in self._unexpected_disable_logged
                ):
                    self._unexpected_disable_logged.add(joint)
                    logger.error(
                        "[FAULT_LOG] Motor %s status_code dropped to 0 (unexpected disable) "
                        "while torque_disabled=False! cached=%s",
                        joint,
                        details.get(joint),
                    )
                    self.record_event(
                        "unexpected_motor_disabled",
                        joint=joint,
                        fault_labels=decode_robstride_fault_bits(fault_code),
                        motor_details=details,
                        pre_fault_frames=list(self._frames)[-30:],
                    )

        entry = {
            "ts_ns": time.time_ns(),
            "mono_ns": time.monotonic_ns(),
            "state": status.state.value,
            "feedback_valid": bool(status.feedback_valid),
            "loop_hz": None if status.control_loop_hz is None else round(float(status.control_loop_hz), 1),
            "read_ms": round(float(feedback_read_ms), 2),
            "send_ms": round(float(send_action_ms), 2),
            "actual_deg": [round(float(v), 2) if math.isfinite(float(v)) else None for v in status.actual_deg],
            "target_deg": [round(float(v), 2) if math.isfinite(float(v)) else None for v in status.target_deg],
            "command_deg": [round(float(v), 2) if math.isfinite(float(v)) else None for v in status.command_deg],
            "trigger": round(float(status.trigger), 3),
            "mit_ff_nm": mit_feedforward_nm,
            "motors": {
                joint: {
                    k: info[k]
                    for k in ("status_code", "fault_code", "torq_nm", "t_mos_c", "read_ms", "read_error")
                    if k in info
                }
                for joint, info in details.items()
            },
        }
        self._frames.append(_sanitize_json(entry))

    def record_feedback_failure(
        self,
        exc: Exception,
        robot,
        *,
        torque_disabled: bool,
    ) -> None:
        """Log per-motor details and recent frames whenever get_observation fails."""
        self._fault_streak += 1
        details = self._collect_live_details(robot)
        faulted = {
            joint: {
                **info,
                "fault_labels": decode_robstride_fault_bits(info.get("fault_code")),
            }
            for joint, info in details.items()
            if info.get("read_error") or info.get("fault_code")
        }
        self.record_event(
            "feedback_failure",
            streak=self._fault_streak,
            torque_disabled=torque_disabled,
            error=str(exc),
            faulted_motors=faulted,
            all_motors=details,
            pre_fault_frames=list(self._frames)[-30:] if self._fault_streak == 1 else None,
        )

    def write_fault_report(
        self,
        reason: str,
        *,
        robot=None,
        exc: BaseException | None = None,
    ) -> Path | None:
        """Query read-only hardware diagnostics (before bus close) and write fault_report.json."""
        hw_diag = {}
        collector = getattr(robot, "collect_fault_diagnostics", None)
        if callable(collector):
            try:
                hw_diag = collector(timeout_ms=80)
                for info in hw_diag.values():
                    cached = info.get("cached") or {}
                    f_code = cached.get("fault_code")
                    if f_code:
                        info["fault_labels"] = decode_robstride_fault_bits(f_code)
                    f_rep = (info.get("fault_report") or {}).get("fault")
                    if f_rep:
                        info["fault_report_labels"] = decode_robstride_fault_bits(f_rep)
            except Exception as diag_exc:
                hw_diag = {"collector_error": str(diag_exc)}

        report = _sanitize_json(
            {
                "generated_at": datetime.now().isoformat(timespec="milliseconds"),
                "reason": reason,
                "exception": None if exc is None else repr(exc),
                "traceback": None if exc is None else traceback.format_exception(type(exc), exc, exc.__traceback__),
                "hardware_snapshot": hw_diag,
                "fault_events": self._fault_summary,
                "recent_frames": list(self._frames)[-60:],
            }
        )
        self.record_event("fault_report_written", reason=reason, hardware_snapshot=hw_diag)

        if self.log_dir is None:
            return None
        out_path = self.log_dir / "fault_report.json"
        try:
            out_path.write_text(
                json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
            self._print_fault_banner(reason, hw_diag, out_path)
            return out_path
        except Exception:
            logger.exception("failed writing %s", out_path)
            return None

    def _print_fault_banner(
        self,
        reason: str,
        hw_diag: dict[str, Any],
        out_path: Path,
    ) -> None:
        print(f"\n[DIAGNOSTIC] Fault report saved: {out_path}", flush=True)
        print(f"[DIAGNOSTIC] Reason: {reason}", flush=True)
        for joint in JOINT_NAMES:
            info = hw_diag.get(joint)
            if not isinstance(info, dict):
                continue
            cached = info.get("cached") or {}
            errs = info.get("errors") or {}
            f_rep = info.get("fault_report") or {}
            labels = info.get("fault_labels") or info.get("fault_report_labels") or []
            if errs or labels or cached.get("status_code") == 0:
                print(
                    f"  - {joint:13s}: status={cached.get('status_code')} "
                    f"fault={cached.get('fault_code')} fault_rep={f_rep} "
                    f"vbus={info.get('vbus_v')} t_mos={cached.get('t_mos_c')} "
                    f"labels={labels} errs={errs}",
                    flush=True,
                )

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        if self._events_fp is not None:
            try:
                self._events_fp.flush()
                self._events_fp.close()
            except Exception:
                pass
            self._events_fp = None
        if self._file_handler is not None:
            try:
                logging.getLogger("lerobot_teleoperator_rebot_vr").removeHandler(
                    self._file_handler
                )
                self._file_handler.close()
            except Exception:
                pass
            self._file_handler = None
