#!/usr/bin/env python3
"""Analyze a teleoperation session log directory to pinpoint motor disable/fault causes."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import sys


SESSIONS_ROOT = Path(__file__).resolve().parent / "logs" / "sessions"
JOINT_NAMES = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_yaw",
    "wrist_roll",
    "gripper",
)


def _pick_session_dir(target: Path | None) -> Path:
    if target is not None:
        return target.resolve()
    if not SESSIONS_ROOT.is_dir():
        raise FileNotFoundError(f"未找到日志根目录: {SESSIONS_ROOT}")
    dirs = sorted([p for p in SESSIONS_ROOT.iterdir() if p.is_dir()], key=lambda p: p.name)
    if not dirs:
        raise FileNotFoundError(f"目录下暂无任何会话日志: {SESSIONS_ROOT}")
    return dirs[-1]


def _load_json(path: Path) -> dict | None:
    if not path.is_file():
        return None
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return None


def _load_events(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    events = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            events.append(json.loads(line))
        except Exception:
            continue
    return events


def _summarize_csv(csv_path: Path) -> dict[str, object]:
    if not csv_path.is_file():
        return {}
    total = 0
    invalid = 0
    max_read_ms = 0.0
    max_send_ms = 0.0
    disabled_samples: list[tuple[int, str]] = []
    seen_nonzero: set[str] = set()
    with csv_path.open("r", encoding="utf-8", newline="") as fp:
        reader = csv.DictReader(fp)
        for row in reader:
            total += 1
            if row.get("feedback_valid") == "False":
                invalid += 1
            for key, is_send in (("feedback_read_ms", False), ("send_action_ms", True)):
                val = row.get(key)
                if val:
                    try:
                        f = float(val)
                        if is_send:
                            max_send_ms = max(max_send_ms, f)
                        else:
                            max_read_ms = max(max_read_ms, f)
                    except ValueError:
                        pass
            for j in JOINT_NAMES[:6]:
                st_raw = row.get(f"motor_status_{j}_code")
                if not st_raw:
                    continue
                try:
                    st = int(float(st_raw))
                except ValueError:
                    continue
                if st != 0:
                    seen_nonzero.add(j)
                elif j in seen_nonzero and len(disabled_samples) < 10:
                    disabled_samples.append((total, j))
    return {
        "total_frames": total,
        "invalid_frames": invalid,
        "max_read_ms": round(max_read_ms, 2),
        "max_send_ms": round(max_send_ms, 2),
        "status_dropped_samples": disabled_samples,
    }


def _fmt_motor_line(joint: str, info: dict) -> str:
    cached = info.get("cached") or {}
    errs = info.get("errors") or {}
    f_rep = info.get("fault_report") or {}
    labels = info.get("fault_labels") or info.get("fault_report_labels") or []
    return (
        f"  {joint:13s} | status={cached.get('status_code')} fault={cached.get('fault_code')} "
        f"fault_rep=({f_rep.get('fault')},{f_rep.get('warning')}) "
        f"vbus={info.get('vbus_v')}V iq={info.get('iq_filtered_a')}A "
        f"t_mos={cached.get('t_mos_c')}C pos={info.get('pos_deg')}deg "
        f"mode={info.get('run_mode_raw')} labels={labels} errs={errs}"
    )


def analyze(session_dir: Path) -> None:
    print(f"=== 会话日志分析: {session_dir} ===")
    events = _load_events(session_dir / "events.jsonl")
    fault_report = _load_json(session_dir / "fault_report.json")
    shutdown = _load_json(session_dir / "frames_shutdown.json")
    csv_summary = _summarize_csv(session_dir / "frames.csv")

    start_ev = next((e for e in events if e.get("event") == "session_start"), None)
    end_ev = next((e for e in reversed(events) if e.get("event") == "session_end"), None)
    if start_ev:
        print(
            f"开始时间: {start_ev.get('ts_iso')} | 模式={start_ev.get('motor_control_mode')} "
            f"配置={start_ev.get('control_config')}"
        )
        print(f"MIT 参数: kp={start_ev.get('mit_kp')} kd={start_ev.get('mit_kd')}")
    if end_ev:
        print(
            f"结束时间: {end_ev.get('ts_iso')} | stop_signal={end_ev.get('stop_signal')} "
            f"zero_return={end_ev.get('zero_return_completed')} "
            f"torque_disabled={end_ev.get('torque_disabled')} "
            f"fault_retain={end_ev.get('preserve_torque_for_feedback_fault')}"
        )

    if csv_summary:
        print(
            f"帧统计: 总帧数={csv_summary['total_frames']}, 无效帧={csv_summary['invalid_frames']}, "
            f"最大读反馈耗时={csv_summary['max_read_ms']}ms, 最大发送耗时={csv_summary['max_send_ms']}ms"
        )
        if csv_summary["status_dropped_samples"]:
            print(f"!! CSV 中检测到状态码从非0掉回0: {csv_summary['status_dropped_samples']}")

    unexpected = [e for e in events if e.get("event") == "unexpected_motor_disabled"]
    fb_fails = [e for e in events if e.get("event") == "feedback_failure"]
    if unexpected:
        print(f"\n[关键告警] 检测到 {len(unexpected)} 次运行中电机状态意外掉为 0 (掉使能):")
        for ev in unexpected[:5]:
            print(f"  - {ev.get('ts_iso')} joint={ev.get('joint')} fault_labels={ev.get('fault_labels')}")
    if fb_fails:
        print(f"\n[反馈异常] 共记录 {len(fb_fails)} 次反馈失败:")
        for ev in fb_fails[:5]:
            print(
                f"  - {ev.get('ts_iso')} streak={ev.get('streak')} err={ev.get('error')} "
                f"faulted={ev.get('faulted_motors')}"
            )
        if len(fb_fails) > 5:
            print(f"  ... (其余 {len(fb_fails) - 5} 条见 events.jsonl)")

    if fault_report:
        print(f"\n[故障快照] reason={fault_report.get('reason')}")
        hw = fault_report.get("hardware_snapshot") or {}
        for j in JOINT_NAMES:
            if j in hw and isinstance(hw[j], dict):
                print(_fmt_motor_line(j, hw[j]))
        recent = fault_report.get("recent_frames") or []
        if recent:
            print(f"\n[故障前最近 {min(10, len(recent))} 帧轨迹/延时]")
            for fr in recent[-10:]:
                print(
                    f"  state={fr.get('state')} valid={fr.get('feedback_valid')} "
                    f"read={fr.get('read_ms')}ms send={fr.get('send_ms')}ms "
                    f"q={fr.get('actual_deg')}"
                )
    elif not unexpected and not fb_fails:
        print("\n本次会话未记录到故障或意外掉使能事件。")

    if shutdown:
        print(
            f"\n[退出策略] disable_requested={shutdown.get('disable_requested')} "
            f"close_bus={shutdown.get('close_bus_completed')} errors={shutdown.get('cleanup_errors')}"
        )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "session_dir",
        nargs="?",
        type=Path,
        default=None,
        help="会话日志目录路径（默认自动选择 logs/sessions 下最新一次会话）",
    )
    args = parser.parse_args()
    try:
        target = _pick_session_dir(args.session_dir)
        analyze(target)
    except Exception as exc:
        print(f"分析失败: {exc}", file=sys.stderr)
        raise SystemExit(1)


if __name__ == "__main__":
    main()
