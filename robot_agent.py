#!/usr/bin/env python3
"""Remote Robot Host Agent for ReBot B601-RS (runs on the Linux machine with can0).

Exposes a lightweight HTTP/JSON API on port 8770 so the Mac Quest 3 dashboard
can remotely start/stop run_rebot_vr_rs.py, poll can0 joint angles, and view logs.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import platform
import shutil
import signal
import subprocess
import sys
import threading
import time
import types
from collections import deque
from datetime import datetime
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, urlparse

HERE = Path(__file__).resolve().parent
VENDOR_REBOT_ROOT = HERE / "vendor" / "lerobot-teleoperator-rebot-vr"
REBOT_VR_PKG_DIR = (
    VENDOR_REBOT_ROOT / "src" / "lerobot_teleoperator_rebot_vr"
    if VENDOR_REBOT_ROOT.is_dir()
    else (HERE.parent / "lerobot-teleoperator-rebot-vr" / "src" / "lerobot_teleoperator_rebot_vr")
)

JOINT_NAMES = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_yaw",
    "wrist_roll",
    "gripper",
)


def _session_root() -> Path:
    root = Path(os.environ.get("REBOT_TELEOP_LOGS", str(Path.home() / "ReBotTeleopLogs"))) / "sessions"
    root.mkdir(parents=True, exist_ok=True)
    return root


def _check_can0_status() -> tuple[bool, str]:
    if platform.system() != "Linux":
        return True, f"non-linux ({platform.system()})"
    sys_can = Path("/sys/class/net/can0")
    if not sys_can.exists():
        return False, "未检测到 can0 网络接口（请确认 CAN-USB 已插好并加载驱动）"
    operstate = ""
    try:
        operstate = (sys_can / "operstate").read_text(encoding="utf-8").strip().lower()
    except OSError:
        pass
    ip_bin = shutil.which("ip") or "/sbin/ip"
    detail = operstate or "unknown"
    if Path(ip_bin).exists():
        try:
            res = subprocess.run([ip_bin, "-details", "link", "show", "can0"], capture_output=True, text=True, timeout=2.0)
            if res.returncode == 0:
                first_line = res.stdout.splitlines()[0] if res.stdout else ""
                is_up = ("UP" in first_line) or (operstate == "up")
                bitrate = ""
                for line in res.stdout.splitlines():
                    if "bitrate" in line:
                        bitrate = line.strip()
                        break
                detail = f"{'UP' if is_up else 'DOWN'} {bitrate}".strip()
                return is_up, detail
        except Exception:
            pass
    return operstate == "up", detail


def _try_bring_up_can0() -> tuple[bool, str]:
    up, detail = _check_can0_status()
    if up:
        return True, detail
    if platform.system() != "Linux":
        return up, detail
    ip_bin = shutil.which("ip") or "/sbin/ip"
    sudo_bin = shutil.which("sudo")
    if not Path(ip_bin).exists():
        return False, detail
    cmds = [[ip_bin, "link", "set", "can0", "up", "type", "can", "bitrate", "1000000"]]
    if sudo_bin:
        cmds.append([sudo_bin, "-n", ip_bin, "link", "set", "can0", "up", "type", "can", "bitrate", "1000000"])
    for cmd in cmds:
        try:
            res = subprocess.run(cmd, capture_output=True, text=True, timeout=3.0)
            if res.returncode == 0:
                return _check_can0_status()
        except Exception:
            pass
    return _check_can0_status()


class DirectCanReader:
    """Read-only B601-RS CAN angle poller on the robot host."""

    def __init__(self, port: str = "can0", hz: float = 15.0) -> None:
        self.port = port
        self.hz = hz
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.active = False
        self.error = ""
        self.latest: dict[str, Any] = {}

    def _load_rs_connection(self):
        if "lerobot_teleoperator_rebot_vr" not in sys.modules:
            pkg = types.ModuleType("lerobot_teleoperator_rebot_vr")
            pkg.__path__ = [str(REBOT_VR_PKG_DIR)]
            sys.modules["lerobot_teleoperator_rebot_vr"] = pkg
        if "lerobot_teleoperator_rebot_vr.hardware" not in sys.modules:
            hw = types.ModuleType("lerobot_teleoperator_rebot_vr.hardware")
            hw.__path__ = [str(REBOT_VR_PKG_DIR / "hardware")]
            sys.modules["lerobot_teleoperator_rebot_vr.hardware"] = hw
        from lerobot_teleoperator_rebot_vr.hardware.rs import RSConnection
        return RSConnection

    def start(self, *, arm_running: bool = False) -> tuple[bool, str]:
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return True, "already running"
            if arm_running:
                return False, "控制程序正在运行并推送实时流，无需直连 CAN"
            up, detail = _try_bring_up_can0()
            if not up:
                return False, f"can0 未就绪 ({detail})"
            self._stop.clear()
            self.error = ""
            self.active = True
            self._thread = threading.Thread(target=self._run, name="remote-can-poller", daemon=True)
            self._thread.start()
            return True, "started"

    def stop(self) -> None:
        with self._lock:
            self._stop.set()
            th = self._thread
        if th is not None and th.is_alive():
            th.join(timeout=2.0)
        with self._lock:
            self.active = False
            self._thread = None

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {"active": self.active, "error": self.error, "latest": dict(self.latest)}

    def _run(self) -> None:
        conn = None
        try:
            RSConnection = self._load_rs_connection()
            conn = RSConnection(port=self.port, calibrate_gripper=True)
            conn.connect(calibrate=False)
            period = 1.0 / max(1.0, self.hz)
            while not self._stop.is_set():
                t0 = time.monotonic()
                obs = conn.get_observation()
                angles = [float(obs.get(f"{name}.pos", 0.0)) for name in JOINT_NAMES]
                payload = {
                    "connected": True,
                    "source": "can_direct",
                    "state": "CAN_DIRECT",
                    "torque_enabled": False,
                    "feedback_valid": True,
                    "tracking": False,
                    "loop_hz": round(1.0 / max(1e-3, time.monotonic() - t0), 1),
                    "actual_deg": angles,
                    "target_deg": angles,
                    "command_deg": angles,
                }
                with self._lock:
                    self.latest = payload
                    self.error = ""
                remain = period - (time.monotonic() - t0)
                if remain > 0:
                    self._stop.wait(remain)
        except Exception as exc:
            with self._lock:
                self.error = str(exc)
                self.active = False
        finally:
            if conn is not None:
                try:
                    conn.close()
                except Exception:
                    pass
            with self._lock:
                self.active = False


class RemoteArmManager:
    """Manage run_rebot_vr_rs.py on the robot host."""

    def __init__(self, robot_port: str = "can0", python_bin: str = sys.executable) -> None:
        self.robot_port = robot_port
        self.python_bin = python_bin
        self._lock = threading.Lock()
        self._proc: subprocess.Popen[str] | None = None
        self._output: deque[str] = deque(maxlen=120)
        self._session_dir: str | None = None
        self._last_exit_code: int | None = None
        self._last_error: str | None = None

    def _is_running_unlocked(self) -> bool:
        return self._proc is not None and self._proc.poll() is None

    def is_running(self) -> bool:
        with self._lock:
            return self._is_running_unlocked()

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            running = self._is_running_unlocked()
            if not running and self._proc is not None:
                self._last_exit_code = self._proc.returncode
            return {
                "running": running,
                "pid": self._proc.pid if running and self._proc is not None else None,
                "session_dir": self._session_dir,
                "exit_code": self._last_exit_code,
                "error": self._last_error,
                "recent_output": list(self._output)[-12:],
            }

    def start(self, *, telemetry_host: str, can_reader: DirectCanReader, hand: str = "right") -> tuple[bool, str]:
        if hand not in ("left", "right"):
            hand = "right"
        with self._lock:
            if self._is_running_unlocked():
                return True, f"机械臂控制程序已在运行 (PID {self._proc.pid})"

        can_reader.stop()
        up, detail = _try_bring_up_can0()
        if not up:
            msg = f"远程主机 can0 未就绪 ({detail})，请先执行 setup_linux_can_and_agent.sh"
            with self._lock:
                self._last_error = msg
            return False, msg

        runner = HERE / "run_rebot_vr_rs.py"
        cfg = HERE / "rs_mit_split_responsive.yaml"
        if not runner.is_file() or not cfg.is_file():
            return False, f"远程主机缺少脚本或配置: {runner}"

        session_dir = _session_root() / datetime.now().strftime("%Y%m%d_%H%M%S")
        session_dir.mkdir(parents=True, exist_ok=True)
        env = dict(os.environ)
        env["PYTHONUNBUFFERED"] = "1"
        cmd = [
            self.python_bin,
            str(runner),
            "--robot-port", self.robot_port,
            "--hand", hand,
            "--rs-zero-confirmed",
            "--control-config", str(cfg),
            "--telemetry-host", telemetry_host,
            "--csv-log", str(session_dir / "frames.csv"),
        ]
        try:
            proc = subprocess.Popen(
                cmd,
                cwd=str(HERE),
                env=env,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
            )
        except Exception as exc:
            with self._lock:
                self._last_error = str(exc)
            return False, f"启动机械臂程序失败: {exc}"

        with self._lock:
            self._proc = proc
            self._session_dir = str(session_dir)
            self._last_exit_code = None
            self._last_error = None
            self._output.clear()

        def _pump() -> None:
            assert proc.stdout is not None
            for line in proc.stdout:
                txt = line.rstrip("\r\n")
                if txt:
                    with self._lock:
                        self._output.append(txt)
            rc = proc.wait()
            with self._lock:
                self._last_exit_code = rc
                if rc not in (0, None):
                    tail = " | ".join(list(self._output)[-3:])
                    self._last_error = f"进程退出 (code={rc}): {tail}" if tail else f"进程异常退出 (code={rc})"

        threading.Thread(target=_pump, name="remote-arm-stdout", daemon=True).start()
        return True, f"已在远程主机启动 (PID {proc.pid}, telemetry -> {telemetry_host})"

    def stop(self) -> tuple[bool, str]:
        with self._lock:
            proc = self._proc
            if proc is None or proc.poll() is not None:
                return True, "机械臂控制程序未运行"
        try:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=4.0)
            except subprocess.TimeoutExpired:
                proc.terminate()
                try:
                    proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    proc.kill()
            return True, "已停止远程机械臂控制程序"
        except Exception as exc:
            return False, f"停止失败: {exc}"


def _list_sessions() -> list[dict[str, Any]]:
    root = _session_root()
    items: list[dict[str, Any]] = []
    for sdir in sorted(root.iterdir(), key=lambda p: p.name, reverse=True):
        if not sdir.is_dir():
            continue
        shutdown_file = sdir / "frames_shutdown.json"
        frames_file = sdir / "frames.csv"
        shutdown_data = None
        if shutdown_file.is_file():
            try:
                shutdown_data = json.loads(shutdown_file.read_text(encoding="utf-8"))
            except Exception:
                pass
        items.append(
            {
                "id": sdir.name,
                "path": str(sdir),
                "has_frames": frames_file.is_file(),
                "has_shutdown": shutdown_file.is_file(),
                "has_latency": (sdir / "frames_latency_summary.csv").is_file(),
                "frames_size": frames_file.stat().st_size if frames_file.is_file() else 0,
                "shutdown_reason": None if not isinstance(shutdown_data, dict) else shutdown_data.get("reason"),
                "disable_verified": None if not isinstance(shutdown_data, dict) else shutdown_data.get("disable_verified"),
            }
        )
    return items[:40]


def _read_session_detail(sid: str) -> dict[str, Any] | None:
    if not sid or "/" in sid or "\\" in sid or ".." in sid:
        return None
    sdir = _session_root() / sid
    if not sdir.is_dir():
        return None
    shutdown = None
    if (sdir / "frames_shutdown.json").is_file():
        try:
            shutdown = json.loads((sdir / "frames_shutdown.json").read_text(encoding="utf-8"))
        except Exception:
            pass
    latency = []
    if (sdir / "frames_latency_summary.csv").is_file():
        with (sdir / "frames_latency_summary.csv").open("r", encoding="utf-8", errors="replace") as f:
            latency = list(csv.DictReader(f))
    tail_rows: list[dict[str, str]] = []
    frames_file = sdir / "frames.csv"
    total_rows = 0
    fault_rows = 0
    if frames_file.is_file():
        ring: deque[dict[str, str]] = deque(maxlen=60)
        with frames_file.open("r", encoding="utf-8", errors="replace") as f:
            for row in csv.DictReader(f):
                total_rows += 1
                if str(row.get("feedback_valid", "")).lower() in ("false", "0") or row.get("state") in ("HOLD", "STALE"):
                    fault_rows += 1
                ring.append(row)
        tail_rows = list(ring)
    return {
        "id": sid,
        "path": str(sdir),
        "total_rows": total_rows,
        "fault_rows": fault_rows,
        "shutdown": shutdown,
        "latency": latency,
        "tail_rows": tail_rows,
    }


def make_handler(arm_mgr: RemoteArmManager, can_reader: DirectCanReader):
    class AgentHandler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:
            return

        def _send_json(self, code: int, data: dict[str, Any]) -> None:
            body = json.dumps(data, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            path = parsed.path
            qs = parse_qs(parsed.query)

            if path == "/api/health":
                up, detail = _check_can0_status()
                self._send_json(HTTPStatus.OK, {"ok": True, "platform": platform.system(), "can0_up": up, "can0_detail": detail})
                return
            if path == "/api/status":
                up, detail = _check_can0_status()
                self._send_json(
                    HTTPStatus.OK,
                    {
                        "ok": True,
                        "platform": platform.system(),
                        "can0_up": up,
                        "can0_detail": detail,
                        "arm_proc": arm_mgr.snapshot(),
                        "can_poll": can_reader.snapshot(),
                    },
                )
                return
            if path == "/api/arm/start":
                th = (qs.get("telemetry_host") or [""])[0].strip() or self.client_address[0]
                hand = (qs.get("hand") or ["right"])[0].strip().lower()
                if hand not in ("left", "right"):
                    hand = "right"
                ok, msg = arm_mgr.start(telemetry_host=th, can_reader=can_reader, hand=hand)
                self._send_json(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, {"ok": ok, "message": msg, "hand": hand, "arm_proc": arm_mgr.snapshot()})
                return
            if path == "/api/arm/stop":
                ok, msg = arm_mgr.stop()
                self._send_json(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, {"ok": ok, "message": msg, "arm_proc": arm_mgr.snapshot()})
                return
            if path == "/api/can/start":
                ok, msg = can_reader.start(arm_running=arm_mgr.is_running())
                self._send_json(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, {"ok": ok, "message": msg, "can_poll": can_reader.snapshot()})
                return
            if path == "/api/can/stop":
                can_reader.stop()
                self._send_json(HTTPStatus.OK, {"ok": True, "message": "stopped", "can_poll": can_reader.snapshot()})
                return
            if path == "/api/logs/sessions":
                self._send_json(HTTPStatus.OK, {"sessions": _list_sessions()})
                return
            if path == "/api/logs/session":
                sid = (qs.get("id") or [""])[0]
                detail = _read_session_detail(sid)
                if detail is None:
                    self._send_json(HTTPStatus.NOT_FOUND, {"error": "not found"})
                else:
                    self._send_json(HTTPStatus.OK, detail)
                return
            self._send_json(HTTPStatus.NOT_FOUND, {"error": "not found"})

    return AgentHandler


def main() -> None:
    parser = argparse.ArgumentParser(description="ReBot B601-RS Remote Linux Host Agent")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8770)
    parser.add_argument("--robot-port", default="can0")
    parser.add_argument("--python", default=sys.executable)
    args = parser.parse_args()

    arm_mgr = RemoteArmManager(robot_port=args.robot_port, python_bin=args.python)
    can_reader = DirectCanReader(port=args.robot_port)
    up, detail = _check_can0_status()
    print(f"[ReBot Agent] Listening on http://{args.host}:{args.port} (robot_port={args.robot_port}, can0={detail}, up={up})", flush=True)
    server = ThreadingHTTPServer((args.host, args.port), make_handler(arm_mgr, can_reader))
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        can_reader.stop()
        arm_mgr.stop()
        server.server_close()


if __name__ == "__main__":
    main()
