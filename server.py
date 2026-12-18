#!/usr/bin/env python3
"""Quest 3 WebXR -> Robot Teleoperation Pose Server.

Receives WebXR controller poses from Meta Quest 3 over WebSocket, applies
clutch-relative pose mapping (inspired by Seeed-Projects/lerobot-teleoperator-rebot-vr),
and outputs robot-ready teleoperation targets when the index trigger is pressed.
"""

from __future__ import annotations

import argparse
import asyncio
import ctypes
import json
import math
import os
import re
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import types
from collections import deque
from datetime import datetime
from http import HTTPStatus
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, unquote
from urllib.request import Request as UrlRequest, urlopen

from websockets.asyncio.server import ServerConnection, serve
from websockets.datastructures import Headers
from websockets.http11 import Request, Response

from teleop_mapper import RelativePoseMapper, TeleopConfig

try:
    from rebot_ik import RebotSplitIKSession
except Exception as _rebot_ik_import_err:  # pragma: no cover
    RebotSplitIKSession = None
    REBOT_IK_IMPORT_ERR = str(_rebot_ik_import_err)
else:
    REBOT_IK_IMPORT_ERR = ""

HTML_PATH = Path(__file__).with_name("index.html")
DASHBOARD_HTML_PATH = Path(__file__).with_name("dashboard.html")
LOGS_HTML_PATH = Path(__file__).with_name("logs.html")
VENDOR_THREE_DIR = (Path(__file__).resolve().parent / "vendor" / "three").resolve()
URDF_RS_DIR = (
    Path(__file__).resolve().parent / "vendor" / "reBotArm_control_py" / "urdf" / "RS"
).resolve()
def _find_rebot_site_packages() -> Path | None:
    env_sp = os.environ.get("REBOT_SITE_PACKAGES")
    if env_sp and Path(env_sp).is_dir():
        return Path(env_sp)
    for base in (Path.home() / "miniconda3", Path.home() / "anaconda3", Path.home() / "mambaforge"):
        for candidate in base.glob("envs/rebot/lib/python3.*/site-packages"):
            if candidate.is_dir():
                return candidate
    return None


def _find_rebot_vr_pkg_dir() -> Path:
    here = Path(__file__).resolve().parent
    vendored = here / "vendor" / "lerobot-teleoperator-rebot-vr" / "src" / "lerobot_teleoperator_rebot_vr"
    if vendored.is_dir():
        return vendored
    return here.parent / "lerobot-teleoperator-rebot-vr" / "src" / "lerobot_teleoperator_rebot_vr"


REBOT_SITE_PACKAGES = _find_rebot_site_packages()
REBOT_VR_PKG_DIR = _find_rebot_vr_pkg_dir()

LATEST_TELEOP: dict[str, Any] = {}
ROBOT_UDP_TELEMETRY: dict[str, Any] = {}
ROBOT_UDP_MONO: float = 0.0
ROBOT_UDP_TELEMETRY_BY_SIDE: dict[str, dict[str, Any]] = {"left": {}, "right": {}}
ROBOT_UDP_MONO_BY_SIDE: dict[str, float] = {"left": 0.0, "right": 0.0}

# XRoboToolkit V1 packet framing constants (compatible with lerobot-teleoperator-rebot-vr)
V1_PACKET_HEAD = 0x3F
V1_CMD_FUNCTION = 0x6D
V1_PACKET_END = 0xA5


def pack_v1_tracking(
    payload: dict[str, Any],
    *,
    swap_trigger_grip: bool = False,
    suppress_controls: dict[str, bool] | None = None,
) -> bytes:
    """Encode WebXR payload into an XRoboToolkit V1 TCP packet."""
    ts_ns = int(payload.get("ts", 0)) * 1_000_000
    controllers_out: dict[str, Any] = {}
    for side in ("left", "right"):
        ctrl = (payload.get("controllers") or {}).get(side)
        if not isinstance(ctrl, dict) or not isinstance(ctrl.get("grip"), dict):
            continue
        pos = ctrl["grip"]["pos"]
        quat = ctrl["grip"]["quat"]
        btns = ctrl.get("buttons") or []
        trig = float(btns[0]["value"]) if len(btns) > 0 else 0.0
        grip = float(btns[1]["value"]) if len(btns) > 1 else 0.0
        if swap_trigger_grip:
            grip, trig = trig, grip
        primary = bool(btns[4]["pressed"]) if len(btns) > 4 else False
        secondary = bool(btns[5]["pressed"]) if len(btns) > 5 else False
        if suppress_controls and suppress_controls.get(side, False):
            grip = 0.0
            trig = 0.0
            primary = False
            secondary = False
        controllers_out[side] = {
            "pose": ",".join(f"{float(v):.6f}" for v in (*pos, *quat)),
            "grip": grip,
            "trigger": trig,
            "primaryButton": primary,
            "secondaryButton": secondary,
        }

    inner = json.dumps({"timeStampNs": ts_ns, "Controller": controllers_out})
    outer = json.dumps({"functionName": "Tracking", "value": inner}).encode("utf-8")
    return b"".join(
        (
            struct.pack("<BBi", V1_PACKET_HEAD, V1_CMD_FUNCTION, len(outer)),
            outer,
            struct.pack("<qB", int(time.time() * 1000), V1_PACKET_END),
        )
    )


class V1TcpForwarder:
    """Non-blocking best-effort TCP client sending XRoboToolkit V1 packets."""

    def __init__(
        self,
        host: str,
        port: int,
        *,
        swap_trigger_grip: bool,
        wakeup_holdoff_s: float = 0.5,
        absent_reset_s: float = 0.3,
    ) -> None:
        self.address = (host, port)
        self.swap_trigger_grip = swap_trigger_grip
        self.wakeup_holdoff_s = float(wakeup_holdoff_s)
        self.absent_reset_s = float(absent_reset_s)
        self._sock: socket.socket | None = None
        self._last_attempt = 0.0
        self._side_guard: dict[str, dict[str, Any]] = {}

    def set_target(self, host: str, port: int) -> None:
        new_addr = (str(host).strip(), int(port))
        if new_addr != self.address:
            self.address = new_addr
            self.close()
            self._last_attempt = 0.0
            self._side_guard.clear()

    def _compute_suppressions(
        self, payload: dict[str, Any], now: float
    ) -> dict[str, bool]:
        suppressed: dict[str, bool] = {}
        controllers = payload.get("controllers") or {}
        for side in ("left", "right"):
            ctrl = controllers.get(side)
            has_pose = isinstance(ctrl, dict) and isinstance(ctrl.get("grip"), dict)
            state = self._side_guard.get(side)
            if not has_pose:
                suppressed[side] = True
                continue
            if state is None or (now - state["last_seen"]) > self.absent_reset_s:
                state = {
                    "last_seen": now,
                    "ready_at": now + self.wakeup_holdoff_s,
                    "require_release": True,
                }
                self._side_guard[side] = state
            else:
                state["last_seen"] = now
            btns = ctrl.get("buttons") or []
            trig = float(btns[0]["value"]) if len(btns) > 0 else 0.0
            grip = float(btns[1]["value"]) if len(btns) > 1 else 0.0
            if now < state["ready_at"]:
                suppressed[side] = True
                continue
            if state["require_release"]:
                if trig <= 0.2 and grip <= 0.2:
                    state["require_release"] = False
                    suppressed[side] = False
                else:
                    suppressed[side] = True
            else:
                suppressed[side] = False
        return suppressed

    def send(self, payload: dict[str, Any]) -> None:
        now = time.monotonic()
        if self._sock is None:
            if now - self._last_attempt < 1.0:
                return
            self._last_attempt = now
            try:
                sock = socket.create_connection(self.address, timeout=0.2)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.setblocking(False)
                self._sock = sock
                print(f"[V1] Connected to {self.address[0]}:{self.address[1]}", flush=True)
            except OSError:
                return
        try:
            suppressed = self._compute_suppressions(payload, now)
            self._sock.sendall(
                pack_v1_tracking(
                    payload,
                    swap_trigger_grip=self.swap_trigger_grip,
                    suppress_controls=suppressed,
                )
            )
        except OSError:
            self.close()

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None


class DirectCanReader:
    """Optional read-only B601-RS CAN angle poller used when runtime is offline."""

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
        pcbusb = Path("/usr/local/lib/libPCBUSB.dylib")
        if pcbusb.exists():
            try:
                ctypes.CDLL(str(pcbusb))
            except OSError:
                pass
        if REBOT_SITE_PACKAGES is not None and REBOT_SITE_PACKAGES.is_dir() and str(REBOT_SITE_PACKAGES) not in sys.path:
            sys.path.append(str(REBOT_SITE_PACKAGES))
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

    def start(self) -> tuple[bool, str]:
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return True, "already running"
            if (time.monotonic() - ROBOT_UDP_MONO) < 1.0 and ROBOT_UDP_TELEMETRY.get("connected", False):
                return False, "控制程序正在运行并推送实时流，无需直连 CAN"
            self._stop.clear()
            self.error = ""
            self.active = True
            self._thread = threading.Thread(
                target=self._run, name="can-direct-poller", daemon=True
            )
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
            return {
                "active": self.active,
                "error": self.error,
                "latest": dict(self.latest) if self.latest else {},
            }

    def _run(self) -> None:
        conn = None
        try:
            RSConnection = self._load_rs_connection()
            conn = RSConnection(self.port)
            conn.open()
            motor_names = list(conn.motors.keys())
            period = 1.0 / max(1.0, self.hz)
            while not self._stop.is_set():
                t0 = time.monotonic()
                angles_deg = []
                for name in motor_names:
                    rad, _, _ = conn.read_position(name, 80)
                    angles_deg.append(round(math.degrees(rad), 3))
                payload = {
                    "connected": True,
                    "ts": time.time(),
                    "source": "can_direct",
                    "robot_model": "b601_rs",
                    "state": "can_readonly",
                    "torque_disabled": True,
                    "feedback_valid": True,
                    "tracking": False,
                    "loop_hz": round(1.0 / max(1e-3, time.monotonic() - t0), 1),
                    "actual_deg": angles_deg,
                    "target_deg": angles_deg,
                    "command_deg": angles_deg,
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


CAN_READER = DirectCanReader()


class _RobotTelemetryProtocol(asyncio.DatagramProtocol):
    """Receive non-blocking UDP robot state from local/remote run_rebot_vr_rs.py."""

    @staticmethod
    def _match_side(parsed: dict[str, Any], sender_ip: str) -> str:
        hand = str(parsed.get("hand") or "").strip().lower()
        if hand in ("left", "right"):
            return hand
        for side in ("right", "left"):
            h = ARM_HOSTS.get(side, "127.0.0.1")
            if h == sender_ip or (sender_ip in ("127.0.0.1", "::1") and not _is_remote_host(h)):
                return side
        return "right"

    def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:
        global ROBOT_UDP_TELEMETRY, ROBOT_UDP_MONO, _LAST_SPEED_SYNC_MONO
        try:
            parsed = json.loads(data.decode("utf-8"))
        except Exception:
            return
        if isinstance(parsed, dict):
            now_m = time.monotonic()
            side = self._match_side(parsed, addr[0])
            ROBOT_UDP_TELEMETRY_BY_SIDE[side] = parsed
            ROBOT_UDP_MONO_BY_SIDE[side] = now_m
            if side == "right" or (now_m - ROBOT_UDP_MONO_BY_SIDE["right"]) > 1.0:
                ROBOT_UDP_TELEMETRY = parsed
                ROBOT_UDP_MONO = now_m
            if (
                parsed.get("arm_speed_scale") is not None
                and (
                    abs(float(parsed.get("arm_speed_scale", 1.0)) - SPEED_STATE["arm_scale"]) > 1e-3
                    or abs(float(parsed.get("gripper_speed_scale", 1.0)) - SPEED_STATE["gripper_scale"]) > 1e-3
                )
                and (now_m - _LAST_SPEED_SYNC_MONO) >= 0.2
            ):
                _LAST_SPEED_SYNC_MONO = now_m
                _send_speed_udp(target_host=addr[0])


def _candidate_session_roots() -> list[Path]:
    here = Path(__file__).resolve().parent
    roots = [
        here / "logs" / "sessions",
        Path.home() / "ReBotTeleopLogs" / "sessions",
        Path.home() / ".gemini" / "antigravity" / "scratch" / "quest3_pose_reader" / "logs" / "sessions",
        Path.home() / ".gemini" / "antigravity" / "scratch" / "rebot-quest3-teleop" / "logs" / "sessions",
    ]
    out: list[Path] = []
    seen: set[Path] = set()
    for r in roots:
        resolved = r.resolve()
        if resolved not in seen:
            seen.add(resolved)
            out.append(resolved)
    return out


def _writable_session_root() -> Path:
    here = Path(__file__).resolve().parent
    if ".app/Contents/Resources" not in str(here) and os.access(here, os.W_OK):
        return here / "logs" / "sessions"
    return Path.home() / "ReBotTeleopLogs" / "sessions"


def _find_adb_binary() -> str | None:
    candidates = [
        str(Path.home() / "Library" / "Android" / "sdk" / "platform-tools" / "adb"),
        "/opt/homebrew/bin/adb",
        "/usr/local/bin/adb",
        shutil.which("adb") or "",
    ]
    for c in candidates:
        if c and Path(c).is_file() and os.access(c, os.X_OK):
            return c
    return None


class _AdbQuestMonitor:
    """Background USB ADB monitor + Quest 3 browser launcher."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._status: dict[str, Any] = {
            "available": False,
            "connected": False,
            "unauthorized": False,
            "serial": None,
            "state": "checking",
            "reverse_8765": False,
            "last_checked_ts": 0.0,
        }

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="adb-quest-monitor", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._status)

    def poll_once(self) -> dict[str, Any]:
        adb = _find_adb_binary()
        if not adb:
            st = {
                "available": False,
                "connected": False,
                "unauthorized": False,
                "serial": None,
                "state": "no_adb",
                "reverse_8765": False,
                "last_checked_ts": time.time(),
            }
            with self._lock:
                self._status = st
            return st
        connected_serial = None
        unauthorized = False
        try:
            out = subprocess.check_output([adb, "devices"], text=True, stderr=subprocess.STDOUT, timeout=1.5)
            for line in out.splitlines()[1:]:
                parts = line.strip().split()
                if len(parts) >= 2:
                    if parts[1] == "device":
                        connected_serial = parts[0]
                        break
                    if parts[1] == "unauthorized":
                        unauthorized = True
        except Exception:
            pass

        reverse_ok = False
        if connected_serial:
            try:
                rev = subprocess.check_output([adb, "reverse", "--list"], text=True, stderr=subprocess.STDOUT, timeout=1.5)
                reverse_ok = "tcp:8765" in rev
            except Exception:
                pass

        state = "connected" if connected_serial else ("unauthorized" if unauthorized else "disconnected")
        st = {
            "available": True,
            "connected": bool(connected_serial),
            "unauthorized": unauthorized,
            "serial": connected_serial,
            "state": state,
            "reverse_8765": reverse_ok,
            "last_checked_ts": time.time(),
        }
        with self._lock:
            self._status = st
        return st

    def _loop(self) -> None:
        while not self._stop.is_set():
            self.poll_once()
            self._stop.wait(2.0)

    def launch_dashboard(self, port: int = 8765) -> tuple[bool, str, dict[str, Any]]:
        adb = _find_adb_binary()
        if not adb:
            return False, "未找到 adb（请安装 Android platform-tools）", self.snapshot()
        st = self.poll_once()
        if not st["connected"]:
            if st["unauthorized"]:
                return False, "Quest 3 已插线但未授权 USB 调试，请在头显内点击“允许”", st
            return False, "未检测到有线连接的 Quest 3，请检查 USB-C 数据线", st
        try:
            subprocess.check_call([adb, "reverse", f"tcp:{port}", f"tcp:{port}"], timeout=3.0)
            subprocess.check_call(
                [
                    adb, "shell", "am", "start",
                    "-a", "android.intent.action.VIEW",
                    "-d", f"http://127.0.0.1:{port}/dashboard",
                    "com.oculus.browser",
                ],
                timeout=4.0,
            )
            st = self.poll_once()
            return True, f"已在 Quest 3 ({st['serial']}) 打开上位机网页", st
        except Exception as exc:
            return False, f"推送 Quest 3 失败: {exc}", self.poll_once()


class _ArmProcessManager:
    """Start/stop run_rebot_vr_rs.py safely from the web dashboard."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._proc: subprocess.Popen[str] | None = None
        self._output: deque[str] = deque(maxlen=100)
        self._session_dir: str | None = None
        self._last_exit_code: int | None = None
        self._last_error: str | None = None

    def _is_running_unlocked(self) -> bool:
        return self._proc is not None and self._proc.poll() is None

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

    def start(self, *, hand: str = "right") -> tuple[bool, str]:
        if hand not in ("left", "right"):
            hand = "right"
        with self._lock:
            if self._is_running_unlocked():
                return True, f"机械臂控制程序已在运行 (PID {self._proc.pid})"

        CAN_READER.stop()
        here = Path(__file__).resolve().parent
        runner = here / "run_rebot_vr_rs.py"
        cfg = here / "rs_mit_split_responsive.yaml"
        if not runner.is_file() or not cfg.is_file():
            return False, f"缺少运行脚本或配置文件: {runner}"

        session_dir = _writable_session_root() / datetime.now().strftime("%Y%m%d_%H%M%S")
        session_dir.mkdir(parents=True, exist_ok=True)
        env = dict(os.environ)
        existing_dyld = env.get("DYLD_LIBRARY_PATH", "")
        env["DYLD_LIBRARY_PATH"] = "/usr/local/lib" if not existing_dyld else f"/usr/local/lib:{existing_dyld}"
        env["PYTHONUNBUFFERED"] = "1"

        cmd = [
            sys.executable,
            str(runner),
            "--robot-port", "can0",
            "--hand", hand,
            "--rs-zero-confirmed",
            "--control-config", str(cfg),
            "--csv-log", str(session_dir / "frames.csv"),
        ]
        try:
            proc = subprocess.Popen(
                cmd,
                cwd=str(here),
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
            self._output.clear()
            self._session_dir = str(session_dir)
            self._last_exit_code = None
            self._last_error = None

        threading.Thread(target=self._drain_output, args=(proc,), name="arm-proc-output", daemon=True).start()
        time.sleep(0.35)
        if proc.poll() is not None:
            with self._lock:
                tail = list(self._output)[-6:]
                rc = proc.returncode
                self._last_exit_code = rc
            detail = " | ".join(tail) if tail else f"exit code {rc}"
            return False, f"机械臂程序启动失败 (exit={rc}): {detail}"
        return True, f"已启动机械臂控制程序 (PID {proc.pid})"

    def _drain_output(self, proc: subprocess.Popen[str]) -> None:
        if proc.stdout is not None:
            for line in proc.stdout:
                clean = line.rstrip("\r\n")
                with self._lock:
                    self._output.append(clean)
        rc = proc.wait()
        with self._lock:
            if self._proc is proc:
                self._last_exit_code = rc

    def stop(self) -> tuple[bool, str]:
        with self._lock:
            proc = self._proc
            if proc is None or proc.poll() is not None:
                return True, "机械臂控制程序未在运行"
        try:
            proc.send_signal(signal.SIGINT)
            return True, f"已发送 Ctrl+C (SIGINT) 给 PID {proc.pid}，正在平滑回零退出"
        except Exception as exc:
            return False, f"停止机械臂程序失败: {exc}"


GITHUB_REPO = "yangzhaofeng496/rebot-quest3-teleop"


def _read_app_version() -> str:
    vpath = Path(__file__).resolve().parent / "VERSION"
    if vpath.is_file():
        return vpath.read_text(encoding="utf-8").strip() or "1.0.1"
    return "1.0.1"


def _parse_semver(tag: str) -> tuple[int, ...]:
    nums = [int(x) for x in re.findall(r"\d+", tag or "")]
    return tuple(nums) if nums else (0,)


class _UpdateManager:
    """Check GitHub Releases and download/install macOS app updates."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.current_version = _read_app_version()
        self._state: dict[str, Any] = {
            "current_version": self.current_version,
            "latest_version": None,
            "has_update": False,
            "status": "idle",  # idle | checking | available | up_to_date | downloading | installing | restarting | error
            "progress_pct": 0,
            "message": "",
            "release_url": f"https://github.com/{GITHUB_REPO}/releases",
            "asset_name": None,
            "asset_url": None,
            "dmg_url": None,
        }

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._state)

    def _fetch_latest_release_via_web(self) -> dict[str, Any]:
        """Fallback when api.github.com hits unauthenticated 60/hr rate limit."""
        latest_url = f"https://github.com/{GITHUB_REPO}/releases/latest"
        req = UrlRequest(latest_url, headers={"User-Agent": "Mozilla/5.0 ReBot-Teleop"})
        with urlopen(req, timeout=8.0) as resp:
            final_url = resp.geturl()
        m = re.search(r"/releases/tag/([^/?#]+)", final_url)
        if not m:
            raise RuntimeError(f"无法从 {final_url} 解析最新版本号")
        tag = unquote(m.group(1)).strip()
        assets: list[dict[str, str]] = []
        try:
            exp_url = f"https://github.com/{GITHUB_REPO}/releases/expanded_assets/{tag}"
            exp_req = UrlRequest(exp_url, headers={"User-Agent": "Mozilla/5.0 ReBot-Teleop"})
            with urlopen(exp_req, timeout=8.0) as exp_resp:
                html = exp_resp.read().decode("utf-8", errors="replace")
            for href in re.findall(rf'href="(/{re.escape(GITHUB_REPO)}/releases/download/[^"]+)"', html):
                name = unquote(href.rsplit("/", 1)[-1])
                assets.append({
                    "name": name,
                    "browser_download_url": f"https://github.com{href}",
                })
        except Exception:
            pass
        if not assets:
            assets = [
                {
                    "name": "ReBot-Teleop-macOS.zip",
                    "browser_download_url": f"https://github.com/{GITHUB_REPO}/releases/download/{tag}/ReBot-Teleop-macOS.zip",
                },
                {
                    "name": "ReBot-Teleop-macOS-AppleSilicon-arm64.dmg",
                    "browser_download_url": f"https://github.com/{GITHUB_REPO}/releases/download/{tag}/ReBot-Teleop-macOS-AppleSilicon-arm64.dmg",
                },
            ]
        return {
            "tag_name": tag,
            "html_url": f"https://github.com/{GITHUB_REPO}/releases/tag/{tag}",
            "assets": assets,
        }

    def check(self) -> tuple[bool, dict[str, Any]]:
        with self._lock:
            self._state["status"] = "checking"
            self._state["message"] = "正在检查 GitHub 最新版本..."
        api_url = f"https://api.github.com/repos/{GITHUB_REPO}/releases/latest"
        try:
            req = UrlRequest(api_url, headers={"User-Agent": "ReBot-Teleop", "Accept": "application/vnd.github+json"})
            with urlopen(req, timeout=6.0) as resp:
                data = json.loads(resp.read().decode("utf-8"))
        except Exception as api_exc:
            try:
                data = self._fetch_latest_release_via_web()
            except Exception as web_exc:
                with self._lock:
                    self._state["status"] = "error"
                    self._state["message"] = f"检查更新失败: {api_exc} / {web_exc}"
                    return False, dict(self._state)

        tag = str(data.get("tag_name") or "").strip()
        latest = tag.lstrip("vV")
        has_update = _parse_semver(latest) > _parse_semver(self.current_version)
        zip_asset = None
        dmg_asset = None
        for asset in data.get("assets") or []:
            name = str(asset.get("name") or "")
            if name.endswith(".zip"):
                zip_asset = asset
            elif name.endswith(".dmg"):
                dmg_asset = asset
        chosen = zip_asset or dmg_asset
        with self._lock:
            self._state.update(
                {
                    "latest_version": latest or tag,
                    "has_update": has_update,
                    "status": "available" if has_update else "up_to_date",
                    "progress_pct": 0,
                    "message": (
                        f"发现新版本 v{latest}（当前 v{self.current_version}）"
                        if has_update
                        else f"已是最新版本 (v{self.current_version})"
                    ),
                    "release_url": data.get("html_url") or self._state["release_url"],
                    "asset_name": None if chosen is None else chosen.get("name"),
                    "asset_url": None if chosen is None else chosen.get("browser_download_url"),
                    "dmg_url": None if dmg_asset is None else dmg_asset.get("browser_download_url"),
                }
            )
            return True, dict(self._state)

    def _resolve_target_app(self) -> Path:
        here = Path(__file__).resolve()
        for parent in here.parents:
            if parent.suffix == ".app":
                return parent
        apps_sys = Path("/Applications/ReBot Teleop.app")
        if apps_sys.exists() and os.access(apps_sys.parent, os.W_OK):
            return apps_sys
        user_apps = Path.home() / "Applications" / "ReBot Teleop.app"
        user_apps.parent.mkdir(parents=True, exist_ok=True)
        return user_apps

    def start_install(self) -> tuple[bool, dict[str, Any]]:
        with self._lock:
            if self._state["status"] in ("downloading", "installing", "restarting"):
                return True, dict(self._state)
            asset_url = self._state.get("asset_url")
            asset_name = self._state.get("asset_name") or ""
        if not asset_url:
            ok, st = self.check()
            if not ok:
                return False, st
            asset_url = st.get("asset_url")
            asset_name = st.get("asset_name") or ""
        if not asset_url:
            with self._lock:
                self._state["status"] = "error"
                self._state["message"] = "最新 Release 中未找到可安装的 macOS 软件包"
                return False, dict(self._state)

        with self._lock:
            self._state["status"] = "downloading"
            self._state["progress_pct"] = 0
            self._state["message"] = f"正在下载 {asset_name}..."
        threading.Thread(
            target=self._download_and_install,
            args=(asset_url, asset_name),
            name="rebot-updater",
            daemon=True,
        ).start()
        return True, self.snapshot()

    def _download_and_install(self, asset_url: str, asset_name: str) -> None:
        tmp_dir = Path(tempfile.mkdtemp(prefix="rebot_update_"))
        pkg_path = tmp_dir / asset_name
        try:
            req = UrlRequest(asset_url, headers={"User-Agent": "ReBot-Teleop"})
            with urlopen(req, timeout=60.0) as resp, pkg_path.open("wb") as out:
                total = int(resp.headers.get("Content-Length") or 0)
                done = 0
                while True:
                    chunk = resp.read(65536)
                    if not chunk:
                        break
                    out.write(chunk)
                    done += len(chunk)
                    if total > 0:
                        pct = min(80, int(done * 80 / total))
                        with self._lock:
                            self._state["progress_pct"] = pct

            with self._lock:
                self._state["status"] = "installing"
                self._state["progress_pct"] = 85
                self._state["message"] = "正在解压并安装新版本..."

            extracted = tmp_dir / "extracted"
            extracted.mkdir(parents=True, exist_ok=True)
            if asset_name.endswith(".zip"):
                subprocess.check_call(["ditto", "-x", "-k", str(pkg_path), str(extracted)])
                new_app = next(extracted.rglob("ReBot Teleop.app"), None)
            elif asset_name.endswith(".dmg"):
                mnt = tmp_dir / "mnt"
                mnt.mkdir(parents=True, exist_ok=True)
                subprocess.check_call(["hdiutil", "attach", str(pkg_path), "-mountpoint", str(mnt), "-nobrowse", "-quiet"])
                try:
                    src_app = next(mnt.glob("*.app"), None)
                    if src_app is None:
                        raise RuntimeError("DMG 内未找到 .app")
                    new_app = extracted / src_app.name
                    shutil.copytree(src_app, new_app, symlinks=True)
                finally:
                    subprocess.run(["hdiutil", "detach", str(mnt), "-quiet"], check=False)
            else:
                raise RuntimeError(f"不支持的安装包格式: {asset_name}")

            if new_app is None or not new_app.is_dir():
                raise RuntimeError("安装包内未找到 ReBot Teleop.app")

            target_app = self._resolve_target_app()
            if target_app.exists():
                shutil.rmtree(target_app)
            shutil.copytree(new_app, target_app, symlinks=True)
            subprocess.run(["xattr", "-dr", "com.apple.quarantine", str(target_app)], check=False)

            here = Path(__file__).resolve().parent
            if (here / ".git").is_dir():
                subprocess.run(["git", "-C", str(here), "pull", "--ff-only"], check=False)

            with self._lock:
                self._state["status"] = "restarting"
                self._state["progress_pct"] = 100
                self._state["message"] = f"已安装到 {target_app}，正在重启应用..."

            ARM_MANAGER.stop()
            subprocess.Popen(
                ["/bin/sh", "-c", f'sleep 1.2 && open -n "{target_app}"'],
                start_new_session=True,
            )
            time.sleep(0.8)
            os.kill(os.getpid(), signal.SIGTERM)
        except Exception as exc:
            with self._lock:
                self._state["status"] = "error"
                self._state["message"] = f"更新安装失败: {exc}"


ADB_MONITOR = _AdbQuestMonitor()
ARM_MANAGER = _ArmProcessManager()
UPDATE_MANAGER = _UpdateManager()
SPEED_STATE: dict[str, float] = {"arm_scale": 1.0, "gripper_scale": 1.0}
_LAST_SPEED_SYNC_MONO: float = 0.0
_SPEED_SOCK = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
_ACTIVE_V1_FORWARDER: V1TcpForwarder | None = None
V1_FORWARDERS: dict[str, V1TcpForwarder] = {}


def _config_file_path() -> Path:
    root = _writable_session_root().parent
    root.mkdir(parents=True, exist_ok=True)
    return root / "config.json"


def _load_arm_hosts() -> dict[str, str]:
    cfg_path = _config_file_path()
    defaults = {"left": "127.0.0.1", "right": "192.168.2.61"}
    if cfg_path.is_file():
        try:
            data = json.loads(cfg_path.read_text(encoding="utf-8"))
            ah = data.get("arm_hosts")
            if isinstance(ah, dict):
                return {
                    "left": str(ah.get("left") or defaults["left"]).strip(),
                    "right": str(ah.get("right") or defaults["right"]).strip(),
                }
            host = str(data.get("robot_host") or "").strip()
            if host:
                return {"left": "127.0.0.1", "right": host}
        except Exception:
            pass
    return defaults


def _save_arm_hosts(hosts: dict[str, str]) -> None:
    try:
        _config_file_path().write_text(
            json.dumps({"arm_hosts": hosts, "robot_host": hosts.get("right", "127.0.0.1")}, indent=2),
            encoding="utf-8",
        )
    except Exception:
        pass


def _is_remote_host(host: str) -> bool:
    return host.strip().lower() not in ("", "127.0.0.1", "localhost", "::1")


ARM_HOSTS: dict[str, str] = _load_arm_hosts()
ROBOT_HOST: str = ARM_HOSTS["right"]
REMOTE_AGENT_PORT: int = 8770


class _RemoteAgentBridge:
    """Poll and proxy HTTP requests to one or more remote Linux robot_agent.py hosts."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._wake = threading.Event()
        self._thread: threading.Thread | None = None
        self._states: dict[str, dict[str, Any]] = {}

    @staticmethod
    def _empty_state() -> dict[str, Any]:
        return {
            "connected": False,
            "can0_up": False,
            "can0_detail": "",
            "error": "",
            "arm_proc": {"running": False, "pid": None, "session_dir": None, "exit_code": None, "error": None, "recent_output": []},
            "can_poll": {"active": False, "error": "", "latest": {}},
        }

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="remote-agent-poller", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._wake.set()

    def trigger_poll(self) -> None:
        self._wake.set()

    def snapshot_for(self, host: str) -> dict[str, Any]:
        with self._lock:
            st = self._states.get(host) or self._empty_state()
            return json.loads(json.dumps(st))

    def snapshot(self) -> dict[str, Any]:
        return self.snapshot_for(ROBOT_HOST)

    def proxy_get(self, path_and_query: str, timeout: float = 5.0, *, host: str | None = None) -> tuple[int, dict[str, Any]]:
        target_host = host or ROBOT_HOST
        url = f"http://{target_host}:{REMOTE_AGENT_PORT}{path_and_query}"
        try:
            with urlopen(UrlRequest(url, headers={"User-Agent": "ReBot-Teleop"}), timeout=timeout) as resp:
                data = json.loads(resp.read().decode("utf-8"))
                self._wake.set()
                return resp.status, data
        except Exception as exc:
            err_body = getattr(exc, "read", None)
            if callable(err_body):
                try:
                    data = json.loads(err_body().decode("utf-8"))
                    code = int(getattr(exc, "code", 502))
                    return code, data
                except Exception:
                    pass
            return 502, {"ok": False, "message": f"连接远程主机 {target_host}:{REMOTE_AGENT_PORT} 失败: {exc}"}

    def _loop(self) -> None:
        while not self._stop.is_set():
            self._wake.clear()
            hosts = sorted({h for h in ARM_HOSTS.values() if _is_remote_host(h)})
            for host in hosts:
                url = f"http://{host}:{REMOTE_AGENT_PORT}/api/status"
                try:
                    with urlopen(UrlRequest(url, headers={"User-Agent": "ReBot-Teleop"}), timeout=0.9) as resp:
                        data = json.loads(resp.read().decode("utf-8"))
                    with self._lock:
                        prev = self._states.get(host) or self._empty_state()
                        self._states[host] = {
                            "connected": True,
                            "can0_up": bool(data.get("can0_up", False)),
                            "can0_detail": str(data.get("can0_detail") or ""),
                            "error": "",
                            "arm_proc": data.get("arm_proc") or prev["arm_proc"],
                            "can_poll": data.get("can_poll") or prev["can_poll"],
                        }
                except Exception as exc:
                    with self._lock:
                        cur = self._states.get(host) or self._empty_state()
                        cur["connected"] = False
                        cur["error"] = str(exc)
                        self._states[host] = cur
            self._wake.wait(0.8)


REMOTE_AGENT = _RemoteAgentBridge()

FORWARD_YAW_RAD: float = 0.0
LATEST_HEAD_POSE: dict[str, Any] | None = None
LATEST_HEAD_MONO: float = 0.0


def _record_head_pose(payload: dict[str, Any]) -> None:
    global LATEST_HEAD_POSE, LATEST_HEAD_MONO
    head = payload.get("head")
    if isinstance(head, dict) and isinstance(head.get("quat"), (list, tuple)) and len(head["quat"]) == 4:
        LATEST_HEAD_POSE = head
        LATEST_HEAD_MONO = time.monotonic()


def _yaw_rad_from_head_quat(quat_xyzw: list[float] | tuple[float, ...]) -> float:
    qx, qy, qz, qw = (float(v) for v in quat_xyzw)
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-8:
        raise ValueError("头显四元数无效")
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    fx = -2.0 * (qx * qz + qw * qy)
    fz = 2.0 * (qx * qx + qy * qy) - 1.0
    hnorm = math.hypot(fx, fz)
    if hnorm < 1e-3:
        raise ValueError("请平视正前方后再点击校准")
    return math.atan2(fx / hnorm, -fz / hnorm)


def _rotate_pose_yaw_y(pose: dict[str, Any], yaw_rad: float) -> dict[str, Any]:
    c = math.cos(yaw_rad)
    s = math.sin(yaw_rad)
    ch = math.cos(0.5 * yaw_rad)
    sh = math.sin(0.5 * yaw_rad)
    out = dict(pose)
    pos = pose.get("pos")
    if isinstance(pos, (list, tuple)) and len(pos) == 3:
        x, y, z = float(pos[0]), float(pos[1]), float(pos[2])
        out["pos"] = [x * c + z * s, y, -x * s + z * c]
    quat = pose.get("quat")
    if isinstance(quat, (list, tuple)) and len(quat) == 4:
        qx, qy, qz, qw = float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])
        out["quat"] = [
            ch * qx + sh * qz,
            ch * qy + sh * qw,
            ch * qz - sh * qx,
            ch * qw - sh * qy,
        ]
    return out


def _apply_forward_yaw_to_payload(payload: dict[str, Any], yaw_rad: float) -> dict[str, Any]:
    if abs(yaw_rad) <= 1e-6:
        return payload
    controllers = payload.get("controllers")
    if not isinstance(controllers, dict):
        return payload
    new_controllers = dict(controllers)
    for side in ("left", "right"):
        ctrl = controllers.get(side)
        if not isinstance(ctrl, dict):
            continue
        new_ctrl = dict(ctrl)
        if isinstance(ctrl.get("grip"), dict):
            new_ctrl["grip"] = _rotate_pose_yaw_y(ctrl["grip"], yaw_rad)
        if isinstance(ctrl.get("aim"), dict):
            new_ctrl["aim"] = _rotate_pose_yaw_y(ctrl["aim"], yaw_rad)
        new_controllers[side] = new_ctrl
    out = dict(payload)
    out["controllers"] = new_controllers
    return out


def _send_speed_udp(target_host: str | None = None) -> None:
    try:
        payload = json.dumps(SPEED_STATE).encode("utf-8")
        hosts = [target_host] if target_host else sorted({h for h in ARM_HOSTS.values() if h})
        for host in hosts:
            _SPEED_SOCK.sendto(payload, (host, 8768))
    except OSError:
        pass


def _update_speed_state(arm_scale: float | None, gripper_scale: float | None) -> dict[str, float]:
    if arm_scale is not None:
        SPEED_STATE["arm_scale"] = round(max(0.25, min(2.50, float(arm_scale))), 2)
    if gripper_scale is not None:
        SPEED_STATE["gripper_scale"] = round(max(0.25, min(2.50, float(gripper_scale))), 2)
    _send_speed_udp()
    return dict(SPEED_STATE)


def _find_session_dir_by_id(session_id: str) -> Path | None:
    if not session_id or "/" in session_id or "\\" in session_id or ".." in session_id:
        return None
    for root in _candidate_session_roots():
        cand = (root / session_id).resolve()
        if cand.is_dir() and cand.is_relative_to(root):
            return cand
    return None


def _list_log_sessions(limit: int = 40) -> list[dict[str, Any]]:
    by_id: dict[str, Path] = {}
    for root in _candidate_session_roots():
        if not root.is_dir():
            continue
        for item in root.iterdir():
            if item.is_dir() and item.name not in by_id:
                by_id[item.name] = item
    entries: list[dict[str, Any]] = []
    for name in sorted(by_id.keys(), reverse=True)[:limit]:
        sdir = by_id[name]
        fault_path = sdir / "fault_report.json"
        events_path = sdir / "events.jsonl"
        fault_reason = None
        if fault_path.is_file():
            try:
                fault_reason = json.loads(fault_path.read_text(encoding="utf-8")).get("reason")
            except Exception:
                fault_reason = "fault_report"
        fault_count = 0
        unexpected_count = 0
        if events_path.is_file():
            for line in events_path.read_text(encoding="utf-8", errors="replace").splitlines():
                if '"feedback_failure"' in line:
                    fault_count += 1
                elif '"unexpected_motor_disabled"' in line:
                    unexpected_count += 1
        entries.append(
            {
                "id": name,
                "path": str(sdir),
                "has_fault_report": fault_path.is_file(),
                "fault_reason": fault_reason,
                "fault_count": fault_count,
                "unexpected_disable_count": unexpected_count,
                "has_frames": (sdir / "frames.csv").is_file(),
                "mtime_iso": datetime.fromtimestamp(sdir.stat().st_mtime).isoformat(timespec="seconds"),
            }
        )
    return entries


def _read_session_detail(sdir: Path) -> dict[str, Any]:
    def _load_json(p: Path) -> dict | None:
        if not p.is_file():
            return None
        try:
            return json.loads(p.read_text(encoding="utf-8"))
        except Exception:
            return None

    events: list[dict[str, Any]] = []
    events_path = sdir / "events.jsonl"
    if events_path.is_file():
        for line in events_path.read_text(encoding="utf-8", errors="replace").splitlines():
            line = line.strip()
            if not line:
                continue
            try:
                events.append(json.loads(line))
            except Exception:
                pass
    log_tail = []
    log_path = sdir / "session.log"
    if log_path.is_file():
        log_tail = log_path.read_text(encoding="utf-8", errors="replace").splitlines()[-120:]

    return {
        "id": sdir.name,
        "path": str(sdir),
        "fault_report": _load_json(sdir / "fault_report.json"),
        "shutdown": _load_json(sdir / "frames_shutdown.json"),
        "events": events[-100:],
        "session_log_tail": log_tail,
    }


def _build_arm_side_snapshot(side: str, now_mono: float) -> dict[str, Any]:
    host = ARM_HOSTS.get(side, "127.0.0.1")
    remote = _is_remote_host(host)
    remote_snap = REMOTE_AGENT.snapshot_for(host) if remote else None
    can_snap = (
        (remote_snap.get("can_poll") or {"active": False, "error": "", "latest": {}})
        if remote and remote_snap is not None
        else CAN_READER.snapshot()
    )
    udp_data = ROBOT_UDP_TELEMETRY_BY_SIDE.get(side) or {}
    udp_mono = ROBOT_UDP_MONO_BY_SIDE.get(side, 0.0)
    if (now_mono - udp_mono) < 1.0 and udp_data:
        robot = dict(udp_data)
    elif can_snap.get("active") and can_snap.get("latest"):
        robot = dict(can_snap["latest"])
    else:
        robot = {
            "connected": False,
            "source": "offline",
            "state": "offline",
            "torque_disabled": False,
            "feedback_valid": False,
        }
    return {
        "side": side,
        "host": host,
        "remote_mode": remote,
        "remote_agent": remote_snap,
        "robot": robot,
        "can_poll": {
            "active": bool(can_snap.get("active", False)),
            "error": str(can_snap.get("error") or ""),
        },
        "arm_proc": (remote_snap.get("arm_proc") if remote and remote_snap is not None else ARM_MANAGER.snapshot()),
    }


def _current_dashboard_snapshot() -> dict[str, Any]:
    now_mono = time.monotonic()
    arms = {
        "left": _build_arm_side_snapshot("left", now_mono),
        "right": _build_arm_side_snapshot("right", now_mono),
    }
    primary = arms["right"] if (arms["right"]["robot"].get("connected") or not arms["left"]["robot"].get("connected")) else arms["left"]
    return {
        "ts": time.time(),
        "version": UPDATE_MANAGER.current_version,
        "arm_hosts": dict(ARM_HOSTS),
        "arms": arms,
        "robot_host": ROBOT_HOST,
        "remote_mode": _is_remote_host(ROBOT_HOST),
        "remote_agent": REMOTE_AGENT.snapshot_for(ROBOT_HOST) if _is_remote_host(ROBOT_HOST) else None,
        "robot": primary["robot"],
        "vr": LATEST_TELEOP.get("hands") or {},
        "can_poll": primary["can_poll"],
        "adb": ADB_MONITOR.snapshot(),
        "arm_proc": primary["arm_proc"],
        "update": UPDATE_MANAGER.snapshot(),
        "speed": dict(SPEED_STATE),
        "forward_yaw_deg": round(math.degrees(FORWARD_YAW_RAD), 1),
        "head_ready": bool(LATEST_HEAD_POSE is not None and (time.monotonic() - LATEST_HEAD_MONO) < 2.0),
    }


def _serve_safe_static(base_dir: Path, rel_path: str) -> Response:
    clean_rel = unquote(rel_path).lstrip("/")
    target = (base_dir / clean_rel).resolve()
    if not target.is_relative_to(base_dir) or not target.is_file():
        return build_http_response(HTTPStatus.NOT_FOUND, "text/plain", b"Not Found")
    suffix = target.suffix.lower()
    ctype = {
        ".js": "application/javascript; charset=utf-8",
        ".mjs": "application/javascript; charset=utf-8",
        ".urdf": "application/xml; charset=utf-8",
        ".xml": "application/xml; charset=utf-8",
        ".stl": "application/octet-stream",
        ".html": "text/html; charset=utf-8",
        ".css": "text/css; charset=utf-8",
        ".json": "application/json; charset=utf-8",
    }.get(suffix, "application/octet-stream")
    return build_http_response(HTTPStatus.OK, ctype, target.read_bytes())


def build_http_response(
    status: HTTPStatus, content_type: str, body: bytes
) -> Response:
    headers = Headers(
        [
            ("Content-Type", content_type),
            ("Content-Length", str(len(body))),
            ("Cache-Control", "no-store"),
        ]
    )
    return Response(status.value, status.phrase, headers, body)


async def process_http(
    connection: ServerConnection, request: Request
) -> Response | None:
    path, _, query = request.path.partition("?")
    qs = parse_qs(query)
    if path in ("/ws", "/sub", "/dashboard_ws"):
        return None
    if path in ("/", "/index.html"):
        return build_http_response(
            HTTPStatus.OK,
            "text/html; charset=utf-8",
            HTML_PATH.read_bytes(),
        )
    if path in ("/dashboard", "/monitor", "/ui"):
        if not DASHBOARD_HTML_PATH.is_file():
            return build_http_response(HTTPStatus.NOT_FOUND, "text/plain", b"dashboard.html missing")
        return build_http_response(
            HTTPStatus.OK,
            "text/html; charset=utf-8",
            DASHBOARD_HTML_PATH.read_bytes(),
        )
    if path in ("/logs", "/logs.html"):
        if not LOGS_HTML_PATH.is_file():
            return build_http_response(HTTPStatus.NOT_FOUND, "text/plain", b"logs.html missing")
        return build_http_response(
            HTTPStatus.OK,
            "text/html; charset=utf-8",
            LOGS_HTML_PATH.read_bytes(),
        )
    if path.startswith("/vendor/three/"):
        return _serve_safe_static(VENDOR_THREE_DIR, path.removeprefix("/vendor/three/"))
    if path.startswith("/urdf/RS/"):
        return _serve_safe_static(URDF_RS_DIR, path.removeprefix("/urdf/RS/"))
    if path == "/api/status":
        payload = json.dumps(_current_dashboard_snapshot(), ensure_ascii=False).encode("utf-8")
        return build_http_response(
            HTTPStatus.OK,
            "application/json; charset=utf-8",
            payload,
        )
    if path == "/api/version":
        body = json.dumps(UPDATE_MANAGER.snapshot(), ensure_ascii=False).encode("utf-8")
        return build_http_response(HTTPStatus.OK, "application/json; charset=utf-8", body)
    if path == "/api/update/check":
        ok, st = UPDATE_MANAGER.check()
        body = json.dumps({"ok": ok, **st}, ensure_ascii=False).encode("utf-8")
        return build_http_response(HTTPStatus.OK if ok else HTTPStatus.BAD_GATEWAY, "application/json; charset=utf-8", body)
    if path == "/api/update/install":
        ok, st = UPDATE_MANAGER.start_install()
        body = json.dumps({"ok": ok, **st}, ensure_ascii=False).encode("utf-8")
        return build_http_response(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, "application/json; charset=utf-8", body)
    if path == "/api/quest/launch":
        ok, msg, adb_st = ADB_MONITOR.launch_dashboard()
        body = json.dumps({"ok": ok, "message": msg, "adb": adb_st}, ensure_ascii=False).encode("utf-8")
        return build_http_response(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, "application/json; charset=utf-8", body)
    if path in ("/api/robot_host/set", "/api/arm_hosts/set"):
        global ROBOT_HOST, ROBOT_UDP_MONO, ROBOT_UDP_TELEMETRY
        side = (qs.get("side") or ["right"])[0].strip().lower()
        if side not in ("left", "right"):
            side = "right"
        host = (qs.get("host") or [""])[0].strip()
        if not host or not re.match(r"^[A-Za-z0-9._:-]+$", host):
            body = json.dumps({"ok": False, "message": "无效的主机 IP 或域名"}, ensure_ascii=False).encode("utf-8")
            return build_http_response(HTTPStatus.BAD_REQUEST, "application/json; charset=utf-8", body)
        ARM_HOSTS[side] = host
        if side == "right":
            ROBOT_HOST = host
        _save_arm_hosts(ARM_HOSTS)
        if not any(not _is_remote_host(h) for h in ARM_HOSTS.values()):
            CAN_READER.stop()
        ROBOT_UDP_MONO_BY_SIDE[side] = 0.0
        ROBOT_UDP_TELEMETRY_BY_SIDE[side] = {}
        if side == "right":
            ROBOT_UDP_MONO = 0.0
            ROBOT_UDP_TELEMETRY = {}
        if side in V1_FORWARDERS:
            V1_FORWARDERS[side].set_target(host, 63901)
        elif _ACTIVE_V1_FORWARDER is not None and side == "right":
            _ACTIVE_V1_FORWARDER.set_target(host, 63901)
        REMOTE_AGENT.trigger_poll()
        _send_speed_udp(target_host=host)
        body = json.dumps(
            {
                "ok": True,
                "side": side,
                "arm_hosts": dict(ARM_HOSTS),
                "robot_host": ROBOT_HOST,
                "remote_mode": _is_remote_host(host),
                "message": f"已切换{'左臂' if side == 'left' else '右臂'}主机为 {host}",
            },
            ensure_ascii=False,
        ).encode("utf-8")
        return build_http_response(HTTPStatus.OK, "application/json; charset=utf-8", body)
    if path == "/api/arm/start":
        side = (qs.get("side") or ["right"])[0].strip().lower()
        sides = ["left", "right"] if side == "both" else ([side] if side in ("left", "right") else ["right"])
        results: list[tuple[bool, str]] = []
        for s in sides:
            h = ARM_HOSTS[s]
            if _is_remote_host(h):
                code, data = REMOTE_AGENT.proxy_get(f"/api/arm/start?hand={s}", timeout=8.0, host=h)
                ok_s = code < 400 and bool(data.get("ok"))
                msg_s = str(data.get("message") or "")
                if ok_s:
                    _send_speed_udp(target_host=h)
                results.append((ok_s, f"[{'左' if s == 'left' else '右'}臂] {msg_s}"))
            else:
                ok_s, msg_s = ARM_MANAGER.start(hand=s)
                if ok_s:
                    _send_speed_udp(target_host=h)
                results.append((ok_s, f"[{'左' if s == 'left' else '右'}臂] {msg_s}"))
        all_ok = all(r[0] for r in results)
        msg = "；".join(r[1] for r in results)
        body = json.dumps({"ok": all_ok, "message": msg, "arm_proc": ARM_MANAGER.snapshot()}, ensure_ascii=False).encode("utf-8")
        return build_http_response(HTTPStatus.OK if all_ok else HTTPStatus.CONFLICT, "application/json; charset=utf-8", body)
    if path == "/api/speed/set":
        try:
            a_raw = (qs.get("arm_scale") or [None])[0]
            g_raw = (qs.get("gripper_scale") or [None])[0]
            st = _update_speed_state(
                None if a_raw is None else float(a_raw),
                None if g_raw is None else float(g_raw),
            )
            body = json.dumps({"ok": True, "speed": st}, ensure_ascii=False).encode("utf-8")
            return build_http_response(HTTPStatus.OK, "application/json; charset=utf-8", body)
        except Exception as exc:
            body = json.dumps({"ok": False, "message": f"速度参数无效: {exc}"}, ensure_ascii=False).encode("utf-8")
            return build_http_response(HTTPStatus.BAD_REQUEST, "application/json; charset=utf-8", body)
    if path == "/api/calibrate_forward":
        global FORWARD_YAW_RAD
        try:
            if (qs.get("reset") or [""])[0] in ("1", "true", "yes"):
                FORWARD_YAW_RAD = 0.0
                msg = "已重置正前方朝向为 0.0°"
            elif (qs.get("yaw_deg") or [None])[0] is not None:
                FORWARD_YAW_RAD = math.radians(float(qs["yaw_deg"][0]))
                msg = f"已设置正前方偏航角 {math.degrees(FORWARD_YAW_RAD):+.1f}°"
            elif (qs.get("delta_deg") or [None])[0] is not None:
                FORWARD_YAW_RAD += math.radians(float(qs["delta_deg"][0]))
                msg = f"已微调正前方偏航角至 {math.degrees(FORWARD_YAW_RAD):+.1f}°"
            else:
                if LATEST_HEAD_POSE is None or (time.monotonic() - LATEST_HEAD_MONO) > 2.0:
                    raise RuntimeError("未检测到 Quest 3 头显姿态，请先戴上头显并进入 MR/VR 会话")
                FORWARD_YAW_RAD = _yaw_rad_from_head_quat(LATEST_HEAD_POSE["quat"])
                msg = f"已将当前头显朝向设为正前方 ({math.degrees(FORWARD_YAW_RAD):+.1f}°)"
            deg = round(math.degrees(FORWARD_YAW_RAD), 1)
            body = json.dumps({"ok": True, "yaw_deg": deg, "message": msg}, ensure_ascii=False).encode("utf-8")
            return build_http_response(HTTPStatus.OK, "application/json; charset=utf-8", body)
        except Exception as exc:
            body = json.dumps({"ok": False, "message": str(exc)}, ensure_ascii=False).encode("utf-8")
            return build_http_response(HTTPStatus.BAD_REQUEST, "application/json; charset=utf-8", body)
    if path == "/api/arm/stop":
        side = (qs.get("side") or ["right"])[0].strip().lower()
        sides = ["left", "right"] if side == "both" else ([side] if side in ("left", "right") else ["right"])
        results: list[tuple[bool, str]] = []
        for s in sides:
            h = ARM_HOSTS[s]
            if _is_remote_host(h):
                code, data = REMOTE_AGENT.proxy_get("/api/arm/stop", timeout=8.0, host=h)
                results.append((code < 400 and bool(data.get("ok")), str(data.get("message") or "")))
            else:
                ok_s, msg_s = ARM_MANAGER.stop()
                results.append((ok_s, msg_s))
        all_ok = all(r[0] for r in results)
        body = json.dumps({"ok": all_ok, "message": "；".join(r[1] for r in results), "arm_proc": ARM_MANAGER.snapshot()}, ensure_ascii=False).encode("utf-8")
        return build_http_response(HTTPStatus.OK if all_ok else HTTPStatus.CONFLICT, "application/json; charset=utf-8", body)
    if path == "/api/logs/sessions":
        side = (qs.get("side") or ["right"])[0].strip().lower()
        target_host = ARM_HOSTS.get(side, ROBOT_HOST)
        if _is_remote_host(target_host):
            code, data = REMOTE_AGENT.proxy_get("/api/logs/sessions", timeout=4.0, host=target_host)
            return build_http_response(HTTPStatus(code), "application/json; charset=utf-8", json.dumps(data, ensure_ascii=False).encode("utf-8"))
        body = json.dumps({"sessions": _list_log_sessions()}, ensure_ascii=False).encode("utf-8")
        return build_http_response(HTTPStatus.OK, "application/json; charset=utf-8", body)
    if path == "/api/logs/session":
        sid = (qs.get("id") or [""])[0]
        side = (qs.get("side") or ["right"])[0].strip().lower()
        target_host = ARM_HOSTS.get(side, ROBOT_HOST)
        if _is_remote_host(target_host):
            code, data = REMOTE_AGENT.proxy_get(f"/api/logs/session?id={sid}", timeout=5.0, host=target_host)
            return build_http_response(HTTPStatus(code), "application/json; charset=utf-8", json.dumps(data, ensure_ascii=False).encode("utf-8"))
        sdir = _find_session_dir_by_id(sid)
        if sdir is None:
            return build_http_response(HTTPStatus.NOT_FOUND, "application/json; charset=utf-8", b'{"error":"not found"}')
        body = json.dumps(_read_session_detail(sdir), ensure_ascii=False).encode("utf-8")
        return build_http_response(HTTPStatus.OK, "application/json; charset=utf-8", body)
    if path == "/api/logs/open":
        if _is_remote_host(ROBOT_HOST):
            body = json.dumps({"ok": False, "message": f"日志位于远程主机 {ROBOT_HOST}，请直接在当前页面查看详情"}, ensure_ascii=False).encode("utf-8")
            return build_http_response(HTTPStatus.BAD_REQUEST, "application/json; charset=utf-8", body)
        sid = (qs.get("id") or [""])[0]
        sdir = _find_session_dir_by_id(sid)
        if sdir is None:
            return build_http_response(HTTPStatus.NOT_FOUND, "application/json; charset=utf-8", b'{"error":"not found"}')
        subprocess.Popen(["open", str(sdir)])
        body = json.dumps({"ok": True, "path": str(sdir)}, ensure_ascii=False).encode("utf-8")
        return build_http_response(HTTPStatus.OK, "application/json; charset=utf-8", body)
    if path == "/api/can/start":
        side = (qs.get("side") or ["right"])[0].strip().lower()
        target_host = ARM_HOSTS.get(side, ROBOT_HOST)
        if _is_remote_host(target_host):
            code, data = REMOTE_AGENT.proxy_get("/api/can/start", timeout=6.0, host=target_host)
            return build_http_response(HTTPStatus(code), "application/json; charset=utf-8", json.dumps(data, ensure_ascii=False).encode("utf-8"))
        ok, msg = CAN_READER.start()
        body = json.dumps({"ok": ok, "message": msg, "can_poll": CAN_READER.snapshot()}, ensure_ascii=False).encode("utf-8")
        return build_http_response(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, "application/json; charset=utf-8", body)
    if path == "/api/can/stop":
        side = (qs.get("side") or ["right"])[0].strip().lower()
        target_host = ARM_HOSTS.get(side, ROBOT_HOST)
        if _is_remote_host(target_host):
            code, data = REMOTE_AGENT.proxy_get("/api/can/stop", timeout=4.0, host=target_host)
            return build_http_response(HTTPStatus(code), "application/json; charset=utf-8", json.dumps(data, ensure_ascii=False).encode("utf-8"))
        CAN_READER.stop()
        body = json.dumps({"ok": True, "message": "stopped", "can_poll": CAN_READER.snapshot()}, ensure_ascii=False).encode("utf-8")
        return build_http_response(HTTPStatus.OK, "application/json; charset=utf-8", body)
    if path == "/latest":
        payload = json.dumps(LATEST_TELEOP, ensure_ascii=False).encode("utf-8")
        return build_http_response(
            HTTPStatus.OK,
            "application/json; charset=utf-8",
            payload,
        )
    return build_http_response(HTTPStatus.NOT_FOUND, "text/plain", b"Not Found")


def format_hand_line(out: dict[str, Any]) -> str:
    state = out["state"].upper()
    rel = out["relative_pose"]
    p = rel["pos_m"]
    rpy = rel["rpy_deg"]
    grip = out["gripper"]["value"]
    ik = out.get("rebot_ik")
    if isinstance(ik, dict) and isinstance(ik.get("joint_action_deg"), dict):
        j = ik["joint_action_deg"]
        q_str = (
            f"q_deg=[{j['shoulder_pan.pos']:+.1f},{j['shoulder_lift.pos']:+.1f},"
            f"{j['elbow_flex.pos']:+.1f},{j['wrist_flex.pos']:+.1f},"
            f"{j['wrist_yaw.pos']:+.1f},{j['wrist_roll.pos']:+.1f}|g={j['gripper.pos']:+.1f}]"
        )
        return (
            f"[{out['hand']}:{state}] "
            f"rel_pos=({p[0]:+.4f},{p[1]:+.4f},{p[2]:+.4f})m "
            f"rel_rpy=({rpy[0]:+.1f},{rpy[1]:+.1f},{rpy[2]:+.1f})deg | "
            f"{q_str}"
        )
    cp = (out.get("controller_pose") or {}).get("xr_pos_m") or [0.0, 0.0, 0.0]
    cw = (out.get("controller_pose") or {}).get("world_pos_m") or [0.0, 0.0, 0.0]
    ee = out["ee_target_pose"]
    ep = ee["pos_m"]
    return (
        f"[{out['hand']}:{state}] "
        f"ctrl_xr=(X={cp[0]:+.4f},Y={cp[1]:+.4f},Z={cp[2]:+.4f})m "
        f"ctrl_world=(X={cw[0]:+.4f},Y={cw[1]:+.4f},Z={cw[2]:+.4f})m | "
        f"rel_pos=({p[0]:+.4f},{p[1]:+.4f},{p[2]:+.4f})m "
        f"rel_rpy=({rpy[0]:+.1f},{rpy[1]:+.1f},{rpy[2]:+.1f})deg | "
        f"ee_pos=({ep[0]:+.4f},{ep[1]:+.4f},{ep[2]:+.4f})m "
        f"gripper={grip:.2f}"
    )


def parse_host_port(spec: str) -> tuple[str, int]:
    host, port_s = spec.rsplit(":", 1)
    return host, int(port_s)


async def run_server(args: argparse.Namespace) -> None:
    global LATEST_TELEOP

    def make_mapper(side: str) -> RelativePoseMapper:
        return RelativePoseMapper(
            TeleopConfig(
                hand=side,
                clutch_button=args.clutch,
                press_threshold=args.press_threshold,
                release_threshold=args.release_threshold,
                position_scale=args.pos_scale,
                orientation_scale=args.rot_scale,
                position_filter_hz=args.pos_filter_hz,
                orientation_filter_hz=args.rot_filter_hz,
                accumulate_ee=not args.no_accumulate,
            )
        )

    mappers = {"left": make_mapper("left"), "right": make_mapper("right")}
    active_sides = ("left", "right") if args.hand == "both" else (args.hand,)

    ik_sessions: dict[str, Any] = {}
    if not args.no_rebot_ik:
        if RebotSplitIKSession is None:
            print(f"[IK] Disabled (rebot_ik unavailable: {REBOT_IK_IMPORT_ERR})", flush=True)
        else:
            try:
                for side in active_sides:
                    ik_sessions[side] = RebotSplitIKSession(
                        hand=side,
                        robot_model=args.robot_model,
                        clutch_button=args.clutch,
                        press_threshold=args.press_threshold,
                        release_threshold=args.release_threshold,
                        position_scale=args.pos_scale,
                        orientation_scale=args.rot_scale,
                    )
                print(
                    f"[IK] Enabled lerobot-teleoperator-rebot-vr SplitIK "
                    f"(model={args.robot_model}, sides={','.join(active_sides)})",
                    flush=True,
                )
            except Exception as exc:
                print(f"[IK] Failed to initialize rebot-vr SplitIK ({exc})", flush=True)
                for sess in ik_sessions.values():
                    sess.close()
                ik_sessions.clear()

    udp_sock: socket.socket | None = None
    udp_target: tuple[str, int] | None = None
    if args.udp_out:
        udp_target = parse_host_port(args.udp_out)
        udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    global _ACTIVE_V1_FORWARDER
    v1_forwarder: V1TcpForwarder | None = None
    if args.v1_forward:
        _, v1_port = parse_host_port(args.v1_forward)
        for side in ("left", "right"):
            V1_FORWARDERS[side] = V1TcpForwarder(
                ARM_HOSTS[side], v1_port, swap_trigger_grip=args.v1_swap_trigger_grip
            )
        v1_forwarder = V1_FORWARDERS["right"]
        _ACTIVE_V1_FORWARDER = v1_forwarder

    record_file = args.record.open("a", encoding="utf-8") if args.record else None
    subscribers: set[ServerConnection] = set()
    tcp_writers: set[asyncio.StreamWriter] = set()
    min_interval = 1.0 / args.print_hz if args.print_hz > 0 else 0.0
    last_print = 0.0
    last_feedback = 0.0
    prev_states: dict[str, str] = {}

    async def handle_tcp_client(
        reader: asyncio.StreamReader, writer: asyncio.StreamWriter
    ) -> None:
        tcp_writers.add(writer)
        peer = writer.get_extra_info("peername")
        print(f"[TCP] Teleop client connected: {peer}", flush=True)
        try:
            await reader.read(1)
        except Exception:
            pass
        finally:
            tcp_writers.discard(writer)
            try:
                writer.close()
            except Exception:
                pass

    def broadcast_tcp_line(line_bytes: bytes) -> None:
        if not tcp_writers:
            return
        dead: list[asyncio.StreamWriter] = []
        for writer in list(tcp_writers):
            try:
                writer.write(line_bytes)
            except Exception:
                dead.append(writer)
        for writer in dead:
            tcp_writers.discard(writer)

    async def broadcast_subscribers(text: str) -> None:
        if not subscribers:
            return
        dead: list[ServerConnection] = []
        for sub in list(subscribers):
            try:
                await sub.send(text)
            except Exception:
                dead.append(sub)
        for sub in dead:
            subscribers.discard(sub)

    async def ws_handler(ws: ServerConnection) -> None:
        nonlocal last_print, last_feedback
        global LATEST_TELEOP

        ws_path = ws.request.path.split("?", 1)[0] if ws.request else ""
        if ws_path == "/dashboard_ws":
            print(f"[DASHBOARD] Monitor connected: {ws.remote_address}", flush=True)
            try:
                while True:
                    await ws.send(json.dumps(_current_dashboard_snapshot(), ensure_ascii=False))
                    await asyncio.sleep(1.0 / 30.0)
            except Exception:
                pass
            return

        if ws_path == "/sub":
            subscribers.add(ws)
            print(f"[SUB] Teleop subscriber connected: {ws.remote_address}", flush=True)
            try:
                await ws.wait_closed()
            finally:
                subscribers.discard(ws)
            return

        print(f"[WS] Quest 3 connected from {ws.remote_address}", flush=True)
        try:
            async for message in ws:
                recv_ns = time.monotonic_ns()
                payload = json.loads(message)
                payload["received_monotonic_ns"] = recv_ns
                _record_head_pose(payload)
                if abs(FORWARD_YAW_RAD) > 1e-6:
                    payload = _apply_forward_yaw_to_payload(payload, FORWARD_YAW_RAD)

                if V1_FORWARDERS:
                    V1_FORWARDERS["left"].send(payload)
                    if ARM_HOSTS.get("right") != ARM_HOSTS.get("left"):
                        V1_FORWARDERS["right"].send(payload)
                elif v1_forwarder is not None:
                    v1_forwarder.send(payload)

                hands_out: dict[str, Any] = {}
                for side in ("left", "right"):
                    hand_entry = mappers[side].update(payload, now_ns=recv_ns)
                    if side in ik_sessions:
                        hand_entry["rebot_ik"] = ik_sessions[side].update(
                            payload, now_ns=recv_ns
                        )
                    hands_out[side] = hand_entry

                teleop_packet: dict[str, Any] = {
                    "timestamp_ns": recv_ns,
                    "coordinate_frame": "robot_base (X=forward, Y=left, Z=up)",
                    "clutch_button": args.clutch,
                    "hands": hands_out,
                }
                LATEST_TELEOP = teleop_packet
                encoded = json.dumps(teleop_packet, ensure_ascii=False)

                if udp_sock is not None and udp_target is not None:
                    udp_sock.sendto(encoded.encode("utf-8"), udp_target)

                broadcast_tcp_line((encoded + "\n").encode("utf-8"))
                await broadcast_subscribers(encoded)

                any_active = any(
                    teleop_packet["hands"][s]["active"] for s in active_sides
                )
                if record_file is not None and (not args.only_active or any_active):
                    record_file.write(encoded + "\n")
                    record_file.flush()

                now = time.monotonic()
                state_changed = any(
                    prev_states.get(s) != teleop_packet["hands"][s]["state"]
                    for s in active_sides
                )
                for s in active_sides:
                    prev_states[s] = teleop_packet["hands"][s]["state"]

                if state_changed or (
                    now - last_print >= min_interval and (not args.only_active or any_active)
                ):
                    last_print = now
                    if args.raw_json:
                        print(encoded, flush=True)
                    else:
                        lines = [
                            format_hand_line(teleop_packet["hands"][s])
                            for s in active_sides
                        ]
                        print(" || ".join(lines), flush=True)

                if now - last_feedback >= 0.1:
                    last_feedback = now
                    summary = {
                        side: {
                            "state": teleop_packet["hands"][side]["state"],
                            "active": teleop_packet["hands"][side]["active"],
                            "rel_pos": teleop_packet["hands"][side]["relative_pose"]["pos_m"],
                            "rel_rpy": teleop_packet["hands"][side]["relative_pose"]["rpy_deg"],
                            "ee_pos": teleop_packet["hands"][side]["ee_target_pose"]["pos_m"],
                            "q_deg": (teleop_packet["hands"][side].get("rebot_ik") or {}).get("joint_action_deg"),
                        }
                        for side in ("left", "right")
                    }
                    await ws.send(json.dumps(summary))
        except Exception as exc:
            print(f"[WS] Disconnected ({exc})", flush=True)

    tcp_server = None
    if args.tcp_port > 0:
        tcp_server = await asyncio.start_server(handle_tcp_client, args.host, args.tcp_port)

    loop = asyncio.get_running_loop()
    robot_udp_transport, _ = await loop.create_datagram_endpoint(
        _RobotTelemetryProtocol,
        local_addr=("0.0.0.0", args.robot_udp_port),
    )

    ADB_MONITOR.start()
    REMOTE_AGENT.start()
    try:
        async with serve(ws_handler, args.host, args.port, process_request=process_http):
            print(
                f"Quest 3 Teleop Server listening on http://{args.host}:{args.port}\n"
                f"  - Web Dashboard: http://{args.host}:{args.port}/dashboard\n"
                f"  - Logs Viewer  : http://{args.host}:{args.port}/logs\n"
                f"  - Hand: {args.hand}, Clutch: {args.clutch} "
                f"(press>={args.press_threshold}, release<={args.release_threshold})\n"
                f"  - HTTP latest JSON: http://{args.host}:{args.port}/latest\n"
                f"  - WebSocket stream: ws://{args.host}:{args.port}/sub\n"
                f"  - TCP JSONL stream: {args.host}:{args.tcp_port if args.tcp_port > 0 else 'disabled'}",
                flush=True,
            )
            await asyncio.Future()
    finally:
        ARM_MANAGER.stop()
        ADB_MONITOR.stop()
        REMOTE_AGENT.stop()
        CAN_READER.stop()
        robot_udp_transport.close()
        for sess in ik_sessions.values():
            sess.close()
        if tcp_server is not None:
            tcp_server.close()
            await tcp_server.wait_closed()
        if record_file is not None:
            record_file.close()
        if udp_sock is not None:
            udp_sock.close()
        for fwd in V1_FORWARDERS.values():
            fwd.close()
        V1_FORWARDERS.clear()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument(
        "--tcp-port",
        type=int,
        default=8766,
        help="TCP JSON-lines stream port for LeRobot Quest3Teleop (0 to disable)",
    )
    parser.add_argument("--hand", choices=("left", "right", "both"), default="right")
    parser.add_argument(
        "--clutch",
        choices=("trigger", "grip"),
        default="trigger",
        help="Button that engages relative pose output (default: trigger = index finger)",
    )
    parser.add_argument("--press-threshold", type=float, default=0.60)
    parser.add_argument("--release-threshold", type=float, default=0.45)
    parser.add_argument("--pos-scale", type=float, default=1.0)
    parser.add_argument("--rot-scale", type=float, default=1.0)
    parser.add_argument("--pos-filter-hz", type=float, default=0.0)
    parser.add_argument("--rot-filter-hz", type=float, default=0.0)
    parser.add_argument(
        "--no-accumulate",
        action="store_true",
        help="Reset ee_target_pose to origin on clutch release instead of holding",
    )
    parser.add_argument(
        "--only-active",
        action="store_true",
        help="Only print/record frames while clutch is pressed",
    )
    parser.add_argument("--print-hz", type=float, default=10.0)
    parser.add_argument("--record", type=Path, default=None)
    parser.add_argument("--raw-json", action="store_true")
    parser.add_argument(
        "--udp-out",
        default=None,
        help="Optional host:port to stream teleop JSON over UDP",
    )
    parser.add_argument(
        "--v1-forward",
        default=None,
        help="Optional host:port (e.g. 127.0.0.1:63901) for lerobot-teleoperator-rebot-vr",
    )
    parser.add_argument(
        "--v1-swap-trigger-grip",
        action="store_true",
        help="Map Quest index trigger -> V1 grip so rebot-vr clutch uses index trigger",
    )
    parser.add_argument(
        "--robot-model",
        choices=("b601_dm", "b601_rs"),
        default="b601_rs",
        help="reBot B601 kinematic model for lerobot-teleoperator-rebot-vr SplitIK",
    )
    parser.add_argument(
        "--robot-udp-port",
        type=int,
        default=8767,
        help="Local UDP port receiving live robot joint angles from run_rebot_vr_rs.py",
    )
    parser.add_argument(
        "--no-rebot-ik",
        action="store_true",
        help="Disable built-in rebot-vr SplitIK joint angle solving",
    )
    args = parser.parse_args()
    try:
        asyncio.run(run_server(args))
    except KeyboardInterrupt:
        print("\nStopped.")


if __name__ == "__main__":
    main()
