#!/usr/bin/env python3
"""Launch official lerobot-teleoperator-rebot-vr runtime for real B601-RS + Quest 3."""

from __future__ import annotations

import os
import sys
import types
from dataclasses import dataclass
from pathlib import Path

def _append_rebot_site_packages() -> None:
    try:
        import motorbridge  # noqa: F401
        return
    except ImportError:
        pass
    env_sp = os.environ.get("REBOT_SITE_PACKAGES")
    if env_sp and env_sp not in sys.path and Path(env_sp).is_dir():
        sys.path.append(env_sp)
        return
    for base in (Path.home() / "miniconda3", Path.home() / "anaconda3", Path.home() / "mambaforge"):
        for candidate in base.glob("envs/rebot/lib/python3.*/site-packages"):
            s = str(candidate)
            if candidate.is_dir() and s not in sys.path:
                sys.path.append(s)
                return


_append_rebot_site_packages()

HERE = Path(__file__).resolve().parent
VENDOR_REBOT = HERE / "vendor" / "lerobot-teleoperator-rebot-vr"
REBOT_ROOT = VENDOR_REBOT if VENDOR_REBOT.is_dir() else (HERE.parent / "lerobot-teleoperator-rebot-vr")
PKG_DIR = REBOT_ROOT / "src" / "lerobot_teleoperator_rebot_vr"
DEFAULT_CFG = REBOT_ROOT / "config" / "rs_mit_split.yaml"


def _bootstrap() -> None:
    pkg = types.ModuleType("lerobot_teleoperator_rebot_vr")
    pkg.__path__ = [str(PKG_DIR)]
    sys.modules["lerobot_teleoperator_rebot_vr"] = pkg

    hw = types.ModuleType("lerobot_teleoperator_rebot_vr.hardware")
    hw.__path__ = [str(PKG_DIR / "hardware")]
    sys.modules["lerobot_teleoperator_rebot_vr.hardware"] = hw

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


def main() -> None:
    _bootstrap()
    from dataclasses import replace
    from lerobot_teleoperator_rebot_vr.hardware import profiles as profiles_mod
    from lerobot_teleoperator_rebot_vr.hardware import rs as rs_mod
    from lerobot_teleoperator_rebot_vr.runtime import real

    if profiles_mod.RS.feedback_tolerance_deg < 2.0:
        rs_tolerant = replace(profiles_mod.RS, feedback_tolerance_deg=2.0)
        profiles_mod.RS = rs_tolerant
        rs_mod.RS = rs_tolerant

    if "--control-config" not in sys.argv:
        sys.argv.extend(["--control-config", str(DEFAULT_CFG)])
    if "--robot-model" not in sys.argv:
        sys.argv.extend(["--robot-model", "b601_rs"])
    if (
        "-h" not in sys.argv
        and "--help" not in sys.argv
        and not any(arg == "--csv-log" or arg.startswith("--csv-log=") for arg in sys.argv[1:])
    ):
        from datetime import datetime
        session_dir = Path(__file__).resolve().parent / "logs" / "sessions" / datetime.now().strftime("%Y%m%d_%H%M%S")
        session_dir.mkdir(parents=True, exist_ok=True)
        sys.argv.extend(["--csv-log", str(session_dir / "frames.csv")])
        print(f"Session logs directory: {session_dir}", flush=True)
    real.main()


if __name__ == "__main__":
    main()
