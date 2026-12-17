#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")" && pwd)"
cd "$ROOT"

PYTHON_BIN="${PYTHON_BIN:-python3}"
if command -v "$PYTHON_BIN" >/dev/null 2>&1; then
  :
else
  echo "Error: python3 not found" >&2
  exit 1
fi

if [ ! -d "$ROOT/.venv" ]; then
  echo "[1/3] Creating virtual environment at $ROOT/.venv ..."
  "$PYTHON_BIN" -m venv "$ROOT/.venv"
fi

echo "[2/3] Installing Python dependencies ..."
"$ROOT/.venv/bin/pip" install --upgrade pip
"$ROOT/.venv/bin/pip" install -r "$ROOT/requirements.txt"

echo "[3/3] Building macOS desktop app (ReBot Teleop.app) ..."
bash "$ROOT/macos/build_app.sh"

echo ""
echo "Setup complete!"
echo "  - Mac App: $ROOT/dist/ReBot Teleop.app"
echo "  - Web Dashboard: http://127.0.0.1:8765/dashboard"
echo "  - Real Robot Launch:"
echo "      DYLD_LIBRARY_PATH=/usr/local/lib $ROOT/.venv/bin/python $ROOT/run_rebot_vr_rs.py --robot-port can0 --rs-zero-confirmed --control-config $ROOT/rs_mit_split_responsive.yaml"
