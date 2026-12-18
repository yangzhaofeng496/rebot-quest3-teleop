#!/usr/bin/env bash
set -euo pipefail

# Run this script on the remote Linux host (192.168.2.61) that connects to the robot arm via CAN.
# It configures SocketCAN (can0 @ 1Mbps), verifies Python dependencies, and starts robot_agent.py on port 8770.

BITRATE="${CAN_BITRATE:-1000000}"
CAN_IFACE="${CAN_IFACE:-can0}"
AGENT_PORT="${AGENT_PORT:-8770}"
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"

echo "[1/3] Checking Linux SocketCAN interface ($CAN_IFACE @ $BITRATE bps)..."
if ip link show "$CAN_IFACE" >/dev/null 2>&1; then
  sudo ip link set "$CAN_IFACE" down || true
  sudo ip link set "$CAN_IFACE" up type can bitrate "$BITRATE"
  sudo ip link set "$CAN_IFACE" txqueuelen 1000 || true
  ip -details link show "$CAN_IFACE" | head -n 5
else
  echo "ERROR: Network interface '$CAN_IFACE' not found!"
  echo "Please plug in your USB-CAN adapter (PCAN-USB / gs_usb) and check 'dmesg | tail -n 20'."
  exit 1
fi

echo "[2/3] Checking Python runtime..."
PYTHON_BIN="${PYTHON_BIN:-$(command -v python3)}"
echo "Using Python: $PYTHON_BIN"
"$PYTHON_BIN" - <<'EOF'
missing = []
for mod in ("numpy", "scipy", "yaml", "motorbridge"):
    try:
        __import__(mod)
    except Exception:
        missing.append(mod)
if missing:
    print("WARNING: Missing Python modules:", ", ".join(missing))
    print("Please activate your conda/venv environment (e.g. 'conda activate rebot') before running.")
else:
    print("Core Python modules OK.")
EOF

echo "[3/3] Starting robot_agent.py on 0.0.0.0:$AGENT_PORT ..."
cd "$ROOT"
exec "$PYTHON_BIN" "$ROOT/robot_agent.py" --host 0.0.0.0 --port "$AGENT_PORT" --robot-port "$CAN_IFACE"
