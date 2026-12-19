#!/usr/bin/env bash
set -euo pipefail

# Run this script on the remote Linux host (e.g. 192.168.2.61) that connects to both robot arms via can0 & can1.
# It configures SocketCAN (can0 & can1 @ 1Mbps), verifies Python dependencies, and starts robot_agent.py on port 8770.

BITRATE="${CAN_BITRATE:-1000000}"
LEFT_CAN="${LEFT_CAN:-can0}"
RIGHT_CAN="${RIGHT_CAN:-can1}"
AGENT_PORT="${AGENT_PORT:-8770}"
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"

bring_up_can() {
  local iface="$1"
  if ip link show "$iface" >/dev/null 2>&1; then
    sudo ip link set "$iface" down || true
    sudo ip link set "$iface" up type can bitrate "$BITRATE"
    sudo ip link set "$iface" txqueuelen 1000 || true
    ip -details link show "$iface" | head -n 5
    return 0
  else
    echo "WARNING: Network interface '$iface' not found."
    return 1
  fi
}

echo "[1/3] Checking Linux SocketCAN interfaces ($LEFT_CAN & $RIGHT_CAN @ $BITRATE bps)..."
FOUND=0
bring_up_can "$LEFT_CAN" && FOUND=$((FOUND + 1)) || true
bring_up_can "$RIGHT_CAN" && FOUND=$((FOUND + 1)) || true
if [ "$FOUND" -eq 0 ]; then
  echo "ERROR: Neither $LEFT_CAN nor $RIGHT_CAN was found! Check USB-CAN adapters and 'dmesg | tail -n 20'."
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

echo "[3/3] Starting robot_agent.py on 0.0.0.0:$AGENT_PORT (left=$LEFT_CAN, right=$RIGHT_CAN)..."
cd "$ROOT"
exec "$PYTHON_BIN" "$ROOT/robot_agent.py" --host 0.0.0.0 --port "$AGENT_PORT" --left-can "$LEFT_CAN" --right-can "$RIGHT_CAN"
