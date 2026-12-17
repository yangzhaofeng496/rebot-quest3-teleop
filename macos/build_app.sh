#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DIST="$ROOT/dist"
APP="$DIST/ReBot Teleop.app"
CONTENTS="$APP/Contents"
MACOS_DIR="$CONTENTS/MacOS"
RES_DIR="$CONTENTS/Resources"
APP_RES="$RES_DIR/app"

rm -rf "$APP"
mkdir -p "$MACOS_DIR" "$APP_RES/vendor/reBotArm_control_py/urdf" "$APP_RES/vendor/lerobot-teleoperator-rebot-vr"

echo "Compiling ReBotTeleop..."
swiftc \
  -O \
  -framework Cocoa \
  -framework WebKit \
  "$ROOT/macos/ReBotTeleopApp.swift" \
  -o "$MACOS_DIR/ReBotTeleop"

cp "$ROOT/macos/Info.plist" "$CONTENTS/Info.plist"
cp "$ROOT/server.py" "$ROOT/teleop_mapper.py" "$ROOT/rebot_ik.py" "$ROOT/dashboard.html" "$ROOT/index.html" "$APP_RES/"
cp -R "$ROOT/vendor/three" "$APP_RES/vendor/"
cp -R "$ROOT/vendor/reBotArm_control_py/urdf/RS" "$APP_RES/vendor/reBotArm_control_py/urdf/"
cp -R "$ROOT/vendor/lerobot-teleoperator-rebot-vr/src" "$ROOT/vendor/lerobot-teleoperator-rebot-vr/config" "$APP_RES/vendor/lerobot-teleoperator-rebot-vr/"

codesign --force --deep --sign - "$APP" >/dev/null 2>&1 || true

rm -f "$DIST/ReBot-Teleop-macOS.zip"
ditto -c -k --sequesterRsrc --keepParent "$APP" "$DIST/ReBot-Teleop-macOS.zip"

echo "Built: $APP"
echo "Packaged: $DIST/ReBot-Teleop-macOS.zip"
