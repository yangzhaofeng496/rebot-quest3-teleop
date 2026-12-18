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
cp "$ROOT/macos/AppIcon.icns" "$RES_DIR/AppIcon.icns"
cp "$ROOT/VERSION" "$ROOT/server.py" "$ROOT/robot_agent.py" "$ROOT/teleop_mapper.py" "$ROOT/rebot_ik.py" "$ROOT/run_rebot_vr_rs.py" "$ROOT/analyze_teleop_log.py" "$ROOT/rs_mit_split_responsive.yaml" "$ROOT/dashboard.html" "$ROOT/logs.html" "$ROOT/index.html" "$APP_RES/"
cp -R "$ROOT/vendor/three" "$APP_RES/vendor/"
cp -R "$ROOT/vendor/reBotArm_control_py/urdf/RS" "$APP_RES/vendor/reBotArm_control_py/urdf/"
cp -R "$ROOT/vendor/lerobot-teleoperator-rebot-vr/src" "$ROOT/vendor/lerobot-teleoperator-rebot-vr/config" "$APP_RES/vendor/lerobot-teleoperator-rebot-vr/"

codesign --force --deep --sign - "$APP" >/dev/null 2>&1 || true

rm -f "$DIST/ReBot-Teleop-macOS.zip"
ditto -c -k --sequesterRsrc --keepParent "$APP" "$DIST/ReBot-Teleop-macOS.zip"

DMG_PATH="$DIST/ReBot-Teleop-macOS-AppleSilicon-arm64.dmg"
DMG_STAGE="$DIST/dmg_stage"
rm -rf "$DMG_STAGE" "$DMG_PATH"
mkdir -p "$DMG_STAGE"
cp -R "$APP" "$DMG_STAGE/"
ln -s /Applications "$DMG_STAGE/Applications"
hdiutil create \
  -volname "ReBot Teleop (Apple Silicon)" \
  -srcfolder "$DMG_STAGE" \
  -ov \
  -format UDZO \
  "$DMG_PATH"
rm -rf "$DMG_STAGE"

echo "Built: $APP"
echo "Packaged ZIP: $DIST/ReBot-Teleop-macOS.zip"
echo "Packaged DMG (Apple Silicon arm64): $DMG_PATH"
