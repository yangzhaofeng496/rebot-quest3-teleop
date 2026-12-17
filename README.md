# ReBot B601-RS + Meta Quest 3 WebXR 遥操作上位机

基于 **Meta Quest 3 WebXR + Three.js URDF 数字孪生 + Split-IK / MIT 力控** 的开箱即用遥操作仓库与 macOS 桌面应用。

## 核心特性
- **双栏实时网页上位机 (`/dashboard`)**
  - 左栏：B601-RS 实时 3D URDF 模型与 7 轴关节角（`J1~J6` + 夹爪 `J7`），支持 CAN 只读直连与控制流同步。
  - 右栏：Quest 3 手柄相对中心原点 `(0,0,0)` 3D 轨迹与 `ΔX/ΔY/ΔZ`、`Trigger/Grip/A/B` 实时状态。
- **Quest 3 MR 透视支持**
  - 在 Quest 3 浏览器点击 **`进入 MR 透视 (AR)`**，直接在现实透视画面中渲染双栏网页面板。
  - **按住左/右手柄摇杆中间**可随时拖动摆放网页面板位置，松开即固定。
- **macOS 一键桌面应用 (`ReBot Teleop.app`)**
  - 双击打开独立桌面窗口并自动启动本地上位机服务，关闭窗口自动清理后台进程。
- **实机故障诊断与飞行记录器**
  - 每次运行 `run_rebot_vr_rs.py` 自动在 `logs/sessions/<时间戳>/` 保存 `frames.csv`、`session.log`、`events.jsonl` 与故障快照 `fault_report.json`，可用 `analyze_teleop_log.py` 一键分析。

---

## 快速开始（开箱即用）

### 1. 克隆并一键安装
```bash
git clone https://github.com/yangzhaofeng496/rebot-quest3-teleop.git
cd rebot-quest3-teleop
./setup.sh
```
运行 `./setup.sh` 后会自动创建 `.venv`、安装依赖，并在 `dist/ReBot Teleop.app` 生成 Mac 桌面软件。

### 2. 打开网页上位机（Mac 软件）
- 直接双击 `dist/ReBot Teleop.app`（可拖入 `/Applications` 使用）。
- 窗口顶部内置：**刷新**、**在浏览器中打开**、**推送到 Quest 3 (ADB)** 按钮。

### 3. 连接 Quest 3（USB ADB 端口映射）
```bash
~/Library/Android/sdk/platform-tools/adb reverse tcp:8765 tcp:8765
```
在 Quest 3 浏览器打开 `http://127.0.0.1:8765/dashboard`，点击 **`进入 MR 透视 (AR)`**。

### 4. 启动 B601-RS 实机遥操作（需已安装 `motorbridge` 与 `/usr/local/lib/libPCBUSB.dylib`）
```bash
DYLD_LIBRARY_PATH=/usr/local/lib .venv/bin/python run_rebot_vr_rs.py \
  --robot-port can0 \
  --rs-zero-confirmed \
  --control-config rs_mit_split_responsive.yaml
```
*(若 `motorbridge` 安装在 conda `rebot` 环境，`run_rebot_vr_rs.py` 会自动查找 `~/miniconda3/envs/rebot` 或 `REBOT_SITE_PACKAGES`。)*

### 5. 故障日志分析
```bash
.venv/bin/python analyze_teleop_log.py
```

---

## 手动构建 Mac 软件（Apple Silicon 苹果芯片）
```bash
bash macos/build_app.sh
```
输出位于 `dist/ReBot Teleop.app`、`dist/ReBot-Teleop-macOS-AppleSilicon-arm64.dmg` 与 `dist/ReBot-Teleop-macOS.zip`。
