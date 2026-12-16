# openarmx_cartesian_jog_panel

[中文版](README_CN.md) | [Technical Reference (EN)](REFERENCE.md) | [技术详解 (CN)](REFERENCE_CN.md)

**Version**: `V6.1`

## Package Overview

`openarmx_cartesian_jog_panel` is an RViz2 plugin (`openarmx_cartesian_jog_panel/CartesianJogPanel`) for 6-DOF hold-to-jog Cartesian control (XYZ translation and RPY rotation) of the OpenArmX manipulator. It directly drives the 250 Hz real-time Cartesian controller (`left_cartesian_controller` / `right_cartesian_controller`), seamlessly supports standby auto-switching in the 4-in-1 unified Mux architecture, visualizes live Base/Tool TF coordinate frames, and enforces diagnostics-driven limit/stall protection.

## Key Capabilities

- The panel can run alongside the updated Web GUI on the same host. When the web client sends Cartesian commands to the selected arm, the panel disables jogging and identifies the sender. Press again after release.
- **Direct Real-Time Cartesian Streaming**: Streams `PoseStamped` targets at 200 Hz directly to `{left,right}_cartesian_controller/target_pose` (no external VR/IK intermediary required).
- **4-in-1 Unified Mux Integration**: Recognizes `Active` and `StandbyMux` (`<side>_controller_mux` online while Cartesian controller is inactive) states and preserves active jog sessions across `StandbyMux ↔ Active` transitions.
- **Base & Tool Frame Jogging**: Supports jogging in either **Base Frame** or **Tool Frame** coordinates with editable Base/Tool TF names and automatic `RViz MarkerArray` visualization (`"Cartesian Jog Frames"`).
- **Diagnostics Limit & Stall Protection**: Monitors `<side>_cartesian_controller/diagnostics` to stop jogging automatically upon controller blocking and latches the blocked axis direction near the limit origin to prevent repeated pushing into hard stops.
- **Persistent Preferences**: Saves arm selection, frames, linear/angular jog speeds, and marker visibility toggles in `.rviz` files.

## Quick Start

### 1. Build

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to openarmx_cartesian_jog_panel --parallel-workers 2
source install/setup.bash
```

### 2. Prerequisites

Launch OpenArmX with `{left,right}_cartesian_controller` active, or with the 4-in-1 unified controller Mux (`{left,right}_controller_mux`) running so the Cartesian controller can be activated on demand.

### 3. Load in RViz2

1. Launch RViz2.
2. Select **Panels → Add New Panel**.
3. Choose **`openarmx_cartesian_jog_panel/CartesianJogPanel`** and click **OK**.
4. Confirm backend status is `Active` or `StandbyMux`, verify Base/Tool frames and speeds, and press and hold any ±X/±Y/±Z/±R/±P/±Yaw button to jog.

## Key Controls & Defaults

| Control / Setting | Range / Options | Default | Description |
| --- | --- | --- | --- |
| Target Arm | `left` / `right` | `left` | Selects which arm controller to command |
| Base Frame | Editable (`openarmx_body_link0`, `world`, etc.) | `openarmx_body_link0` | Reference frame for display and Base-mode jogging |
| Tool Frame | Editable (`openarmx_<side>_link7_pico`, `openarmx_<side>_hand_tcp`, etc.) | `openarmx_<side>_link7_pico` | Tracked TCP frame automatically transformed to controller tip |
| Jog Reference Mode | `Base Frame` / `Tool Frame` | `Base Frame` | Selects coordinate axes for XYZ/RPY increments |
| Linear Speed | `0.1–50.0 mm/s` | `2.0 mm/s` | Translation jog speed |
| Angular Speed | `0.1–45.0 deg/s` | `2.0 deg/s` | Rotation jog speed |

For dual-node threading architecture, TF snapshot transformation math, diagnostics blocking policies, and ROS 2 interfaces, see [REFERENCE.md](REFERENCE.md).

---

## 📞 Contact Us

### Chengdu Changshu Robotics Co., Ltd.
**成都长数机器人有限公司**

| Contact | Information |
|---------|-------------|
| 📧 Email | openarmrobot@gmail.com |
| 📱 Phone / WeChat | +86-17746530375 |
| 🌐 Website | https://openarmx.com/ |
| 🌐 Documentation | http://docs.openarmx.com/ |
| 📍 Address | Daochao Robotics Experience Base (Tomorrow City), Tianjin Humanoid Robot Center, Xiqing District, Tianjin, China |
| 👤 Contact | Mr. Wang |
