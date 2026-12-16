# openarmx_joint_slider_panel

[中文版](README_CN.md) | [Technical Reference (EN)](REFERENCE.md) | [技术详解 (CN)](REFERENCE_CN.md)

**Version**: `V6.1`

## Package Overview

`openarmx_joint_slider_panel` is an RViz2 plugin (`openarmx_joint_slider_panel/JointSliderPanel`) for direct joint-space slider control of the OpenArmX bimanual manipulator. It supports both **Gripper Mode** (7-DOF arms + 1-DOF grippers per side) and **O6 Hand Mode** (7-DOF arms + 6-DOF O6 dexterous hands per side), providing segmented background stepping, preset poses, and real-time KDL kinematic preview transforms.

## Key Capabilities

- **Dual End-Effector Modes**: Switch dynamically between `Gripper` mode (8-axis per arm) and `O6 Hand` mode (7-axis arm + 6-DOF hand per side).
- **Segmented Motion Stepping**: A 50 Hz background worker incrementally advances published commands toward slider targets using configurable per-cycle step limits (`1–200 mrad/cycle` for arm joints, `0.1–10.0 mm/cycle` for grippers) to avoid abrupt command jumps.
- **Initialization & Sync Safety**: Arm and gripper command publication remains gated until `/joint_states` provides all required joint positions; when idle, sliders automatically synchronize with live joint feedback.
- **Preset Poses & Live Preview**: One-click `Hands Up` and `Home` presets, O6 `Open` / `Close` buttons, and live KDL TF preview broadcasting (`preview_<link>` and `preview_/<link>`).
- **RViz Configuration Persistence**: Automatically saves and restores the end-effector mode and step sizes in `.rviz` files.

## Quick Start

### 1. Build

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select openarmx_joint_slider_panel --parallel-workers 2
source install/setup.bash
```

### 2. Prerequisites

Ensure the robot bringup stack is running and that `left_forward_position_controller` and `right_forward_position_controller` are active (for example, `openarmx_bringup` or MoveIt bringup with forward position controllers enabled).

> **Note**: This panel publishes directly to `{left,right}_forward_position_controller/commands` and does not inspect the active controller mode. Confirm that forward position controllers are active in position mode (MIT or CSP) before moving sliders.

### 3. Load in RViz2

1. Open RViz2.
2. Select **Panels → Add New Panel**.
3. Choose **`openarmx_joint_slider_panel/JointSliderPanel`** and click **OK**.
4. Wait for the status bar to confirm `/joint_states` synchronization before adjusting sliders or triggering presets.

## Key Configuration & Controls

| Control / Setting | Range / Options | Default | Description |
| --- | --- | --- | --- |
| End-Effector Mode | `Gripper` / `Hand (O6)` | `Gripper` | Selects 8-axis arm+gripper or 7-axis arm + 6-DOF O6 hand |
| Arm Joint Sliders (L/R J1–J7) | Loaded from URDF (fallback `±3.141 rad`) | Synced to `/joint_states` | Displayed in degrees; `0.001 rad` internal resolution |
| Gripper Sliders (L/R) | `0–44 mm` (`0.000–0.044 m`) | Synced to `/joint_states` | Hidden in O6 Hand mode |
| O6 Hand Sliders (L/R × 6) | `0–255` | `0` | Published immediately on change (no segmented stepping) |
| Joint Step Size | `1–200 mrad/cycle` (`0.001–0.200 rad`) | `10 mrad` (`0.010 rad`) | Maximum per-cycle arm command increment at 50 Hz |
| Gripper Step Size | `0.1–10.0 mm/cycle` | `1.0 mm` | Maximum per-cycle gripper increment at 50 Hz |
| Presets | `Hands Up` / `Home` | — | `Hands Up`: both J4 = `1.8 rad`, others `0`; `Home`: all `0` |

For detailed ROS 2 interfaces, URDF discovery logic, KDL preview frames, and threading architecture, see [REFERENCE.md](REFERENCE.md).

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
