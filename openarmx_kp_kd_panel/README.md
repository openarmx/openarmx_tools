# openarmx_kp_kd_panel

[中文版](README_CN.md) | [Technical Reference (EN)](REFERENCE.md) | [技术详解 (CN)](REFERENCE_CN.md)

**Version**: `V6.1`

## Package Overview

`openarmx_kp_kd_panel` is an RViz2 plugin (`openarmx_kp_kd_panel/KpKdPanel`) for runtime proportional scaling of MIT stiffness (`Kp`) and damping (`Kd`) gains on OpenArmX arms (J1–J7) and decoupled grippers (J8). It enforces strict MIT-mode gating before enabling controls, performs atomic parameter updates with readback validation, and verifies active real-time controller diagnostics. All updates are runtime-only and do not write to motor Flash memory.

## Key Capabilities

- **Single-Page Proportional Gain Sliders**: Independent percentage sliders for Arm KP (`0–250%`), Arm KD (`0–200%`), Gripper KP (`0–250%`), and Gripper KD (`0–200%`), each with a one-click reset-to-100% button and live mapped joint values.
- **Aligned Nominal Defaults (100%)**:
  - **Arm J1–J4 (`OB04` / `OB03`)**: `Kp = 150.0`; `Kd = 15.0` (J1/J2/J4), `20.0` (J3).
  - **Arm J5–J7 (`OB00`)**: `Kp = 50.0`; `Kd = 2.5`.
  - **Gripper J8 (`OB00`)**: `Kp = 50.0`; `Kd = 2.5`.
- **Strict MIT Mode Interlock (`MitModeMonitor`)**: Continuously inspects `controller_manager/list_controllers` and hardware/controller diagnostics; automatically disables all controls whenever CSP, Speed, mixed/conflicting, or stale states are detected.
- **Multi-Controller Synchronization**: Automatically detects enhanced MIT controllers vs. legacy hardware parameter nodes, synchronizing gains across `{left,right}_forward_position_controller`, `{left,right}_cartesian_controller`, `{left,right}_mit_joint_trajectory_controller`, `{left,right}_mit_cartesian_trajectory_controller`, and decoupled `openarmx_{left,right}_gripper_hardware_params`.
- **Namespace Support & Persistence**: Supports custom ROS namespaces and persists slider percentages, target arm selection, and namespace in `.rviz` files.

## Quick Start

### 1. Build

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select openarmx_kp_kd_panel --parallel-workers 2
source install/setup.bash
```

### 2. Prerequisites

Launch OpenArmX in **MIT** control mode (single-arm or bimanual). In CSP or Speed mode, the panel remains locked with an amber mode banner.

### 3. Load in RViz2

1. Open RViz2.
2. Select **Panels → Add New Panel**.
3. Choose **`openarmx_kp_kd_panel/KpKdPanel`** and click **OK**.
4. Confirm the mode banner indicates MIT mode is allowed, select `Right`, `Left`, or `Both` arms, adjust sliders as needed, and click **Apply KP/KD to All Joints**.

## Key Controls & Nominal Reference

| Control / Setting | Range / Options | Default | Mapped 100% Values |
| --- | --- | --- | --- |
| Target Arm | `Right` / `Left` / `Both` | `Both` | — |
| ROS Namespace | Optional prefix string | Empty | Applied to controller manager, parameter clients, and diagnostics |
| Arm KP | `0–250%` | `100%` | J1–J4: `150.0` (`OB04`/`OB03`), J5–J7: `50.0` (`OB00`) |
| Arm KD | `0–200%` | `100%` | J1/J2/J4: `15.0`, J3: `20.0`, J5–J7: `2.5` |
| Gripper KP | `0–250%` | `100%` | J8: `50.0` (`OB00`) |
| Gripper KD | `0–200%` | `100%` | J8: `2.5` (`OB00`) |

For the complete MIT mode gating matrix, 5-phase atomic apply protocol, ROS 2 interfaces, and automated GTest suite, see [REFERENCE.md](REFERENCE.md).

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
