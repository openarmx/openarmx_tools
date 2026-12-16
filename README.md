# openarmx_tools

[中文版](README_CN.md)

**Version**: `V6.1`

## Package Overview

`openarmx_tools` is the official RViz2 panel and command-line utility suite for the **OpenArmX V6.1** bimanual manipulator platform. It provides 12 modular ROS 2 packages spanning interactive joint/gripper/Cartesian control, runtime MIT gain tuning, motor health and torque-guard monitoring, MoveIt goal evaluation, joint-space repeatability testing, and trajectory teaching.

> **Prerequisite**: Confirm that the robot bringup or MoveIt control stack is running before operating any tool in this repository.

## Package Index

### 1. Interactive Control Panels

| Package | Type | Summary | Documentation |
| --- | --- | --- | --- |
| `openarmx_joint_slider_panel` | RViz2 Panel | Direct joint-space slider control for dual 7-DOF arms, grippers, or O6 dexterous hands with 50 Hz segmented stepping and live KDL TF preview | [README](openarmx_joint_slider_panel/README.md) · [中文](openarmx_joint_slider_panel/README_CN.md) · [Reference](openarmx_joint_slider_panel/REFERENCE.md) · [详解](openarmx_joint_slider_panel/REFERENCE_CN.md) |
| `openarmx_gripper_panel` | RViz2 Panel | Left, right, or synchronized dual gripper control (`0–44 mm`) with automatic Action-to-Topic backend fallback | [README](openarmx_gripper_panel/README.md) · [中文](openarmx_gripper_panel/README_CN.md) · [Reference](openarmx_gripper_panel/REFERENCE.md) · [详解](openarmx_gripper_panel/REFERENCE_CN.md) |
| `openarmx_kp_kd_panel` | RViz2 Panel | Runtime MIT `Kp`/`Kd` proportional scaling for arms and grippers with strict MIT mode gating, atomic writes, and RT diagnostics verification | [README](openarmx_kp_kd_panel/README.md) · [中文](openarmx_kp_kd_panel/README_CN.md) · [Reference](openarmx_kp_kd_panel/REFERENCE.md) · [详解](openarmx_kp_kd_panel/REFERENCE_CN.md) |
| `openarmx_ik_control_panel` | RViz2 Panel | Latched override toggle for VR teleoperation IK (`/openarmx_teleop_vr/ik_enable_override`) with mandatory OFF startup interlock | [README](openarmx_ik_control_panel/README.md) · [中文](openarmx_ik_control_panel/README_CN.md) · [Reference](openarmx_ik_control_panel/REFERENCE.md) · [详解](openarmx_ik_control_panel/REFERENCE_CN.md) |

**`openarmx_joint_slider_panel` Demo**

<img src="./assets/openarmx_joint_slider_panel.gif" alt="openarmx_joint_slider_panel demo" width="720" />

**`openarmx_gripper_panel` Demo**

<img src="./assets/openarmx_gripper_panel.gif" alt="openarmx_gripper_panel demo" width="720" />

**`openarmx_kp_kd_panel` Demo**

<img src="./assets/openarmx_kp_kd_panel.gif" alt="openarmx_kp_kd_panel demo" width="720" />

### 2. Cartesian Control & Trajectory Suite

| Package | Type | Summary | Documentation |
| --- | --- | --- | --- |
| `openarmx_cartesian_jog_panel` | RViz2 Panel | Hold-to-jog 6-DOF XYZ/RPY panel driving the 250 Hz RT Cartesian controller with 4-in-1 Mux standby integration, Base/Tool frame switching, and stall protection | [README](openarmx_cartesian_jog_panel/README.md) · [中文](openarmx_cartesian_jog_panel/README_CN.md) · [Reference](openarmx_cartesian_jog_panel/REFERENCE.md) · [详解](openarmx_cartesian_jog_panel/REFERENCE_CN.md) |
| `openarmx_cartesian_trajectory/` | Unified Suite (3 pkgs) | Unified documentation covering `openarmx_cartesian_trajectory_panel` (RViz2 single/dual-arm waypoint library), `openarmx_cartesian_trajectory_adapter` (KDL/Pinocchio Constrained CLIK), and `openarmx_cartesian_trajectory_action` (lightweight CTC action wrapper) | [README](openarmx_cartesian_trajectory/README.md) · [中文](openarmx_cartesian_trajectory/README_CN.md) · [Reference](openarmx_cartesian_trajectory/REFERENCE.md) · [详解](openarmx_cartesian_trajectory/REFERENCE_CN.md) |

### 3. Diagnostics, Verification & Teaching

| Package | Type | Summary | Documentation |
| --- | --- | --- | --- |
| `openarmx_motor_load_panel` | RViz2 Panel & App | Real-time 16-motor (`OB04`/`OB03`/`OB00`) torque bars, temperature, fault decoding, torque-guard status, decoupled gripper/bare-flange telemetry, and per-axis recovery/rearm | [README](openarmx_motor_load_panel/README.md) · [中文](openarmx_motor_load_panel/README_CN.md) · [Reference](openarmx_motor_load_panel/REFERENCE.md) · [详解](openarmx_motor_load_panel/REFERENCE_CN.md) |
| `openarmx_moveit_goal_panel` | RViz2 Panel | Dynamic SRDF named-goal planning/execution, runtime `allowed_start_tolerance` tuning, and per-arm independent random serial testing with torque-guard interlock | [README](openarmx_moveit_goal_panel/README.md) · [中文](openarmx_moveit_goal_panel/README_CN.md) · [Reference](openarmx_moveit_goal_panel/REFERENCE.md) · [详解](openarmx_moveit_goal_panel/REFERENCE_CN.md) |
| `openarmx_repeatability_panel` | RViz2 Panel | Joint-space pose capture, multi-cycle automated sequence execution, quintic speed/accel and stationarity checks, torque-guard interlock, and CSV export | [README](openarmx_repeatability_panel/README.md) · [中文](openarmx_repeatability_panel/README_CN.md) · [Reference](openarmx_repeatability_panel/REFERENCE.md) · [详解](openarmx_repeatability_panel/REFERENCE_CN.md) |
| `openarmx_teach` | Python CLI | Terminal YAML trajectory recording (`record_joint_states_always`) and multi-controller / multi-robot playback (`play_joint_trajectory`) | [README](openarmx_teach/README.md) · [中文](openarmx_teach/README_CN.md) · [Reference](openarmx_teach/REFERENCE.md) · [详解](openarmx_teach/REFERENCE_CN.md) |

**`openarmx_teach` Demo**

<img src="./assets/openarmx_teach.gif" alt="openarmx_teach demo" width="420" />

## Quick Build

Build all 12 packages from the workspace root:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select \
  openarmx_joint_slider_panel \
  openarmx_gripper_panel \
  openarmx_kp_kd_panel \
  openarmx_ik_control_panel \
  openarmx_cartesian_jog_panel \
  openarmx_cartesian_trajectory_action \
  openarmx_cartesian_trajectory_adapter \
  openarmx_cartesian_trajectory_panel \
  openarmx_motor_load_panel \
  openarmx_moveit_goal_panel \
  openarmx_repeatability_panel \
  openarmx_teach \
  --parallel-workers 2
source install/setup.bash
```

## Recommended Hardware Commissioning Workflow

1. Launch the robot control stack (`openarmx_bringup` or `openarmx_bimanual_moveit_config`).
2. Open `openarmx_motor_load_panel` (or standalone `motor_load_monitor`) to confirm all motors report normal health, temperature, and torque-guard status.
3. In MIT mode, use `openarmx_kp_kd_panel` to inspect or scale runtime stiffness/damping if needed.
4. Perform interactive motion commissioning with `openarmx_joint_slider_panel`, `openarmx_gripper_panel`, `openarmx_cartesian_jog_panel`, or `openarmx_cartesian_trajectory_panel`.
5. Run automated evaluation or demonstration via `openarmx_moveit_goal_panel`, `openarmx_repeatability_panel`, or `openarmx_teach`.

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
