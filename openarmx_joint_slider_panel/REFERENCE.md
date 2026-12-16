# openarmx_joint_slider_panel — Technical Reference

[中文技术详解](REFERENCE_CN.md) | [Package Overview (EN)](README.md) | [功能包简介 (CN)](README_CN.md)

**Version**: `V6.1`

## 1. Architecture & Operating Mechanism

`openarmx_joint_slider_panel` implements `openarmx_joint_slider_panel::JointSliderPanel` inheriting from `rviz_common::Panel` (version `V6.1`, `ament_cmake`, C++17).

### 1.1 Plugin & Node Execution Model

- **Pluginlib Export**: Declared in `plugins/plugin_description.xml` as library `openarmx_joint_slider_panel`, class `openarmx_joint_slider_panel/JointSliderPanel`.
- **Internal ROS 2 Node**: Owns a dedicated `rclcpp::Node("openarmx_joint_slider_panel")` spun by a `SingleThreadedExecutor` inside a 20 Hz Qt timer (`ros_spin_timer_`, 50 ms).
- **Command Worker Thread**: A dedicated background `std::thread` (`commandWorkerLoop`) executes at **50 Hz** (`20 ms` period) protected by a mutex. On every cycle, it advances `command_target_` toward `desired_target_` by at most `jointStepRad()` for each arm joint and `gripperStepMeters()` for each gripper, publishing only when at least one joint position changes.

### 1.2 Initialization Gate & Idle Auto-Sync

- `command_state_initialized_` starts `false`. Arm and gripper commands are suppressed until `/joint_states` has provided valid values for all required joints:
  - **Gripper mode**: 14 arm joints (`openarmx_{left,right}_joint1..7`) + 2 finger joints (`openarmx_{left,right}_finger_joint1`).
  - **O6 Hand mode**: 14 arm joints (`openarmx_{left,right}_joint1..7`).
- When the user is not actively dragging a slider (`!slider_interacting_`) and `|desired_target_ - command_target_| < 1e-6`, incoming `/joint_states` updates keep both `desired_target_`, `command_target_`, and the UI sliders synchronized with the real/simulated robot state.

### 1.3 URDF Loading & Real-Time KDL Preview

- Joint limits and kinematic structure are obtained primarily from `/robot_description` (`TransientLocal`).
- If `/robot_description` has not arrived, the panel falls back to querying the `robot_description` string parameter via `rclcpp::AsyncParametersClient` from `/robot_state_publisher`, `/controller_manager`, `/move_group`, and any namespaced nodes containing those substrings (2 s request timeout, retried every 2 s).
- Once the URDF is parsed into a `KDL::Tree` (including mimic joint relations), live preview is unconditionally active (`live_preview_enabled_ = true`). A 20 Hz timer (with 500 ms keepalive and 40 ms debounce) computes forward kinematics from the current slider target positions (independent of step rate) and broadcasts **two** TF trees anchored to `world`:
  - `world -> preview_<link>`
  - `world -> preview_/<link>`

## 2. ROS 2 Interfaces

### 2.1 Published Topics

| Topic | Type | QoS | Payload & Semantics |
| --- | --- | --- | --- |
| `left_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | Depth `10` (Reliable / Volatile) | 8 doubles `[J1..J7, finger_joint1]` in Gripper mode; 7 doubles `[J1..J7]` in O6 Hand mode |
| `right_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | Depth `10` (Reliable / Volatile) | 8 doubles `[J1..J7, finger_joint1]` in Gripper mode; 7 doubles `[J1..J7]` in O6 Hand mode |
| `openarmx/o6/left/command` | `sensor_msgs/msg/JointState` | Depth `10` (Reliable / Volatile) | Published immediately in O6 Hand mode; 6 joints with `position` in `0–255`, `velocity`/`effort` zeroed |
| `openarmx/o6/right/command` | `sensor_msgs/msg/JointState` | Depth `10` (Reliable / Volatile) | Same as left O6 hand command |
| `/tf` | `tf2_msgs/msg/TFMessage` | `tf2_ros::TransformBroadcaster` | Live KDL preview transforms (`preview_<link>` and `preview_/<link>`) |

### 2.2 Subscribed Topics

| Topic | Type | QoS | Purpose |
| --- | --- | --- | --- |
| `joint_states` | `sensor_msgs/msg/JointState` | Depth `30` | Initialization gate and idle UI/target synchronization |
| `/robot_description` | `std_msgs/msg/String` | `KeepLast(1)`, `Reliable`, `TransientLocal` | Primary URDF source for joint limits and KDL preview tree |

### 2.3 Parameter Queries

- Queries `robot_description` (string) via `AsyncParametersClient` as fallback when `/robot_description` is unavailable.

## 3. Joint Mapping, Presets & Hardcoded Constants

### 3.1 Joint Naming

- **Left Arm**: `openarmx_left_joint1` through `openarmx_left_joint7`, gripper `openarmx_left_finger_joint1`.
- **Right Arm**: `openarmx_right_joint1` through `openarmx_right_joint7`, gripper `openarmx_right_finger_joint1`.
- **O6 Hands (per side)**: `thumb_cmc_pitch`, `thumb_cmc_yaw`, `index_mcp_pitch`, `middle_mcp_pitch`, `ring_mcp_pitch`, `pinky_mcp_pitch`.

### 3.2 Default Ranges, Presets & Timers

| Constant / Parameter | Value | Notes |
| --- | --- | --- |
| Fallback arm range (pre-URDF) | `-3.141 .. +3.141 rad` | `kArmSliderScale = 1000` (`0.001 rad`/tick) |
| Gripper range | `0 .. 44 mm` (`0.000 .. 0.044 m`) | Hidden in O6 Hand mode |
| O6 range | `0 .. 255` | Integer command units |
| O6 `Open` preset | `{200, 255, 255, 255, 255, 255}` | Published immediately |
| O6 `Close` preset | `{0, 0, 0, 0, 0, 0}` | Published immediately |
| Arm `Hands Up` preset | Both arms J4 = `1.8 rad`, all others `0.0`, grippers `0 mm` | Executed via 50 Hz stepping |
| Arm `Home` preset | All arm joints `0.0 rad`, grippers `0 mm` | Executed via 50 Hz stepping |
| Default joint step | `10 mrad/cycle` (`0.010 rad`, range `1–200`) | Saved in `.rviz` as `joint_step_mrad` |
| Default gripper step | `1.0 mm/cycle` (range `0.1–10.0 mm`) | Saved in `.rviz` as `gripper_step_tenth_mm` |
| Timers | ROS spin `50 ms`, status `1000 ms`, preview `50 ms` (keepalive `500 ms`, debounce `40 ms`), worker `20 ms` | — |

### 3.3 RViz Config Keys

- `end_effector_mode`
- `joint_step_mrad`
- `gripper_step_tenth_mm`

## 4. Operational Constraints & Testing

- **Controller Mode Check**: The panel does not query `controller_manager/list_controllers` or verify the active hardware control mode. Ensure `{left,right}_forward_position_controller` is active in position mode (not velocity/speed mode) prior to operation.
- **Bimanual Initialization Requirement**: In Gripper mode, all 16 joint names must appear in `/joint_states` before command output is enabled (14 arm joints in Hand mode).
- **Tests**: `BUILD_TESTING` executes `ament_lint_auto` (with `copyright`, `cpplint`, and `uncrustify` disabled). No standalone unit tests are defined.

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
