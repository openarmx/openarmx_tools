# openarmx_gripper_panel — Technical Reference

[中文技术详解](REFERENCE_CN.md) | [Package Overview (EN)](README.md) | [功能包简介 (CN)](README_CN.md)

**Version**: `V6.1`

## 1. Architecture & Operating Mechanism

`openarmx_gripper_panel` implements `openarmx_gripper_panel::GripperPanel` inheriting from `rviz_common::Panel` (`ament_cmake`, license `CC-BY-NC-SA-4.0`).

### 1.1 Plugin & Executor Model

- **Pluginlib Export**: Declared in `plugins/plugin_description.xml` as library `openarmx_gripper_panel`, class `openarmx_gripper_panel/GripperPanel`.
- **Internal ROS 2 Node**: Creates `rclcpp::Node("gripper_panel_node")` spun by a `SingleThreadedExecutor` inside a 20 Hz Qt timer (`ros_timer_`, 50 ms).
- **Status Polling**: A 2 Hz timer (`status_timer_`, 500 ms, plus an initial 250 ms one-shot trigger) updates connection state for both sides.

### 1.2 Per-Side Backend Selection (`detectSideMode`)

For each side (`left` and `right`), the panel evaluates backends in strict priority order:

1. **Action Mode** (preferred): Selected when `{left,right}_gripper_controller/gripper_cmd` action server reports ready.
2. **Topic Mode** (fallback): Selected if the action server is not ready, using the first publisher with `get_subscription_count() > 0`:
   - Primary topic: `{left,right}_gripper_controller/commands`
   - Secondary topic: `{left,right}_gripper_forward_position_controller/commands`
3. **Disconnected (`None`)**: Neither Action server nor Topic subscriber is available.

### 1.3 Execution Safety & Timeout Guard

- If any selected side resolves to `None` (in `both` mode, both left and right must be available), execution is blocked and a red error banner is displayed.
- For `both` in Action mode, `right_gripper_client_->async_send_goal` and `left_gripper_client_->async_send_goal` are dispatched back-to-back without artificial delay.
- Action executions set `command_in_flight_ = true` (disabling the Apply button) and increment `command_generation_` to discard stale asynchronous callbacks.
- An **8000 ms** one-shot timer unlocks the UI with an amber timeout warning if Action results do not arrive in time.

## 2. ROS 2 Interfaces

### 2.1 Actions Called

| Action Name | Action Type | Goal Fields |
| --- | --- | --- |
| `left_gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand` | `command.position = slider_mm / 1000.0`, `command.max_effort = 10.0` |
| `right_gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand` | `command.position = slider_mm / 1000.0`, `command.max_effort = 10.0` |

### 2.2 Published Topics (Fallback)

| Topic | Type | QoS | Payload |
| --- | --- | --- | --- |
| `left_gripper_controller/commands` | `std_msgs/msg/Float64MultiArray` | `rclcpp::QoS(1)` | 1-element vector `[position_m]` (preferred topic fallback) |
| `right_gripper_controller/commands` | `std_msgs/msg/Float64MultiArray` | `rclcpp::QoS(1)` | 1-element vector `[position_m]` (preferred topic fallback) |
| `left_gripper_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | `rclcpp::QoS(1)` | 1-element vector `[position_m]` (secondary topic fallback) |
| `right_gripper_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | `rclcpp::QoS(1)` | 1-element vector `[position_m]` (secondary topic fallback) |

No topics are subscribed, and no services or ROS parameters are accessed.

## 3. Constants & Configuration

| Constant / Key | Value | Description |
| --- | --- | --- |
| `GRIPPER_CLOSED` | `0.0 m` (`0 mm`) | Closed preset |
| `GRIPPER_HALF` | `0.022 m` (`22 mm`) | Half-open preset |
| `GRIPPER_OPEN` | `0.044 m` (`44 mm`) | Full-open preset |
| `SLIDER_MAX` | `44` (`mm`) | Slider upper bound |
| Action `max_effort` | `10.0` | Hardcoded effort limit for `GripperCommand` |
| `ros_timer_` / `status_timer_` | `50 ms` / `500 ms` | Executor spin and backend check periods |
| Action timeout | `8000 ms` | Watchdog for stuck Action responses |
| RViz config key | `gripper_selection` | Persists combo index (`0`=left, `1`=right, `2`=both) |

## 4. Build & Testing

- **Tests**: `BUILD_TESTING` runs `ament_lint_auto` (with `copyright`, `cpplint`, and `uncrustify` disabled). No standalone unit tests are defined.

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
