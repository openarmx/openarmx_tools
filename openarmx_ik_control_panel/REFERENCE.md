# openarmx_ik_control_panel — Technical Reference

[中文技术详解](REFERENCE_CN.md) | [Package Overview (EN)](README.md) | [功能包简介 (CN)](README_CN.md)

**Version**: `V6.1`

## 1. Architecture & Operating Mechanism

`openarmx_ik_control_panel` implements `openarmx_ik_control_panel::IkControlPanel` inheriting from `rviz_common::Panel` (`ament_cmake`, license `CC-BY-NC-SA-4.0`).

### 1.1 Plugin & Node Model

- **Pluginlib Export**: Declared in `plugins/plugin_description.xml` as library `openarmx_ik_control_panel`, class `openarmx_ik_control_panel/IkControlPanel`.
- **Internal ROS 2 Node**: Owns `rclcpp::Node("openarmx_ik_control_panel_node")` spun by a `SingleThreadedExecutor` on a 10 Hz (`100 ms`) Qt timer.

### 1.2 Startup Safety Interlock

- `ik_enabled_` is initialized to `false`.
- `onInitialize()` immediately publishes `Bool(data=false)` on `openarmx_teleop_vr/ik_enable_override`.
- Although `save()` writes `ik_enabled` to `.rviz` configs, `load()` unconditionally ignores the stored flag and calls `setEnabledState(false)` so that loading a saved RViz layout can never auto-enable VR IK override on startup.

## 2. ROS 2 Interfaces

| Direction | Topic | Type | QoS | Notes |
| --- | --- | --- | --- | --- |
| Publish | `openarmx_teleop_vr/ik_enable_override` | `std_msgs/msg/Bool` | `KeepLast(1)`, `Reliable`, `TransientLocal` | Relative name (`/openarmx_teleop_vr/ik_enable_override` in root namespace) |

No topics are subscribed, and no services, actions, or ROS parameters are accessed.

## 3. Build & Testing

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
