# openarmx_jog_interlock — Technical Reference

[中文技术详解](REFERENCE_CN.md) | [Package Overview (EN)](README.md) | [功能包简介 (CN)](README_CN.md)

**Version**: `V6.1`

## 1. Architecture & Operating Mechanism

`openarmx_jog_interlock` builds a C++17 static library (`POSITION_INDEPENDENT_CODE ON`, `ament_cmake`, license `CC-BY-NC-SA-4.0`) exported via `ament_export_targets(export_openarmx_jog_interlock HAS_LIBRARY_TARGET)`. It contains two decoupled components:

1. **Channel Ownership & Activity Interlock** (`channel.hpp` / `src/channel.cpp`) — runtime arbitration per arm or gripper command topic.
2. **Cartesian Jog Math** (`cartesian_jog.hpp`) — header-only 6-DOF incremental pose integration.

### 1.1 Local Atomic Ownership (`AF_UNIX` Abstract Socket)

- Each `Channel` instance models one command channel on one arm and does **not** acquire ownership at construction time.
- The lock key is scoped by ROS domain ID:
  - **Cartesian Pose channel**: `openarmx.jog.<ROS_DOMAIN_ID><pose_topic_name>`
  - **Gripper channel**: `openarmx.jog.<ROS_DOMAIN_ID><node_namespace>/<side>_gripper`
- Calling `begin()` checks current remote activity first; if idle and not already holding a descriptor, it creates a `SOCK_DGRAM | SOCK_CLOEXEC` Unix socket and binds it to the Linux abstract namespace (`sun_path[0] == '\0'`).
- Binding is atomic in the kernel: if another local process already holds the channel, `bind()` fails with `EADDRINUSE` and `begin()` returns `Source::Local`. If the socket cannot be created or the key exceeds `sizeof(sockaddr_un::sun_path)`, `begin()` returns `Source::Unavailable`.
- Closing the socket in `end()` or `~Channel()` (or abnormal process termination) immediately releases the abstract address with zero leftover files on disk.

### 1.2 Passive Topic Observation & Sender Classification

- Subscriptions use `rclcpp::QoS(1).best_effort()` and never poll the ROS graph while idle.
- Every incoming sample carries an RMW `publisher_gid`:
  - Samples whose GID matches the channel's own publisher (`rmw_compare_gids_equal`) are ignored.
  - When a new GID is observed, the observer queries `node.get_publishers_info_by_topic(topic)` once and caches the node name. If DDS has not yet populated the node name (`_NODE_NAME_UNKNOWN_`), the channel still blocks immediately and retries name lookup at a bounded `100 ms` interval.
- **Four-in-one mux echo filtering**: For `PoseStamped` channels, `publish()` records the last 32 sent poses in a ring buffer (`std::array<Pose, 32>`). If a message from `<side>_controller_mux` matches any entry in that buffer, it is ignored so mux switching does not self-interrupt the active jog client.
- **Source classification**:
  - `web_gui_jog_worker` (or legacy `vla_jog_worker`) → `Source::Web`
  - `openarmx_cartesian_jog_panel_tf_node` or `gripper_panel_node` → `Source::Rviz`
  - Any other publisher (excluding `<side>_controller_mux` while an existing activity window is still live) → `Source::Other`
- **Activity window & latched interruption**:
  - Each competing sample extends `until = Clock::now() + 300ms`.
  - If the local client currently holds the lock (`fd >= 0`), `interrupted` is latched to `true`. Subsequent `publish()` calls return `false` until `end()` is called, even after the competing sender stops publishing.

### 1.3 Cartesian Jog Integration (`cartesian_jog.hpp`)

- `Axes = std::array<double, 6>` stores normalized axis inputs `[X, Y, Z, Roll, Pitch, Yaw]`.
- `linearSpeed(int tenths_mm_s)` converts `0.1 mm/s` ticks to `m/s` (`* 0.0001`).
- `angularSpeed(int tenths_deg_s)` converts `0.1 deg/s` ticks to `rad/s` (`* 0.1 * pi / 180`).
- `tickSeconds(double elapsed)` clamps frame delta time into `[0.001, 0.050]` seconds.
- `integrate(tf2::Transform& target, const Axes& axes, bool tool_mode, double linear, double angular)`:
  - Builds translation vector `(axes[0..2] * linear)` and sequential axis-angle rotation quaternion `R_x * R_y * R_z` for non-zero rotational axes (`|amount| >= 1e-12`).
  - **Tool frame (`tool_mode == true`)**: translates along rotated tool axes (`target.origin += quatRotate(q, translation)`) and applies intrinsic rotation (`q * rotation`).
  - **Base frame (`tool_mode == false`)**: translates directly in base frame (`target.origin += translation`) and applies extrinsic rotation around the tool origin (`rotation * q`).
  - Re-normalizes the resulting quaternion on every step.

## 2. Public C++ API & ROS 2 Interfaces

### 2.1 `openarmx_jog_interlock::Channel`

| Symbol | Signature / Values | Description |
| --- | --- | --- |
| `Source` | `Idle`, `Web`, `Rviz`, `Other`, `Local`, `Unavailable` | Channel occupancy / lock result enum |
| Arm ctor | `Channel(rclcpp::Node&, const std::string& side, rclcpp::Publisher<Pose>::SharedPtr)` | Arbitrates Cartesian pose jogging and watches `target_pose`, `target_twist`, `target_wrench` |
| Gripper ctor | `Channel(rclcpp::Node&, const std::string& side, rclcpp::Publisher<Grip>::SharedPtr)` | Arbitrates gripper command topic and watches the publisher's topic |
| `activity()` | `Source activity() const` | Returns active competing `Source` (or `Source::Idle`) |
| `begin()` | `Source begin()` | Attempts to acquire local lock; returns `Source::Idle` on success, otherwise blocking source |
| `end()` | `void end()` | Releases local lock and clears `interrupted` latch |
| `publish(...)` | `bool publish(const Pose&)`, `bool publish(const Grip&)` | Publishes only when lock is held and not interrupted; returns `true` if sent |

### 2.2 Observed ROS 2 Topics

| Channel Mode | Direction | Topic | Message Type | QoS |
| --- | --- | --- | --- | --- |
| Arm (Pose) | Subscribe (observe) | `<pose_publisher_topic>` | `geometry_msgs/msg/PoseStamped` | `KeepLast(1)`, `BestEffort` |
| Arm (Pose) | Subscribe (observe) | `<side>_cartesian_controller/target_twist` | `geometry_msgs/msg/TwistStamped` | `KeepLast(1)`, `BestEffort` |
| Arm (Pose) | Subscribe (observe) | `<side>_cartesian_controller/target_wrench` | `geometry_msgs/msg/WrenchStamped` | `KeepLast(1)`, `BestEffort` |
| Gripper | Subscribe (observe) | `<gripper_publisher_topic>` | `std_msgs/msg/Float64MultiArray` | `KeepLast(1)`, `BestEffort` |

The library creates no standalone ROS 2 node, services, actions, or parameters; all observers attach to the caller's `rclcpp::Node`.

## 3. Build & Integration

- **Dependencies**: `rclcpp`, `geometry_msgs`, `std_msgs`, `tf2`.
- **Platform Requirement**: Relies on Linux abstract-namespace Unix sockets (`sys/socket.h`, `sys/un.h`).
- **Downstream Consumers**: Linked by `openarmx_cartesian_jog_panel` and `openarmx_gripper_panel` in `openarmx_tools`.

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
