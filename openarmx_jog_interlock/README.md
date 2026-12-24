# openarmx_jog_interlock

[中文版](README_CN.md) | [Technical Reference (EN)](REFERENCE.md) | [技术详解 (CN)](REFERENCE_CN.md)

**Version**: `V6.1`

## Package Overview

`openarmx_jog_interlock` is a shared C++17 static library (`ament_cmake`) providing **multi-client command ownership arbitration** and **shared 6-DOF Cartesian jog kinematics** for OpenArmX interactive jogging clients (such as `openarmx_cartesian_jog_panel` and `openarmx_gripper_panel`). It is not a standalone ROS 2 node; downstream RViz2 panels and external GUI workers link against it to prevent conflicting concurrent commands to the same arm or gripper.

## Key Capabilities

- **Local Atomic Ownership Lock**: Uses a Linux abstract-namespace Unix domain socket (`AF_UNIX`) keyed by `ROS_DOMAIN_ID` and target channel to arbitrate first-writer ownership on the host before DDS delivers the first sample; locks automatically release when the owning process exits or closes the session.
- **Cross-Node Command Activity Detection**: Passively observes target command topics (`target_pose`, `target_twist`, `target_wrench`, or gripper `commands`) via RMW publisher GID comparison and lazy node-name resolution, classifying competing senders as `Rviz`, `Web`, or `Other`.
- **Latched Preemption Protection**: Once a competing sender is detected during an active jog session, publication is immediately inhibited and remains latched until the local client explicitly calls `end()` (e.g., releasing the jog button), preventing abrupt jumps when the other source goes quiet.
- **Four-in-One Mux Echo Filtering**: Maintains a 32-entry ring buffer of recently published `PoseStamped` messages to filter out single-frame pose republishes emitted by `<side>_controller_mux` during controller switching.
- **Shared 6-DOF Cartesian Jog Math**: Provides header-only velocity unit conversions, clamped tick integration (`1–50 ms`), and simultaneous XYZ/RPY incremental `tf2::Transform` updates in both base frame and tool frame modes.

## Quick Start

### 1. Build

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select openarmx_jog_interlock --parallel-workers 2
source install/setup.bash
```

### 2. Link in a Downstream Package

In `package.xml`:

```xml
<depend>openarmx_jog_interlock</depend>
```

In `CMakeLists.txt`:

```cmake
find_package(openarmx_jog_interlock REQUIRED)
ament_target_dependencies(<your_target> openarmx_jog_interlock)
```

Include the headers in C++:

```cpp
#include <openarmx_jog_interlock/channel.hpp>
#include <openarmx_jog_interlock/cartesian_jog.hpp>
```

## Key Interface Summary

| Item | Value |
| --- | --- |
| Library Target | `openarmx_jog_interlock` (C++17 static library, PIC enabled) |
| Public Headers | `openarmx_jog_interlock/channel.hpp`, `openarmx_jog_interlock/cartesian_jog.hpp` |
| Core Types | `openarmx_jog_interlock::Channel`, `openarmx_jog_interlock::Source`, `openarmx_jog_interlock::cartesian::Axes` |
| Monitored Arm Topics | `<pose_topic>`, `<side>_cartesian_controller/target_twist`, `<side>_cartesian_controller/target_wrench` |
| Monitored Gripper Topic | `<gripper_commands_topic>` (`std_msgs/msg/Float64MultiArray`) |
| Activity Hold Window | `300 ms` |

For detailed architecture, locking semantics, sender classification, and API reference, see [REFERENCE.md](REFERENCE.md).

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
