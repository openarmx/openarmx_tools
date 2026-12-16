# openarmx_gripper_panel

[中文版](README_CN.md) | [Technical Reference (EN)](REFERENCE.md) | [技术详解 (CN)](REFERENCE_CN.md)

**Version**: `V6.1`

## Package Overview

`openarmx_gripper_panel` is an RViz2 plugin (`openarmx_gripper_panel/GripperPanel`) for operating the OpenArmX left, right, or synchronized bimanual grippers (`0–44 mm`). It automatically detects the available backend per side, preferring `GripperCommand` actions and seamlessly falling back to `Float64MultiArray` command topics when action servers are not running.

## Key Capabilities

- The updated Web GUI and this panel can run on the same host. Selecting a preset or moving the slider leaves both grippers free. If either requested gripper is busy when you click Apply, the panel reports the conflict and sends no commands.
- **Flexible Target Selection**: Control `Left Gripper`, `Right Gripper`, or `Both Grippers (Synchronized)` (default), with selection persisted across RViz sessions.
- **Automatic Dual-Backend Detection**: Independently probes each side at 2 Hz — prefers `control_msgs/action/GripperCommand`, and automatically falls back to `std_msgs/msg/Float64MultiArray` command topics if a subscriber is present.
- **Explicit Preselect-Then-Apply Workflow**: Quick preset buttons (`Close 0mm`, `Half 22mm`, `Open 44mm`) and the slider preselect the target opening; commands are dispatched only when clicking **Apply**.
- **In-Flight & Timeout Protection**: Locks the Apply button while an action goal is executing and recovers automatically with a warning if no result returns within 8 seconds.

## Quick Start

### 1. Build

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to openarmx_gripper_panel --parallel-workers 2
source install/setup.bash
```

### 2. Prerequisites

Start the OpenArmX bringup or MoveIt stack so that `{left,right}_gripper_controller` (Action or Topic interface) or `{left,right}_gripper_forward_position_controller` is active.

### 3. Load in RViz2

1. Launch RViz2.
2. Select **Panels → Add New Panel**.
3. Choose **`openarmx_gripper_panel/GripperPanel`** and click **OK**.
4. Verify the status banner shows connected backends, select target and opening width, then click **Apply**.

## Key Controls & Defaults

| Control / Setting | Range / Options | Default | Description |
| --- | --- | --- | --- |
| Gripper Selection | `Left` / `Right` / `Both (Sync)` | `Both (Sync)` | Target gripper(s); persisted in `.rviz` as `gripper_selection` |
| Opening Slider | `0–44 mm` (`0.000–0.044 m`) | `0 mm` | Target finger opening width |
| Quick Presets | `0 mm` / `22 mm` / `44 mm` | — | Preselects slider value only; does not transmit immediately |
| Apply Button | Action / Topic dispatch | — | Sends target command (Action `max_effort = 10.0`) |

For exact Action/Topic names, backend priority rules, and timeout state handling, see [REFERENCE.md](REFERENCE.md).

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
