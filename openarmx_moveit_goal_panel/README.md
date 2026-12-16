# openarmx_moveit_goal_panel

[中文版](README_CN.md) | [Technical Reference (EN)](REFERENCE.md) | [技术详解 (CN)](REFERENCE_CN.md)

**Version**: `V6.1`

## Package Overview

`openarmx_moveit_goal_panel` is an RViz2 plugin (`openarmx_moveit_goal_panel/GoalPanel`) for MoveIt 2 named-goal planning and execution, runtime start-tolerance tuning, and per-arm independent random serial testing on OpenArmX. It dynamically reads SRDF group states from `move_group` and enforces per-arm `TorqueGuardStatus` safety interlocks throughout planning, confirmation, and execution.

## Key Capabilities

- **Dynamic SRDF Named-Goal Loading**: Automatically fetches `robot_description_semantic` and `robot_description` from `move_group`, exposing validated 7-DOF `<group_state>` goals for `left_arm` and `right_arm`.
- **Two-Stage Plan-Then-Execute**: Plans via `move_action` (`plan_only = true`) with configurable velocity and acceleration scaling (`0.01–1.00`, default `0.10`), then executes via `execute_trajectory`.
- **Independent Left/Right Random Serial Testing**: Separate Start/Stop controls and target subset selectors (`⚙`) per arm; alternates left and right over the shared MoveIt channel with a 600 ms inter-motion pause and confirmation warning before start.
- **Runtime Start-Tolerance Editor**: Reads and atomically updates `trajectory_execution.allowed_start_tolerance` (`0.01°–5.00°`, default `0.02 rad ≈ 1.146°`) on `/moveit_simple_controller_manager` with readback verification.
- **Global Stop & Torque-Guard Interlock**: Red emergency stop button cancels active planning/execution and publishes `"stop"` on `trajectory_execution_event`; per-arm torque-guard trips immediately block or cancel motions and never auto-resume upon recovery.

## Quick Start

### 1. Build

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select openarmx_moveit_goal_panel --parallel-workers 2
source install/setup.bash
```

### 2. Prerequisites

Launch `openarmx_bimanual_moveit_config` (simulation or real hardware) so that `move_group`, `move_action`, `execute_trajectory`, and `moveit_simple_controller_manager` are online.

### 3. Load in RViz2

1. Open RViz2.
2. Select **Panels → Add New Panel**.
3. Choose **`openarmx_moveit_goal_panel/GoalPanel`** and click **OK**.
4. Wait for SRDF named goals to populate, verify velocity/acceleration scaling, and trigger single goals or random serial tests.

## Key Controls & Defaults

| Control / Setting | Range / Options | Default | Persisted in `.rviz` |
| --- | --- | --- | --- |
| Velocity Scale | `0.01–1.00` | `0.10` | Yes (`VelocityScale`) |
| Acceleration Scale | `0.01–1.00` | `0.10` | Yes (`AccelerationScale`) |
| Start Tolerance | `0.01°–5.00°` | `0.02 rad` (`≈ 1.146°`) | No (live runtime parameter) |
| Random Target Subsets | Per-arm multi-select (`⚙`) | All loaded SRDF goals | Yes (`LeftRandomTargets`, `RightRandomTargets`) |

For exact MoveIt action parameters, torque-guard generation tracking, ROS 2 interfaces, and the 20-test automated suite (19 GTests + 1 pytest), see [REFERENCE.md](REFERENCE.md).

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
