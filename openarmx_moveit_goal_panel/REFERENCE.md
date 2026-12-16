# openarmx_moveit_goal_panel — Technical Reference

[中文技术详解](REFERENCE_CN.md) | [Package Overview (EN)](README.md) | [功能包简介 (CN)](README_CN.md)

**Version**: `V6.1`

## 1. Architecture & Operating Mechanism

`openarmx_moveit_goal_panel` implements `openarmx_moveit_goal_panel::GoalPanel` inheriting from `rviz_common::Panel` (`ament_cmake`, C++17, Qt5, license `CC-BY-NC-SA-4.0`).

- **Node & Timers**: Internal `rclcpp::Node("openarmx_moveit_goal_panel")` spun by `SingleThreadedExecutor` on a `33 ms` (~30 Hz) `spin_timer_`. UI refresh runs every `100 ms`; inter-motion delay in random mode is a `600 ms` single-shot timer (`next_random_timer_`).
- **Dynamic SRDF & URDF Discovery**: Polls `move_group/get_parameters` every `2 s` (`3 s` request timeout) for `robot_description_semantic` and `robot_description`. Accepts `<group_state>` entries exclusively for `left_arm` and `right_arm`, validating exactly 7 finite joints matching `openarmx_{left,right}_joint1..7` with unique non-empty names. Extracts `<plugin>` tags from URDF to display `hardware_summary_`.

### 1.1 Planning, Execution & Random Serial Scheduling

- **MoveGroup Plan Request**: `plan_only = true`, `num_planning_attempts = 3`, `allowed_planning_time = 5.0 s`, joint constraint tolerance `±0.001 rad`, weight `1.0`, `start_state.is_diff = true`, velocity/acceleration scaling in `0.01..1.00` (default `0.10`).
- **ExecuteTrajectory**: Dispatches the planned trajectory directly to `execute_trajectory`.
- **Per-Arm Random Mode**: Left and right arms maintain independent active flags and target lists (`⚙` modal), gated by `QMessageBox::warning` confirmation. When both arms run, execution alternates `left_arm ↔ right_arm` over the shared MoveIt channel with `600 ms` pause between motions and avoids immediately repeating the same target on the same arm when `> 1` target is selected. Stopping or failing on one arm affects only that arm's random loop.
- **Start-Tolerance Runtime Editor**: Reads/writes `trajectory_execution.allowed_start_tolerance` (`0.01°–5.00°`, default `0.02 rad`, no zero option) on `moveit_simple_controller_manager` and verifies readback within `1e-9 rad`. Disabled while busy, random active, or parameter request pending.

### 1.2 Global Stop & Torque-Guard Interlock

- **Global Stop Button**: Disables both random loops, cancels `move_handle_` if planning, cancels `execute_handle_`, and publishes `"stop"` on `trajectory_execution_event` (re-published every `100 ms` while `stop_requested_ && execute_handle_`). Waits for terminal action results before allowing new commands.
- **Torque Guard (`processGuard` / `guardBlocksMotion` / `enforceGuard`)**:
  - Blocks arm motion whenever `guard_seen && guard_enabled && (guard_blocked || age > 0.5 s)`, where `guard_blocked = !feedback_valid || (state >= STOPPING && state != READY)`.
  - Tracks `instance_id` and `event_id` changes (including late-join `event_id != 0`), incrementing `guard_generation_[arm]` so missed intermediate trips or trips occurring while a confirmation dialog is open immediately invalidate approval.
  - Checked in `requestTarget`, plan/execute goal & result callbacks, and every `33 ms` refresh tick. Never auto-resumes when status returns to `READY`.

## 2. ROS 2 Interfaces

| Kind | Name | Type | QoS / Notes |
| --- | --- | --- | --- |
| Sub | `openarmx_{left,right}_hardware_params/torque_guard_status` | `openarmx_interfaces/msg/TorqueGuardStatus` | `KeepLast(1)`, `Reliable`, `TransientLocal` |
| Pub | `trajectory_execution_event` | `std_msgs/msg/String` | `KeepLast(1)`, `Reliable`; publishes `"stop"` |
| Service Client | `move_group/get_parameters` | `rcl_interfaces/srv/GetParameters` | Reads `robot_description_semantic`, `robot_description` |
| Service Client | `moveit_simple_controller_manager/get_parameters` | `rcl_interfaces/srv/GetParameters` | Reads `trajectory_execution.allowed_start_tolerance` |
| Service Client | `moveit_simple_controller_manager/set_parameters_atomically` | `rcl_interfaces/srv/SetParametersAtomically` | Writes `trajectory_execution.allowed_start_tolerance` |
| Action Client | `move_action` | `moveit_msgs/action/MoveGroup` | `plan_only = true` |
| Action Client | `execute_trajectory` | `moveit_msgs/action/ExecuteTrajectory` | Trajectory execution |

**RViz Persistence Keys**: `VelocityScale`, `AccelerationScale`, `LeftRandomTargets`, `RightRandomTargets` (migrates legacy `RandomTargets`). `start_tolerance` is intentionally not persisted.

## 3. Automated & Smoke Tests

- `srdf_goal_contract` (`test/test_srdf_goal_contract.py`): Pytest verifying `openarmx_bimanual.srdf` 7-DOF `left_arm` and `right_arm` state contracts.
- `test_goal_panel` (`test/test_goal_panel.cpp`, `QT_QPA_PLATFORM=offscreen`, `ROS_DOMAIN_ID=229`, `ROS_LOCALHOST_ONLY=1`): **19 GTest cases**.
- Manual smoke helpers (built under `BUILD_TESTING`, not installed): `fake_moveit_smoke`, `guarded_moveit_smoke`, and `test/run_guarded_moveit_smoke.py` (`OPENARMX_GUARD_TESTING=1`, `ROS_DOMAIN_ID=231`).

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
