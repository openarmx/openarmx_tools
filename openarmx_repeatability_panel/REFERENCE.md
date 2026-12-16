# openarmx_repeatability_panel — Technical Reference

[中文技术详解](REFERENCE_CN.md) | [Package Overview (EN)](README.md) | [功能包简介 (CN)](README_CN.md)

**Version**: `V6.1`

## 1. Architecture & Operating Mechanism

`openarmx_repeatability_panel` implements `openarmx_repeatability_panel::RepeatabilityPanel` inheriting from `rviz_common::Panel` (`ament_cmake`, C++17, Qt5, `yaml-cpp`, `urdf`, `tinyxml2`, license `CC-BY-NC-SA-4.0`).

- **Node & Threading**: Reuses RViz's ROS context and inherits `use_sim_time` (`use_global_arguments(false)`). A dedicated background `executor_thread_` spins `SingleThreadedExecutor` (`2 ms` sleep); `/joint_states` callbacks coalesce into the Qt thread at >=`25 ms` intervals; `robot_description`, `torque_guard_status`, and action callbacks marshal via `Qt::QueuedConnection`; `state_timer_` ticks at `100 ms`.
- **UI Interaction**: Clicking a pose tile in the wrapping icon-mode grid only selects it; motion is triggered explicitly by clicking **Move to Pose** (`move_button_`) and confirming. Dedicated buttons (`Rename`, `Update Pose`, `Delete`) and right-click context menus manage poses.

### 1.1 Trajectory Generation & Pre-Motion Validation

Every move dispatches a 2-point `FollowJointTrajectory` (`header.stamp = 0`, `goal_time_tolerance = 1.0 s`, J1–J7 only, zero boundary velocities and accelerations: start = measured `q` at `t = 0`, end = target `p` at `t = d`):

1. **URDF Limits (`robot_description`)**: Supports dual-arm and standalone single-arm URDFs. Requires all 7 joints of each present arm to define finite positive velocity limits and valid position limits (intersecting hard limits with `<safety_controller>` soft limits when present).
2. **State Freshness (`stateFresh`)**: Checks both wall-clock receipt age `<= state_timeout_s_` and ROS header age in `[-0.1, state_timeout_s_]`.
3. **Stationarity Check (`stateStationary`)**: Requires a sliding window spanning `>= 0.95 * settling_s_` with max per-joint excursion `<= 0.000872664626 rad` (`0.05°`) across J1–J7. Evaluated before capture, after capture modal dialog, before `runSequence`, before `sendPose`, and after single-pose confirmation.
4. **Quintic Peak Speed & Acceleration Check**: Rejects any goal where:
   $$d + 10^{-6} < \max\!\left(\frac{1.875\,|\Delta q|}{\min(v_{\text{lim}}, v_{\text{urdf}})},\;\sqrt{\frac{5.773502692\,|\Delta q|}{a_{\text{lim}}}}\right)$$
   Duration is never silently extended.
5. **In-Flight Watchdog & Settling**: Cancels the active goal if joint state becomes stale/invalid, URDF or action server drops out, or elapsed time exceeds `active_duration_s_ + 5.0 s`. After each sequence move succeeds, waits `settling_s_ * 1000 + 150 ms` before starting the next step.
6. **Torque-Guard Interlock & Cancel Safety**: Enforces per-arm `TorqueGuardStatus` blocking (`age > 0.5 s`, `!feedback_valid`, `state >= STOPPING && state != READY`, `instance_id`/`event_id` generation tracking across dialogs). Cancels only the panel's own `goal_handle_`. If a goal succeeds concurrently with a stop/guard trip, records CSV result as `"interrupted"` and aborts the sequence.

## 2. ROS 2 Interfaces

| Kind | Name | Type | QoS / Notes |
| --- | --- | --- | --- |
| Sub | `joint_states` | `sensor_msgs/msg/JointState` | `SensorDataQoS().keep_last(1)` |
| Sub | `robot_description` | `std_msgs/msg/String` | `KeepLast(1)`, `Reliable`, `TransientLocal` |
| Sub | `openarmx_{left,right}_hardware_params/torque_guard_status` | `openarmx_interfaces/msg/TorqueGuardStatus` | `KeepLast(1)`, `Reliable`, `TransientLocal` |
| Action Client | `left_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | Left arm J1–J7 |
| Action Client | `right_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | Right arm J1–J7 |

## 3. Persistent YAML, CSV & RViz Config Schemas

Files are stored under `<GenericConfigLocation>/openarmx/repeatability/` (`~/.config/openarmx/repeatability/`):

- **YAML (`repeatability_panel.yaml`, atomic `QSaveFile`)**:
  ```yaml
  version: 1
  velocity_limit: 1.0
  acceleration_limit: 1.0
  settling_s: 0.5
  repeat_count: 1
  default_duration_s: 5.0
  state_timeout_s: 1.0
  arms:
    left:
      poses:
        - name: pose_1
          positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
      steps:
        - type: move   # "move" or "wait"
          pose: pose_1
          duration_s: 5.0
    right:
      poses: []
      steps: []
  ```
- **CSV (`repeatability_panel_log.csv`, append-only)**:
  Header: `start_utc,end_utc,run_id,cycle,step,duration_s,arm,pose,result,target_rad,actual_rad,error_rad`
  - `result`: `"succeeded"` | `"canceled"` | `"interrupted"` | `"failed"`.
  - `target_rad`, `actual_rad`, `error_rad`: semicolon-separated 7-joint vectors (`actual_rad` and `error_rad` empty if final state invalid).
- **RViz Persistence Keys**: `selected_arm`, `default_duration_s`, `state_timeout_s`, `repeat_count`.
- **Installed RViz Preset**: `config/repeatability.rviz` (`world` fixed frame, `Grid`, `RobotModel`, `Displays`, `RepeatabilityPanel`).

## 4. Automated Tests

- `test_panel_plugin` (`test/test_panel_plugin.cpp`, `QT_QPA_PLATFORM=offscreen`, 120 s timeout): **17 GTest cases** (15 offline/mock-action tests + 2 opt-in integration tests gated by `OPENARMX_PANEL_FAKE_TEST=1` / `OPENARMX_PANEL_MOVEIT_TEST=1`, `ROS_DOMAIN_ID=230`).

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
