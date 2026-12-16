# openarmx_cartesian_trajectory — Technical Reference

[中文技术详解](REFERENCE_CN.md) | [Suite Overview (EN)](README.md) | [套件简介 (CN)](README_CN.md)

**Version**: `V6.1`

This document provides the unified technical reference for all three ROS 2 packages in `openarmx_cartesian_trajectory`:
1. [`openarmx_cartesian_trajectory_panel`](#1-openarmx_cartesian_trajectory_panel)
2. [`openarmx_cartesian_trajectory_adapter`](#2-openarmx_cartesian_trajectory_adapter)
3. [`openarmx_cartesian_trajectory_action`](#3-openarmx_cartesian_trajectory_action)

---

## 1. `openarmx_cartesian_trajectory_panel`

### 1.1 Architecture & Execution Flows

- **Metadata**: Version `V6.1`, `ament_cmake`, license `CC-BY-NC-SA-4.0`. RViz2 plugin (`plugins/plugin_description.xml`): `openarmx_cartesian_trajectory_panel/CartesianTrajectoryPanel` (`openarmx_cartesian_trajectory_panel::CartesianTrajectoryPanel`, base `rviz_common::Panel`).
- **Node & TF**: Owns `rclcpp::Node("openarmx_cartesian_trajectory_panel")` spun by a `30 ms` Qt timer with a threaded `tf2_ros::TransformListener`.
- **Modes**:
  - `"left"` / `"right"`: 10-column waypoint table.
  - `"dual"`: 18-column synchronized bimanual table supporting simultaneous left+right TF capture and optional per-arm disabled cells.
- **TF Discovery**: Base frame offers `openarmx_body_link0` and `world` (non-editable). Tool frame refreshes every `1 s` by scanning `tf_buffer_` for `openarmx_<side>_link7` and all TF descendants (always retaining `openarmx_<side>_link7_pico`).

#### Path A — MoveIt Preview & Planned Execution (Single-Arm Only)

Disabled in `dual` mode:
1. **Generate Preview**: Verifies fresh `joint_states` (`< 1.0 s`), current TF pose, and effective speed limits (`<= 100.0 mm/s`, `<= 0.5 rad/s ≈ 28.65 deg/s`). Calls `compute_cartesian_path` (`10 s` timeout, `group_name = "<arm>_arm"`, `max_step = 0.005`, `jump_threshold = 0.0`, `avoid_collisions = true`, velocity/acceleration scaling `min(1.0, speed_scale)`).
2. **Display**: Requires `SUCCESS`, `fraction >= 0.999`, and `>= 2` points; publishes `DisplayTrajectory` (`model_id = "openarmx"`) to `display_planned_path`.
3. **Execute Planned Trajectory**: Re-verifies `joint_states` freshness (`< 1.0 s`) and `< 0.02 rad` drift across all start joints, requires user confirmation, and dispatches the exact planned `JointTrajectory` to `<side>_joint_trajectory_controller/follow_joint_trajectory`. Any edit to points, frames, arm, or speed scale invalidates the preview.

#### Path B — Direct CTC Execution (Single-Arm & Dual-Arm)

1. Reads live TF `base -> tool`, checks table speeds (`1–500 mm/s`, `0.1–180 deg/s`), global scale (`0.1–5.0×`), and effective caps (`100.0 mm/s`, `0.5 rad/s ≈ 28.65 deg/s`).
2. Computes cumulative `time_from_start` per segment via `max(1.5 * dist_mm / eff_lin, 1.5 * ang_deg / eff_ang, 0.01)`.
3. After dialog confirmation, sends `FollowCartesianTrajectory` goal(s) to `{left,right}_joint_trajectory_controller/follow_cartesian_trajectory` (dispatched concurrently in `dual` mode).

### 1.2 ROS 2 Interfaces (Relative / Namespace-Aware)

| Kind | Name | Type | QoS / Notes |
| --- | --- | --- | --- |
| Action Client | `{left,right}_joint_trajectory_controller/follow_cartesian_trajectory` | `openarmx_interfaces/action/FollowCartesianTrajectory` | Direct CTC execution (single or concurrent dual) |
| Action Client | `{left,right}_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | Planned MoveIt trajectory execution |
| Service Client | `compute_cartesian_path` | `moveit_msgs/srv/GetCartesianPath` | `10 s` timeout |
| Pub | `display_planned_path` | `moveit_msgs/msg/DisplayTrajectory` | `QoS(1).transient_local()` |
| Sub | `joint_states` | `sensor_msgs/msg/JointState` | `QoS(10)` |

### 1.3 Persistent Storage, RViz Config & Tests

Saved atomically via `QSaveFile` under `~/.config/openarmx/cartesian_trajectory_panel/`:
- **`settings.json`**: `format = "openarmx_cartesian_trajectory_panel_settings"`, `version = 1`; `default_linear_speed_mm_s` (`50.0`), `default_angular_speed_deg_s` (`10.0`), `speed_scale` (`1.0`).
- **`trajectory_library.json`**: `format = "openarmx_cartesian_trajectory_library"`, writes `version = 2` (reads v1 & v2); up to 1,000 trajectories / 10,000 points each; fields `name`, `mode`, `arm`, `base_frame`, `tool_frame`, `{left,right}_{base,tool}_frame`, `points[]`, and `left_points[]`/`right_points[]`; point fields `name`, `enabled`, `position_m`, `orientation_quaternion_xyzw`, `linear_speed_mm_s`, `angular_speed_deg_s`. Supports conflict-aware JSON import and single/all export.
- **RViz Persistence Keys**: `mode`, `arm`, `base_frame`, `{left,right}_base_frame`, `{left,right}_tool_frame`, `tool_frame`, `trajectory`.
- **Unit/E2E Test**: `test_cartesian_trajectory_panel_e2e` (`QT_QPA_PLATFORM=offscreen`, 90 s timeout, 2 GTest cases covering single-arm and dual-arm workflows; supports `OPENARMX_CTC_E2E_LIVE`).

---

## 2. `openarmx_cartesian_trajectory_adapter`

### 2.1 Architecture & Constrained CLIK Algorithm

- **Metadata**: Version `V6.1`, `ament_cmake`, license `Apache-2.0`. Executable: `cartesian_trajectory_node` (default node name `openarmx_cartesian_trajectory_node`). Launch: `launch/cartesian_trajectory_node.launch.py` (`arm_selection` in `left|right|both`).
- **URDF & Kinematics**: Loads URDF from `robot_description` parameter or latched topic (`TransientLocal`) and dynamically re-initializes if `goal.base_frame` or `goal.tool_frame` changes. Enforces **exactly 7** movable joints in the chain and caps velocity limits at `min(urdf_vel, max_joint_speed_)`.
  - `kdl` → `kinematics_interface_kdl/KinematicsInterfaceKDL` (root-frame Jacobian; rotates `pose_delta` by `actual_base_transform.linear()`).
  - `pinocchio` → `kinematics_interface_pinocchio/KinematicsInterfacePinocchio` + internal `pinocchio::Model` `nq`/`nv` index map (local-frame Jacobian; rotates `pose_delta` by `actual.linear().transpose()`).
- **Interpolation & Constrained CLIK (`constrained_clik.hpp`)**:
  1. Requires fresh `joint_states` (`< 1.0 s`) for all 7 joints; rejects mixed timed/untimed goals. Untimed segments receive `dt = max(1.5 * lin / max_cartesian_speed_, 1.5 * ang / max_angular_speed_, 0.02)`; timed segments check average speed against `1.05 * max_cartesian_speed_` and `1.05 * max_angular_speed_`.
  2. Subdivides each segment by `max(1, ceil(dt / resample_dt_), ceil(lin / 0.005), ceil(ang / 0.02))` (linear translation + SLERP rotation).
  3. Runs `solve_constrained_clik_step` per sample: up to `100` iterations (`pos_tol = 1e-4 m`, `rot_tol = 1e-3 rad`; acceptance `2e-3 m` / `2e-2 rad`; `max_iter_step = 0.25 rad`), SVD adaptive singularity damping (`damping = 0.01`, `singularity_damping = 0.03`, `threshold = 0.03`), active-set joint-limit locking, and nullspace limit-avoidance/centering (`nullspace_gain = 0.5`, `centering_gain = 0.05`, `max_nullspace_step = 0.08`) enabled only when `free_dof > 6` and faded linearly to `0` across iterations `50–75` for unbiased exact-limit convergence.
  4. `strict` rejects on the first failing waypoint (`error_code = 2`); `best_effort` truncates to the last valid waypoint prefix (unless waypoint 1 fails), executes the prefix, then completes with `error_code = 2` and failure detail.
  5. Post-pass `enforce_joint_velocity_timing` stretches `dt` and shifts subsequent timestamps whenever `|dq_i| / vel_limit_i > dt`.
  6. Forwards a position-only `JointTrajectory` to `<joint_trajectory_controller_name>/follow_joint_trajectory` and relays FK-computed Cartesian feedback.

### 2.2 ROS 2 Interfaces & Complete Parameter Table (15 Parameters)

| Kind | Name | Type | QoS / Notes |
| --- | --- | --- | --- |
| Action Server | `<action_name>` | `openarmx_interfaces/action/FollowCartesianTrajectory` | Default `<arm>_joint_trajectory_controller/follow_cartesian_trajectory` |
| Action Client | `<joint_trajectory_controller_name>/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | Downstream CSP/MIT JTC |
| Sub | `<joint_state_topic>` | `sensor_msgs/msg/JointState` | `QoS(10)`, default `joint_states` |
| Sub | `robot_description` | `std_msgs/msg/String` | `QoS(1).transient_local().reliable()` |

| Parameter | Type | Default | Reconfigurable | Description |
| --- | --- | --- | --- | --- |
| `arm` | `string` | `"left"` | No | Arm side (`left` / `right`) |
| `ik_backend` | `string` | `"kdl"` | No | `kdl` or `pinocchio` |
| `execution_backend` | `string` | `"csp"` | No | `csp` or `mit` diagnostics tag |
| `joint_trajectory_controller_name` | `string` | `""` (`<arm>_joint_trajectory_controller`) | No | Downstream JTC name |
| `base_frame` | `string` | `"openarmx_body_link0"` | No | Default root frame |
| `tool_frame` | `string` | `""` (`openarmx_<arm>_link7_pico`) | No | Default tip frame |
| `joint_state_topic` | `string` | `"joint_states"` | No | Input joint state topic |
| `max_cartesian_speed` | `double` | `0.1` (`m/s`) | No | Linear speed limit |
| `max_angular_speed` | `double` | `0.5` (`rad/s`) | No | Angular speed limit |
| `max_joint_speed` | `double` | `1.5` (`rad/s`) | No | Per-joint velocity cap |
| `resample_dt` | `double` | `0.02` (`s`) | No | Subdivision step period |
| `validation_mode` | `string` | `"strict"` | **Yes** | `"strict"` or `"best_effort"` |
| `alpha` | `double` | `0.01` | No | Plugin damping parameter |
| `robot_description` | `string` | `""` | No | Optional inline URDF XML |
| `action_name` | `string` | `""` | No | Action server name |

### 2.3 Error Codes & Unit Tests

- **Error Codes**: `0` success, `1` frame/kinematics init failure, `2` IK/speed/partial failure, `3` downstream offline, `4` downstream rejected, `5` downstream error, `6` canceled, `7` preempted.
- **Unit Test**: `test_constrained_clik` (6 GTest cases validating Pinocchio + OpenArmX URDF trajectories, exact boundary poses, unreachable targets, and `enforce_joint_velocity_timing`).

---

## 3. `openarmx_cartesian_trajectory_action`

### 3.1 Architecture & Validation Protocol

- **Metadata**: Version `V6.1`, `ament_cmake`, license `CC-BY-NC-SA-4.0`. Executable: `cartesian_trajectory_action_node` (node name `openarmx_cartesian_trajectory_action`).
- **Validation**: Verifies optional `arm`/`base_frame`/`tool_frame`/`frame_id`, non-empty points, `transforms.size() == 1`, and finite non-zero quaternions. For timed trajectories, reads current TF `base_frame -> tool_frame` (`50 ms` timeout), enforces strictly increasing timestamps, and runs `segment_within_speed_limits(dist, angle, dt, max_lin, max_ang)` with `peak_speed_ratio = 1.5` (`tol = 1e-9`):
  - `strict`: rejects upfront if any segment exceeds limits.
  - `best_effort`: rejects upfront only on index `0` failure; otherwise forwards to CTC to execute the valid prefix and report `PARTIAL|...` or `REJECTED|...` on `<controller_name>/validation_event`.
- **Execution & Hold Safety**: Preempts active goal (`error_code = 7`), publishes `goal.trajectory` to `<controller_name>/cartesian_reference`, monitors TF at `20 Hz` (`50 ms`), publishes `"executing"` / `"settling"` feedback, and completes after 3 consecutive in-tolerance ticks (`error_code = 0`, or `2` if `PARTIAL`). On cancel (`6`), TF loss (`3`), or timeout (`9`), publishes a 1-point hold pose at current TF (skipped when terminated by `validation_event`).

### 3.2 ROS 2 Interfaces & Complete Parameter Table (11 Parameters)

| Kind | Name | Type | QoS / Notes |
| --- | --- | --- | --- |
| Action Server | `<action_name>` | `openarmx_interfaces/action/FollowCartesianTrajectory` | Default `<arm>_joint_trajectory_controller/follow_cartesian_trajectory` |
| Pub | `<controller_name>/cartesian_reference` | `trajectory_msgs/msg/MultiDOFJointTrajectory` | `QoS(1).reliable()` |
| Sub | `<controller_name>/validation_event` | `std_msgs/msg/String` | `SystemDefaultsQoS()` |
| Sub | `<controller_name>/controller_state` | `control_msgs/msg/JointTrajectoryControllerState` | `QoS(5)` |
| TF | `base_frame -> tool_frame` | `tf2_ros::TransformListener` | Default `openarmx_body_link0 -> openarmx_<arm>_link7_pico` |

| Parameter | Type | Default | Reconfigurable | Description |
| --- | --- | --- | --- | --- |
| `arm` | `string` | `"left"` | No | Arm side |
| `base_frame` | `string` | `"openarmx_body_link0"` | No | Base TF frame |
| `tool_frame` | `string` | `"openarmx_" + arm + "_link7_pico"` | No | Tool TF frame |
| `controller_name` | `string` | `arm + "_joint_trajectory_controller"` | No | Downstream CTC prefix |
| `action_name` | `string` | `arm + "_joint_trajectory_controller/follow_cartesian_trajectory"` | No | Action server name |
| `position_tolerance` | `double` | `0.003` (`m`) | No | Arrival position tolerance |
| `orientation_tolerance` | `double` | `0.03` (`rad`) | No | Arrival orientation tolerance |
| `execution_timeout_s` | `double` | `30.0` (`s`) | No | Execution watchdog timeout |
| `command_max_cartesian_speed` | `double` | `0.1` (`m/s`) | No | Must be finite `> 0` |
| `command_max_angular_speed` | `double` | `0.5` (`rad/s`) | No | Must be finite `> 0` |
| `validation_mode` | `string` | `"strict"` | **Yes** | `"strict"` or `"best_effort"` |

### 3.3 Error Codes & Unit Tests

- **Error Codes**: `0` success, `2` validation rejected / partial execution, `3` TF lost past timeout, `6` canceled, `7` preempted, `9` execution timeout.
- **Unit Test**: `test_cartesian_speed_limit` (4 GTest cases validating `segment_within_speed_limits`).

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
