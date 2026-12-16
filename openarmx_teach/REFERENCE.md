# openarmx_teach — Technical Reference

[中文技术详解](REFERENCE_CN.md) | [Package Overview (EN)](README.md) | [功能包简介 (CN)](README_CN.md)

**Version**: `V6.1`

## 1. Architecture & Operating Mechanism

`openarmx_teach` (version `V6.1`, `ament_python`, license `CC-BY-NC-SA-4.0`) installs two Python console entry points declared in `setup.py`:
- `record_joint_states_always` → `openarmx_teach.record_joint_states_always:main`
- `play_joint_trajectory` → `openarmx_teach.play_joint_trajectory:main`

### 1.1 Recorder (`record_joint_states_always.py`)

- Spins node `record_joint_states_always` on a daemon `SingleThreadedExecutor` thread.
- Samples the latest `JointState` at `timer_period = 1.0 / max(rate, 1e-3)`. Joint ordering is locked to the first received `JointState.name`; subsequent samples map positions by name (defaulting missing joints to `0.0`).
- **Monotonic Active-Time Timestamping**: `time_from_start` is computed from real monotonic active-recording elapsed time (`_accumulated_time + (time.monotonic() - _segment_start)`). Pausing suspends the clock. The first sample is clamped to `>= timer_period`, and each subsequent sample is strictly increasing (`>= prev + 1e-4 s`).
- Uses `termios` cbreak mode for interactive single-key commands (`SPACE`/`p`, `c`, `w`, `q`).

### 1.2 Player (`play_joint_trajectory.py`)

- Spins node `play_joint_trajectory` on a daemon `MultiThreadedExecutor` thread and bridges ROS futures into Python `asyncio` via `_wait_for_rclpy_future`.
- **Single-Controller Mode (`--action <name>`)**: Uses the first `--arm-prefix`. Routes to `_GripperActionClient` (`GripperCommand`) if `'gripper'` appears in `--action`, otherwise `_TrajectoryActionClient` (`FollowJointTrajectory`). Note that `sync_feedback`/`sync_margin` are not applied in single-controller mode.
- **Multi-Controller / Multi-Robot Broadcast Mode (default)**:
  - For each deduplicated normalized prefix in `--arm-prefix`, registers `<tag>_left_arm`, `<tag>_right_arm` (`FollowJointTrajectory`), and `<tag>_left_gripper`, `<tag>_right_gripper`.
  - Auto-groups joints into `openarmx_left_joint1..7`, `openarmx_right_joint1..7`, sorted `openarmx_left_finger*`, and sorted `openarmx_right_finger*`.
  - Executes all matched controllers concurrently via `asyncio.gather(..., return_exceptions=True)`.
- **Gripper Transport, Compression & Feedback Sync**:
  - `--gripper-mode`: `action` uses `GripperCommand` (`max_effort = 50.0`); `topic` publishes `Float64MultiArray` to `<prefix>/{left,right}_gripper_controller/commands`; `auto` selects `action` when prefix is empty and `topic` when prefix is non-empty.
  - Averages all finger joint positions into a single scalar and compresses points by keeping samples where `|Δpos| > 1e-4` OR `Δt >= 0.2 s`.
  - Dispatches gripper steps against wall clock (`time.monotonic()`), or with `--sync-feedback` waits until `min(arm_feedback_times) + sync_margin >= target_time` (polling at `0.05 s`, falling back to wall clock if arm feedback stalls for `> 2.0 s`).
- **Safety Notes**: No torque-guard or stationarity interlock is built into the CLI; Action servers fail fast if unavailable within `5.0 s`.

## 2. ROS 2 Interfaces

### 2.1 `record_joint_states_always`

- **Subscription**: `<topic>` (`sensor_msgs/msg/JointState`, QoS depth `10`), resolving to `--topic` if set, else `/<arm-prefix>/joint_states`, else `/joint_states`.

### 2.2 `play_joint_trajectory`

| Kind | Name | Type | Notes |
| --- | --- | --- | --- |
| Action Client | `<prefix>/left_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | Left arm |
| Action Client | `<prefix>/right_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | Right arm |
| Action Client | `<prefix>/{left,right}_gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand` | Active when gripper mode resolves to `action` (`max_effort = 50.0`) |
| Publisher | `<prefix>/{left,right}_gripper_controller/commands` | `std_msgs/msg/Float64MultiArray` | QoS depth `10`; active when gripper mode resolves to `topic` |

## 3. Complete CLI Reference & YAML Schema

### 3.1 `record_joint_states_always` Flags

- `--topic <str>` (default `""`): explicit topic name (overrides `--arm-prefix`).
- `--arm-prefix <str>` (default `""`): namespace prefix (e.g., `robot1` → `/robot1/joint_states`).
- `--outfile <str>` (default `""` → `joint_states_stream_YYYYMMDD_HHMMSS.yaml`).
- `--rate <float>` (default `10.0` Hz).

### 3.2 `play_joint_trajectory` Flags

- `file` (positional): input YAML trajectory path.
- `--action <str>`: single Action name overriding auto-grouping.
- `--rate-scale <float>` (default `1.0`): divides `time_from_start` by `max(rate_scale, 1e-6)`.
- `--joints [name ...]`: explicit joint name filter.
- `--left-arm` / `--right-arm` / `--both-arms` / `--all-joints`: predefined joint group filters (default: all joints in YAML).
- `--sync-feedback` / `--sync-margin <float>` (default `0.0` s): synchronize gripper steps to arm feedback time.
- `--gripper-mode {auto,action,topic}` (default `auto`).
- `--arm-prefix <str> [<str> ...]` (default `['']`): one or more robot namespace prefixes.

### 3.3 YAML Trajectory Schema

```yaml
joint_names:
  - openarmx_left_joint1
  - openarmx_left_joint2
points:
  - positions: [0.0, 0.0]
    time_from_start: 0.1
```

## 4. Testing

No automated test files are currently defined in `openarmx_teach`.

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
