# openarmx_cartesian_trajectory

[中文版](README_CN.md) | [Technical Reference (EN)](REFERENCE.md) | [技术详解 (CN)](REFERENCE_CN.md)

**Version**: `V6.1`

## Package Suite Overview

`openarmx_cartesian_trajectory` is the unified Cartesian waypoint and trajectory execution suite for OpenArmX. It comprises three complementary ROS 2 packages covering RViz2 interactive waypoint authoring, offline constrained-CLIK Action adaptation, and lightweight in-controller Action wrapping:

| Package | Role | Key Architecture |
| --- | --- | --- |
| `openarmx_cartesian_trajectory_panel` | RViz2 Waypoint Library Panel | Single-arm & dual-arm synchronized waypoint editor, JSON v2 persistence, MoveIt preview execution, and direct `FollowCartesianTrajectory` execution |
| `openarmx_cartesian_trajectory_adapter` | Standalone Action Adapter | `FollowCartesianTrajectory` server solving offline Constrained CLIK (KDL or Pinocchio) and forwarding `FollowJointTrajectory` to CSP/MIT JTC |
| `openarmx_cartesian_trajectory_action` | In-Controller Action Wrapper | Lightweight `FollowCartesianTrajectory` server validating segment speeds and forwarding `cartesian_reference` to an active CTC controller |

## Key Capabilities

- **RViz2 Waypoint Panel (`openarmx_cartesian_trajectory_panel`)**:
  - Supports `left`, `right` (10-column table), and `dual` synchronized bimanual (18-column table with concurrent dual-arm CTC dispatch) modes.
  - Auto-discovers `openarmx_<side>_link7` and all TF descendants every 1 second; supports both MoveIt planned preview execution (single-arm) and direct CTC execution (single-arm & dual-arm).
  - Atomically persists up to 1,000 trajectories (`trajectory_library.json` v2) and speed defaults (`settings.json`) under `~/.config/openarmx/cartesian_trajectory_panel/` with import/export support.
- **Standalone Constrained-CLIK Adapter (`openarmx_cartesian_trajectory_adapter`)**:
  - Operates purely at the ROS 2 Action layer without claiming `ros2_control` interfaces, enabling independent left/right Cartesian execution on CSP or MIT JTC.
  - Supports pluggable `kdl` / `pinocchio` kinematics backends, SVD singularity damping, active-set joint-limit locking, unbiased exact-boundary convergence, joint velocity timing stretch, and dynamic `strict` / `best_effort` validation.
- **In-Controller CTC Action Wrapper (`openarmx_cartesian_trajectory_action`)**:
  - Validates frames, quaternions, and `1.5×` peak segment speed limits under dynamic `strict` / `best_effort` policies before forwarding to `<controller_name>/cartesian_reference`.
  - Streams 20 Hz TF execution feedback (`executing` / `settling`), relays CTC `validation_event` diagnostics, and sends a 1-point current-pose hold command on cancel, timeout, or TF loss.

## Quick Start

### 1. Build All Three Packages

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select \
  openarmx_cartesian_trajectory_action \
  openarmx_cartesian_trajectory_adapter \
  openarmx_cartesian_trajectory_panel \
  --parallel-workers 2
source install/setup.bash
```

### 2. Launch the Standalone Adapter (`openarmx_cartesian_trajectory_adapter`)

```bash
ros2 launch openarmx_cartesian_trajectory_adapter cartesian_trajectory_node.launch.py \
  arm_selection:=both \
  ik_backend:=kdl \
  validation_mode:=strict
```

### 3. Or Run the In-Controller Action Wrapper (`openarmx_cartesian_trajectory_action`)

```bash
ros2 run openarmx_cartesian_trajectory_action cartesian_trajectory_action_node \
  --ros-args \
  -p arm:=left \
  -p controller_name:=left_cartesian_trajectory_controller \
  -p action_name:=left_cartesian_trajectory_controller/follow_cartesian_trajectory \
  -p validation_mode:=strict
```

### 4. Load the RViz2 Panel (`openarmx_cartesian_trajectory_panel`)

1. Launch RViz2 with your OpenArmX bringup or MoveIt stack running.
2. Select **Panels → Add New Panel**.
3. Choose **`openarmx_cartesian_trajectory_panel/CartesianTrajectoryPanel`** and click **OK**.
4. Select `left`, `right`, or `dual` mode, record or edit waypoints, and execute via MoveIt preview (single-arm) or Direct CTC.

## Key Parameters & Limits Summary

| Component | Setting / Parameter | Default | Description |
| --- | --- | --- | --- |
| Panel | Default Linear / Angular Speed | `50.0 mm/s` / `10.0 deg/s` | Speed scale `0.1–5.0×`; effective caps `<= 100 mm/s`, `<= 0.5 rad/s` |
| Panel | Planned Start Drift Guard | `< 0.02 rad` | Checked against fresh `joint_states` (`< 1.0 s`) before MoveIt execution |
| Adapter | `ik_backend` / `execution_backend` | `"kdl"` / `"csp"` | `kdl\|pinocchio` solver; `csp\|mit` diagnostics tag |
| Adapter | `max_cartesian_speed` / `max_angular_speed` / `max_joint_speed` | `0.1 m/s` / `0.5 rad/s` / `1.5 rad/s` | Linear, angular, and per-joint speed limits (`resample_dt = 0.02 s`) |
| Adapter & Action | `validation_mode` | `"strict"` | `"strict"` or `"best_effort"` (dynamically reconfigurable) |
| Action Wrapper | `command_max_cartesian_speed` / `command_max_angular_speed` | `0.1 m/s` / `0.5 rad/s` | Segment peak speed caps (`1.5×` factor); arrival tol `3 mm` / `0.03 rad` |

For complete Constrained CLIK formulations, all ROS 2 interfaces, parameter tables, error codes, JSON v2 storage schemas, and automated GTest suites, see [REFERENCE.md](REFERENCE.md).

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
