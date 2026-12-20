# openarmx_cartesian_jog_panel — Technical Reference

[中文技术详解](REFERENCE_CN.md) | [Package Overview (EN)](README.md) | [功能包简介 (CN)](README_CN.md)

**Version**: `V6.1`

## 1. Architecture & Operating Mechanism

`openarmx_cartesian_jog_panel` implements `openarmx_cartesian_jog_panel::CartesianJogPanel` inheriting from `rviz_common::Panel` (`ament_cmake`, license `CC-BY-NC-SA-4.0`).

### 1.1 Dual-Node Threading Model

To keep high-frequency target streaming isolated from Qt UI redraws:

1. **UI / Discovery Node (`openarmx_cartesian_jog_panel_node`)**: Spun on the Qt UI thread by a 20 ms `QTimer`. Polls `controller_manager/list_controllers` every 300 ms and inspects the ROS graph to classify each arm into `BackendState`:
   - `Active`: `<side>_cartesian_controller` is active.
   - `StandbyMux`: `<side>_cartesian_controller` is inactive while `<side>_controller_mux` is online (4-in-1 unified mode). Transitions between `StandbyMux` and `Active` preserve ongoing jog sessions without resetting the pose snapshot.
   - `Unavailable`: Neither condition holds (initial startup grace window falls back to graph node presence before the first `ListControllers` reply).
2. **Real-Time Streaming & TF Node (`openarmx_cartesian_jog_panel_tf_node`)**: Spun by a dedicated `std::thread` running `SingleThreadedExecutor`. Hosts:
   - Non-threaded `tf2_ros::TransformListener`
   - `ros_jog_timer_` at **200 Hz** (5 ms) streaming `PoseStamped` commands while a jog button is held
   - `marker_timer_` at **~30 Hz** (33 ms) updating TF poses and publishing RViz coordinate markers (`rviz_default_plugins/MarkerArray` named `"Cartesian Jog Frames"`).

### 1.2 Pose Snapshot & Coordinate Transformation

When a jog button is pressed, the panel snapshots the frame transforms and aligns bumplessly to the controller's held pose:
- `rt_tool_to_tip_` ← TF `sel_tool -> openarmx_<side>_link7_pico`
- `rt_ctrl_base_to_sel_base_` ← TF `openarmx_body_link0 -> sel_base` (falls back to publishing in `sel_base` if unavailable)
- `desired_pose_` ← when `BackendState::Active` and `<side>_cartesian_controller/current_pose` is fresh (`<= 250 ms`), converted directly from `current_pose` (`rt_ctrl_base_to_sel_base_^-1 * current_pose * rt_tool_to_tip_^-1`) to eliminate MIT gravity-sag / `tracking_leash` pull-back on press; otherwise falls back to live TF `sel_base -> sel_tool`

At every 5 ms tick (tethered within an `80 mm / 0.35 rad` lead envelope relative to the live reference pose so holding into a boundary in `best_effort` mode never winds up far ahead):
- **Base Frame mode**: `p += trans`, `q = rot * q`
- **Tool Frame mode**: `p += quatRotate(q, trans)`, `q = q * rot`
- Published tip target: `tip_target = rt_ctrl_base_to_sel_base_ * desired_pose_ * rt_tool_to_tip_`.

### 1.3 Diagnostics Limit & Stall Protection

Subscribes dynamically to `<active_controller>/diagnostics` (`std_msgs/msg/Float64MultiArray`, `size >= 20`):
- `d[18]`: controller limit/stall policy (`0` = disabled, `1` = tolerance window, `2` = immediate stop).
- `d[19]`: blocked indicator (`>= 0.5` indicates blocked).
- Policy `2` halts jogging on `>= 1` blocked tick; policy `1` halts after `> 8` consecutive blocked ticks.
- On halt, the blocked single-axis direction is latched at `blocked_origin_` (1 mm radius), preventing re-commanding in the same blocked direction until the tool moves away or another direction is commanded.

## 2. ROS 2 Interfaces

### 2.1 Published Topics

| Topic | Type | QoS | Description |
| --- | --- | --- | --- |
| `left_cartesian_controller/target_pose` | `geometry_msgs/msg/PoseStamped` | `KeepLast(1)`, `BestEffort`, `Volatile` | 200 Hz left-arm RT Cartesian target |
| `right_cartesian_controller/target_pose` | `geometry_msgs/msg/PoseStamped` | `KeepLast(1)`, `BestEffort`, `Volatile` | 200 Hz right-arm RT Cartesian target |
| `/openarmx_cartesian_jog_panel/frame_markers` | `visualization_msgs/msg/MarkerArray` | Depth `5` | 3D Base/Tool frame axes and labels |

### 2.2 Subscribed Topics & Services

| Kind | Name | Type | QoS / Notes |
| --- | --- | --- | --- |
| Sub | `{left,right}_cartesian_controller/current_pose` | `geometry_msgs/msg/PoseStamped` | `KeepLast(1)`, `BestEffort`; bumpless start-pose seeding & lead tether |
| Sub | `{left,right}_cartesian_controller/diagnostics` | `std_msgs/msg/Float64MultiArray` | `KeepLast(1)`, `BestEffort`; bound dynamically to selected arm |
| Service Client | `controller_manager/list_controllers` | `controller_manager_msgs/srv/ListControllers` | Polled every 300 ms |

No ROS parameters or actions are declared.

### 2.3 TF Frames & RViz Config Keys

- **Standard TF Frames**: `openarmx_body_link0`, `world`, `openarmx_{left,right}_link7_pico`, `openarmx_{left,right}_tool`, `openarmx_{left,right}_hand_tcp` (or custom frame names).
- **RViz Config Persistence**: `arm`, `base_frame`, `linear_speed_tenth_mm_s`, `angular_speed_tenth_deg_s`, `left_tool_frame`, `right_tool_frame`, `show_base_frame`, `show_tool_frame`, `highlight_jog_reference`, `show_xyz_axis_labels`.

## 3. Build & Testing

- No standalone unit tests are defined in `CMakeLists.txt`.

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
