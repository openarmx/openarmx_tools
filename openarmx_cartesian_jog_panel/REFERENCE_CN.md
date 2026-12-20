# openarmx_cartesian_jog_panel — 技术详解

[English Reference](REFERENCE.md) | [功能包简介 (CN)](README_CN.md) | [Package Overview (EN)](README.md)

**版本**：`V6.1`

## 1. 核心架构与运行机制

`openarmx_cartesian_jog_panel` 实现了继承自 `rviz_common::Panel` 的插件类 `openarmx_cartesian_jog_panel::CartesianJogPanel`（版本 `V6.1`，构建类型 `ament_cmake`，许可证 `CC-BY-NC-SA-4.0`）。

### 1.1 双节点线程隔离架构

为避免 Qt 界面重绘影响高频目标流发布，面板采用双节点线程模型：

1. **界面与状态探测节点（`openarmx_cartesian_jog_panel_node`）**：在 Qt 主线程内由 20 ms 定时器驱动。每 300 ms 轮询 `controller_manager/list_controllers` 并结合计算图节点状态，将当前臂划分为三种 `BackendState`：
   - `Active`：`<side>_cartesian_controller` 处于活动状态。
   - `StandbyMux`：`<side>_cartesian_controller` 暂未激活，但 `<side>_controller_mux` 在线（四合一统一模式）。`StandbyMux ↔ Active` 切换期间保持点动会话与位姿快照不中断。
   - `Unavailable`：不满足上述条件（首次 `ListControllers` 响应到达前的宽限窗口回退至节点图检查）。
2. **实时流发布与 TF 节点（`openarmx_cartesian_jog_panel_tf_node`）**：在独立 `std::thread` 中由 `SingleThreadedExecutor` 驱动，承载：
   - 非线程化 `tf2_ros::TransformListener`；
   - **200 Hz**（5 ms）`ros_jog_timer_`，按住点动按钮期间连续输出 `PoseStamped` 目标；
   - **~30 Hz**（33 ms）`marker_timer_`，刷新位姿并向自动创建的 `"Cartesian Jog Frames"` `MarkerArray` 显示项发布坐标系标注。

### 1.2 位姿快照与坐标系变换

点动开始瞬间，面板采集 TF 变换并优先对齐控制器内部保持位姿：
- `rt_tool_to_tip_` ← `sel_tool -> openarmx_<side>_link7_pico`
- `rt_ctrl_base_to_sel_base_` ← `openarmx_body_link0 -> sel_base`（若不可查则退化为在 `sel_base` 下发布）
- `desired_pose_` ← 当目标臂处于 `Active` 且 `<side>_cartesian_controller/current_pose` 新鲜（`<= 250 ms`）时，直接换算自控制器 `current_pose`（`rt_ctrl_base_to_sel_base_^-1 * current_pose * rt_tool_to_tip_^-1`），消除 MIT 重力下垂或 `tracking_leash` 偏差造成的起手回退；否则回退至实时 TF `sel_base -> sel_tool`

每个 5 ms 周期按参考模式累加增量（并相对当前参考位姿限制最大开环超前包络 `80 mm / 0.35 rad`，防止 `best_effort` 模式下顶住限位目标跑飞）：
- **Base Frame 模式**：`p += trans`，`q = rot * q`
- **Tool Frame 模式**：`p += quatRotate(q, trans)`，`q = q * rot`
- 最终下发给控制器的末端目标：`tip_target = rt_ctrl_base_to_sel_base_ * desired_pose_ * rt_tool_to_tip_`。

### 1.3 实时诊断阻塞保护

动态订阅选中臂的 `<active_controller>/diagnostics`（`std_msgs/msg/Float64MultiArray`，要求 `size >= 20`）：
- `d[18]`：控制器限位/阻塞策略（`0` 关闭、`1` 容忍窗口、`2` 立即停止）。
- `d[19]`：阻塞标志（`>= 0.5` 表示受阻）。
- 策略 `2` 在 `>= 1` 个阻塞周期后即刻停止；策略 `1` 在连续 `> 8` 个阻塞周期后停止。
- 触发停止后，在当前位置 `blocked_origin_`（半径 1 mm）锁存受阻单轴方向，防止操作者再次向同一限位方向持续按压。

## 2. ROS 2 接口详解

### 2.1 发布的话题

| 话题名称 | 消息类型 | QoS 配置 | 说明 |
| --- | --- | --- | --- |
| `left_cartesian_controller/target_pose` | `geometry_msgs/msg/PoseStamped` | `KeepLast(1)`、`BestEffort`、`Volatile` | 200 Hz 左臂实时笛卡尔目标 |
| `right_cartesian_controller/target_pose` | `geometry_msgs/msg/PoseStamped` | `KeepLast(1)`、`BestEffort`、`Volatile` | 200 Hz 右臂实时笛卡尔目标 |
| `/openarmx_cartesian_jog_panel/frame_markers` | `visualization_msgs/msg/MarkerArray` | 队列深度 `5` | 3D Base/Tool 坐标系与轴标签 |

### 2.2 订阅的话题与调用的服务

| 类型 | 名称 | 消息 / 服务类型 | QoS / 说明 |
| --- | --- | --- | --- |
| 订阅 | `{left,right}_cartesian_controller/current_pose` | `geometry_msgs/msg/PoseStamped` | `KeepLast(1)`、`BestEffort`，用于无扰起点对齐与超前限幅 |
| 订阅 | `{left,right}_cartesian_controller/diagnostics` | `std_msgs/msg/Float64MultiArray` | `KeepLast(1)`、`BestEffort`，随目标臂动态切换 |
| 服务客户端 | `controller_manager/list_controllers` | `controller_manager_msgs/srv/ListControllers` | 每 300 ms 轮询 |

本包不声明 ROS 参数，也不调用 Action。

### 2.3 TF 坐标系与持久化配置键

- **常用 TF 坐标系**：`openarmx_body_link0`、`world`、`openarmx_{left,right}_link7_pico`、`openarmx_{left,right}_tool`、`openarmx_{left,right}_hand_tcp`（支持自定义输入）。
- **RViz 持久化键**：`arm`、`base_frame`、`linear_speed_tenth_mm_s`、`angular_speed_tenth_deg_s`、`left_tool_frame`、`right_tool_frame`、`show_base_frame`、`show_tool_frame`、`highlight_jog_reference`、`show_xyz_axis_labels`。

## 3. 构建与测试

- `CMakeLists.txt` 中未配置独立单元测试。

---

## 📞 联系我们

### 成都长数机器人有限公司
**Chengdu Changshu Robotics Co., Ltd.**

| 联系方式 | 信息 |
|---------|------|
| 📧 邮箱 | openarmrobot@gmail.com |
| 📱 电话/微信 | +86-17746530375 |
| 🌐 官网 | https://openarmx.com/ |
| 🌐 文档 | http://docs.openarmx.com/ |
| 📍 地址 | 天津市西青区・稻潮机器人体验基地（明日之城）・天津市人形机器人中心 |
| 👤 联系人 | 王先生 |
