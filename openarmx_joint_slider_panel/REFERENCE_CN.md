# openarmx_joint_slider_panel — 技术详解

[English Reference](REFERENCE.md) | [功能包简介 (CN)](README_CN.md) | [Package Overview (EN)](README.md)

**版本**：`V6.1`

## 1. 核心架构与运行机制

`openarmx_joint_slider_panel` 实现了继承自 `rviz_common::Panel` 的插件类 `openarmx_joint_slider_panel::JointSliderPanel`（版本 `V6.1`，构建类型 `ament_cmake`，C++17）。

### 1.1 插件与线程执行模型

- **插件导出**：通过 `plugins/plugin_description.xml` 导出库 `openarmx_joint_slider_panel`，插件类名 `openarmx_joint_slider_panel/JointSliderPanel`。
- **内部 ROS 2 节点**：面板持有独立节点 `rclcpp::Node("openarmx_joint_slider_panel")`，由 20 Hz Qt 定时器（`ros_spin_timer_`，50 ms）驱动 `SingleThreadedExecutor` 轮询回调。
- **后台步进线程**：独立的 `std::thread`（`commandWorkerLoop`）以 **50 Hz**（`20 ms` 周期）在互斥锁保护下运行。每个周期将 `command_target_` 向 `desired_target_` 逼近，单周期最大步长受 `jointStepRad()` 与 `gripperStepMeters()` 限制，且仅在目标发生实际变化时发布消息。

### 1.2 初始化门控与空闲同步机制

- `command_state_initialized_` 初始为 `false`。在 `/joint_states` 提供全部必需关节有效数据之前，系统禁止发布臂部与夹爪控制指令：
  - **夹爪模式**：需齐全 14 个臂部关节（`openarmx_{left,right}_joint1..7`）与 2 个夹爪关节（`openarmx_{left,right}_finger_joint1`）。
  - **手部模式 (O6)**：需齐全 14 个臂部关节（`openarmx_{left,right}_joint1..7`）。
- 当用户未拖动滑块（`!slider_interacting_`）且 `|desired_target_ - command_target_| < 1e-6` 时，`/joint_states` 回调会持续更新 `desired_target_`、`command_target_` 与界面滑块位置，保持面板状态与机器人当前姿态一致。

### 1.3 URDF 加载与 KDL 实时预览

- 关节限位与运动学模型优先从 `/robot_description`（`TransientLocal`）订阅获取。
- 若 `/robot_description` 尚未到达，则通过 `rclcpp::AsyncParametersClient` 向 `/robot_state_publisher`、`/controller_manager`、`/move_group` 以及命名空间中包含上述子串的节点异步查询 `robot_description` 字符串参数（单次查询超时 2 s，未就绪时每 2 s 重试）。
- URDF 成功解析为 `KDL::Tree`（含 mimic 关节映射）后，实时预览功能默认启用（`live_preview_enabled_ = true`）。20 Hz 预览定时器（带 500 ms 保活与 40 ms 防抖）依据当前滑块目标直接计算正运动学（不受步进速率影响），并在 `world` 下广播两套预览 TF 树：
  - `world -> preview_<link>`
  - `world -> preview_/<link>`

## 2. ROS 2 接口详解

### 2.1 发布话题

| 话题名称 | 消息类型 | QoS 配置 | 载荷与语义 |
| --- | --- | --- | --- |
| `left_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | 队列深度 `10`（Reliable / Volatile） | 夹爪模式为 8 元素 `[J1..J7, finger_joint1]`；O6 模式为 7 元素 `[J1..J7]` |
| `right_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | 队列深度 `10`（Reliable / Volatile） | 夹爪模式为 8 元素 `[J1..J7, finger_joint1]`；O6 模式为 7 元素 `[J1..J7]` |
| `openarmx/o6/left/command` | `sensor_msgs/msg/JointState` | 队列深度 `10`（Reliable / Volatile） | 仅 O6 模式下即时发布；6 个关节 `position` 为 `0–255`，`velocity`/`effort` 置零 |
| `openarmx/o6/right/command` | `sensor_msgs/msg/JointState` | 队列深度 `10`（Reliable / Volatile） | 与左 O6 手指令结构一致 |
| `/tf` | `tf2_msgs/msg/TFMessage` | `tf2_ros::TransformBroadcaster` | KDL 实时预览变换（`preview_<link>` 与 `preview_/<link>`） |

### 2.2 订阅话题

| 话题名称 | 消息类型 | QoS 配置 | 用途 |
| --- | --- | --- | --- |
| `joint_states` | `sensor_msgs/msg/JointState` | 队列深度 `30` | 初始化门控与空闲状态滑块同步 |
| `/robot_description` | `std_msgs/msg/String` | `KeepLast(1)`、`Reliable`、`TransientLocal` | 获取关节限位及构建 KDL 预览树的主数据源 |

### 2.3 参数查询

- 当 `/robot_description` 不可用时，通过 `AsyncParametersClient` 回退查询各节点上的 `robot_description` 参数。

## 3. 关节映射、预设值与内部常量

### 3.1 关节命名约定

- **左臂**：`openarmx_left_joint1` 至 `openarmx_left_joint7`，左夹爪 `openarmx_left_finger_joint1`。
- **右臂**：`openarmx_right_joint1` 至 `openarmx_right_joint7`，右夹爪 `openarmx_right_finger_joint1`。
- **O6 灵巧手（每侧 6 轴）**：`thumb_cmc_pitch`、`thumb_cmc_yaw`、`index_mcp_pitch`、`middle_mcp_pitch`、`ring_mcp_pitch`、`pinky_mcp_pitch`。

### 3.2 默认量程、预设与定时周期

| 常量 / 参数 | 默认值 / 范围 | 说明 |
| --- | --- | --- |
| URDF 加载前默认臂部量程 | `-3.141 .. +3.141 rad` | `kArmSliderScale = 1000`（`0.001 rad`/刻度） |
| 夹爪量程 | `0 .. 44 mm`（`0.000 .. 0.044 m`） | O6 模式下隐藏 |
| O6 灵巧手量程 | `0 .. 255` | 整型目标值 |
| O6 `张开` 预设 | `{200, 255, 255, 255, 255, 255}` | 即时发布 |
| O6 `握拳` 预设 | `{0, 0, 0, 0, 0, 0}` | 即时发布 |
| 臂部 `Hands Up` 预设 | 双臂 J4 = `1.8 rad`，其余 `0.0`，夹爪 `0 mm` | 经 50 Hz 分段步进执行 |
| 臂部 `Home 回零` 预设 | 全部臂关节 `0.0 rad`，夹爪 `0 mm` | 经 50 Hz 分段步进执行 |
| 默认关节步长 | `10 mrad/cycle`（`0.010 rad`，范围 `1–200`） | 持久化键 `joint_step_mrad` |
| 默认夹爪步长 | `1.0 mm/cycle`（范围 `0.1–10.0 mm`） | 持久化键 `gripper_step_tenth_mm` |
| 定时器周期 | ROS spin `50 ms`、状态 `1000 ms`、预览 `50 ms`（保活 `500 ms`、防抖 `40 ms`）、工作线程 `20 ms` | — |

### 3.3 RViz 持久化配置键

- `end_effector_mode`
- `joint_step_mrad`
- `gripper_step_tenth_mm`

## 4. 运行约束与测试说明

- **控制器状态校验**：本面板不查询 `controller_manager/list_controllers`，也不校验底层硬件控制模式。使用前请人工确认 `{left,right}_forward_position_controller` 已处于激活状态且工作在位置模式（非速度模式）。
- **双臂反馈完整性要求**：夹爪模式下需 `/joint_states` 包含全部 16 个关节（手部模式需全部 14 个臂部关节）后方可解除输出门控。
- **测试配置**：启用 `BUILD_TESTING` 时运行 `ament_lint_auto`（已关闭 `copyright`、`cpplint`、`uncrustify` 规则），无独立单元测试用例。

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
