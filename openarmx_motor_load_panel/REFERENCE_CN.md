# openarmx_motor_load_panel — 技术详解

[English Reference](REFERENCE.md) | [功能包简介 (CN)](README_CN.md) | [Package Overview (EN)](README.md)

**版本**：`V6.1`

## 1. 核心架构与运行机制

`openarmx_motor_load_panel`（`ament_cmake`，C++17，Qt5，许可证 `CC-BY-NC-SA-4.0`）导出 RViz2 插件 `openarmx_motor_load_panel/MotorLoadPanel` 并安装独立桌面程序 `motor_load_monitor`（1000×850 Qt 窗口）。

- **线程与刷新模型**：内部节点 `rclcpp::Node("openarmx_motor_load_panel")` 由 40 Hz（`25 ms`）`spin_timer_` 驱动 `SingleThreadedExecutor`，配合 10 Hz（`100 ms`）合并刷新 `ui_timer_` 及 `25 ms` 单次合并定时器 `health_coalesce_timer_`。
- **界面结构**：顶部固定区（标题、5 项基础话题配置弹窗按钮 `⚙`、状态栏、红色故障暂停横幅 `faultPauseL`/`faultPauseR`、扭矩保护横幅 `torqueGuardL`/`torqueGuardR`、图例），中部可滚动双臂 8×7 表格（`J1–J7`、`夹爪` × `电机`、`实时负载条`、`当前`、`温度`、`本次峰值`、`电机状态`、单轴`重启`按钮），底部固定区（全局`恢复双臂控制`与`清除本次峰值`）。
- **数据时效阈值**：力矩、温度、`joint_states`、健康、`safety_alert`、`torque_guard_status` 及单电机反馈年龄统一按 `0.5 s`（`500 ms`）判定过期。

### 1.1 电机健康、解耦夹爪与裸法兰判定

- **主臂健康**：优先使用 `<arm_prefix>motor_health`（v1 协议，61 个浮点：`[1, seq, sec, nsec, expected_active, (id, present, pattern, fault, age_ms, seq, health)×8]`）。一旦收到新版健康流，不再回退至旧版 `motor_state_trace`（schema 2，123 个浮点，仅 J1–J7）。
- **解耦夹爪遥测**：订阅 `<gripper_prefix>gripper_telemetry`（v1，>=7 或 14 个浮点）与 `<gripper_prefix>motor_health`（v2 单电机格式，12 个浮点）。新鲜（`< 0.5 s`）时接管 J8 力矩、温度与健康状态，且在 `mode_code >= 0.5` 时显示 `运行 (CSP)`。
- **裸法兰识别**：当 J8 无夹爪遥测、`/joint_states` 中不含 `openarmx_{left,right}_finger_joint1` 且臂部健康报告 J8 缺席或臂部关节反馈新鲜时，J8 显示灰色`未装配 / 裸法兰`（不视为故障）。

### 1.2 电机故障位解码表（`decodeFaultMask(uint32_t)`）

| Bit | 故障含义 | Bit | 故障含义 |
| --- | --- | --- | --- |
| `0` | 电机过温 | `7` | 编码器未标定 |
| `1` | 驱动芯片故障 | `8` | 硬件识别故障 |
| `2` | 欠压 | `9` | 位置初始化故障 |
| `3` | 过压 | `14` | 堵转/过载保护 |
| `4` | B 相电流过流 | `16` | A 相电流过流 |
| `5` | C 相电流过流 | — | — |

### 1.3 安全告警、扭矩保护与恢复联锁

- **`safety_alert` 解析**：支持 `MOTION_PAUSED`（提取 `first=`、`inhibited=`、`cause=CAN_TX_FAILED` / `transport=CAN_TX_FAILED`、`tx_arm=`、`tx_joint=`、`errno=`、`phase=`）、旧版 `FAULT_LATCHED`、`MOTOR_HEALTH_FAULT`、`OK` 与 `MOTION_REARMED`。
- **`TorqueGuardStatus` 解码**：状态 `0..7`（`未启用`、`正常`、`超限计时`、`保护停止中`、`保护保持`、`等待恢复`、`允许新指令`、`异常锁定`），原因 `0..8`（原因 `4` = `停止超时：未满足停稳条件`）。非法报文（`state > 7`、非有限比值或 `release_ratio >= trip_ratio`）将保护状态标记为无效同时保留上一条有效事件。
- **单轴重启（`CLEAR_AND_ENABLE`，`joint_index = 1..8`，`operator_confirmed = true`）**：需经 `QMessageBox::warning` 确认；仅在数据新鲜、电机在线、非裸法兰、无 `CAN_TX_FAILED` 阻塞、服务就绪且电机处于故障 / Reset(`0`) / Calib(`1`) / 年龄 `> 500 ms` / `inhibited` / 首因故障轴时启用。J8（`joint == 7`）优先路由至 `gripper_recover_clients_[arm]`，否则回退至臂部 `recover_clients_[arm]`。
- **全局恢复（`REARM_CONTROL`，`joint_index = 0`，`operator_confirmed = true`）**：按钮文本为`恢复双臂控制`；任一臂暂停、服务就绪且无 `CAN_TX_FAILED` 时启用，对左右两臂就绪服务同时下发 `REARM_CONTROL`。发生 `CAN_TX_FAILED` 时禁用重启与恢复并将按钮置为`CAN发送失败，请重启控制栈`。在途恢复请求超时时间为 `5 s`。

## 2. ROS 2 接口详解

默认臂部前缀 `openarmx_{left,right}_hardware_params/` 由左右电机力矩话题前缀推导，夹爪前缀为 `openarmx_{left,right}_gripper_hardware_params/`。

| 类型 | 话题 / 服务名称 | 消息 / 服务类型 | QoS 配置 |
| --- | --- | --- | --- |
| 订阅 | `joint_states` | `sensor_msgs/msg/JointState` | `SensorDataQoS`（仅 J1–J7 力矩回退） |
| 订阅 | `<arm_prefix>motor_torque` | `std_msgs/msg/Float64MultiArray` | `SensorDataQoS`（v1，>=12 元素） |
| 订阅 | `<arm_prefix>motor_temperature` | `std_msgs/msg/Float64MultiArray` | `SensorDataQoS`（v1，>=12 元素） |
| 订阅 | `<arm_prefix>safety_alert` | `std_msgs/msg/String` | `KeepLast(1)`、`Reliable`、`TransientLocal` |
| 订阅 | `<arm_prefix>torque_guard_status` | `openarmx_interfaces/msg/TorqueGuardStatus` | `KeepLast(1)`、`Reliable`、`TransientLocal` |
| 订阅 | `<arm_prefix>motor_health` | `std_msgs/msg/Float64MultiArray` | `SensorDataQoS`（v1，61 元素） |
| 订阅 | `<arm_prefix>motor_state_trace` | `std_msgs/msg/Float64MultiArray` | `SensorDataQoS`（旧版 v2，123 元素） |
| 订阅 | `<gripper_prefix>gripper_telemetry` | `std_msgs/msg/Float64MultiArray` | `SensorDataQoS`（v1，>=7/14 元素） |
| 订阅 | `<gripper_prefix>motor_health` | `std_msgs/msg/Float64MultiArray` | `SensorDataQoS`（v2，12 元素） |
| 服务客户端 | `<arm_prefix>recover_motor` | `openarmx_interfaces/srv/RecoverMotor` | 左右臂重启与恢复控制 |
| 服务客户端 | `<gripper_prefix>recover_motor` | `openarmx_interfaces/srv/RecoverMotor` | 解耦夹爪 J8 重启 |

**RViz 持久化键**：`joint_state_topic`、`left_motor_topic`、`right_motor_topic`、`left_temperature_topic`、`right_temperature_topic`。

## 3. 自动化测试

- `test_motor_health_panel`（`test/test_motor_health_panel.cpp`，`QT_QPA_PLATFORM=offscreen`，`ROS_DOMAIN_ID=221`，`ROS_LOCALHOST_ONLY=1`）：**14 项 GTest 用例**，覆盖界面滚动布局、故障/超时、首因轴重启按钮、旧版 trace、计划失能、CAN 发送阻塞、扭矩保护与双停止超时横幅、`inhibited` 字段、解耦夹爪遥测/J8 路由及裸法兰检测。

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
