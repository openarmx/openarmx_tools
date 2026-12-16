# openarmx_moveit_goal_panel — 技术详解

[English Reference](REFERENCE.md) | [功能包简介 (CN)](README_CN.md) | [Package Overview (EN)](README.md)

**版本**：`V6.1`

## 1. 核心架构与运行机制

`openarmx_moveit_goal_panel` 实现了继承自 `rviz_common::Panel` 的插件类 `openarmx_moveit_goal_panel::GoalPanel`（`ament_cmake`，C++17，Qt5，许可证 `CC-BY-NC-SA-4.0`）。

- **节点与定时器**：内部节点 `rclcpp::Node("openarmx_moveit_goal_panel")` 由 `33 ms`（~30 Hz）`spin_timer_` 驱动 `SingleThreadedExecutor`；控件刷新周期 `100 ms`；随机模式步间等待由 `600 ms` 单次定时器 `next_random_timer_` 触发。
- **SRDF 与 URDF 动态加载**：每 `2 s`（请求超时 `3 s`）调用 `move_group/get_parameters` 获取 `robot_description_semantic` 与 `robot_description`。仅接收 `left_arm` 与 `right_arm` 的 `<group_state>`，严格要求 7 个有限关节值精确匹配 `openarmx_{left,right}_joint1..7` 且名称唯一非空；同时解析 URDF `<plugin>` 生成硬件摘要 `hardware_summary_`。

### 1.1 规划、执行与双臂随机调度

- **`MoveGroup` 规划配置**：`plan_only = true`，`num_planning_attempts = 3`，`allowed_planning_time = 5.0 s`，关节约束容差 `±0.001 rad`、权重 `1.0`，`start_state.is_diff = true`，速度/加速度比例范围 `0.01..1.00`（默认 `0.10`）。
- **`ExecuteTrajectory` 执行**：规划成功后将轨迹直接送交 `execute_trajectory`。
- **分臂随机连续测试**：左右臂各自维护启用标志与目标子集（`⚙` 多选弹窗），启动前需通过 `QMessageBox::warning` 确认。双臂同时启用时在共享 MoveIt 通道上交替调度 `left_arm ↔ right_arm`，动作间隔 `600 ms`，且同一臂备选目标 `> 1` 时避免连续重复同一目标。单臂停止或失败仅终止该臂循环，不影响另一臂。
- **起点容差在线调节**：读写 `moveit_simple_controller_manager` 的 `trajectory_execution.allowed_start_tolerance`（`0.01°–5.00°`，默认 `0.02 rad`，不提供 0 值），写入后校验回读误差 `<= 1e-9 rad`；忙碌、随机测试运行或参数请求在途时自动禁用。

### 1.2 全局停止与扭矩保护联锁

- **全局停止按钮**：关闭双臂随机循环，若正在规划则取消 `move_handle_`，若正在执行则取消 `execute_handle_` 并在 `trajectory_execution_event` 上发布 `"stop"`（在 `stop_requested_ && execute_handle_` 期间每 `100 ms` 重复发布），待 Action 终态返回后方允许新任务。
- **扭矩保护联锁（`processGuard` / `guardBlocksMotion` / `enforceGuard`）**：
  - 满足 `guard_seen && guard_enabled && (guard_blocked || age > 0.5 s)` 时拦截动作，其中 `guard_blocked = !feedback_valid || (state >= STOPPING && state != READY)`。
  - 通过监测 `instance_id` / `event_id` 变化（含迟到接入时的 `event_id != 0`）递增 `guard_generation_[arm]`；若确认弹窗打开期间发生保护事件，弹窗确认将自动作废。
  - 在 `requestTarget`、规划/执行目标与结果回调以及每 `33 ms` 刷新中全程检查；状态回到 `READY` 后绝不自动恢复运行。

## 2. ROS 2 接口详解

| 类型 | 名称 | 消息 / 服务 / Action 类型 | QoS / 说明 |
| --- | --- | --- | --- |
| 订阅 | `openarmx_{left,right}_hardware_params/torque_guard_status` | `openarmx_interfaces/msg/TorqueGuardStatus` | `KeepLast(1)`、`Reliable`、`TransientLocal` |
| 发布 | `trajectory_execution_event` | `std_msgs/msg/String` | `KeepLast(1)`、`Reliable`，发布 `"stop"` |
| 服务客户端 | `move_group/get_parameters` | `rcl_interfaces/srv/GetParameters` | 读取 `robot_description_semantic`、`robot_description` |
| 服务客户端 | `moveit_simple_controller_manager/get_parameters` | `rcl_interfaces/srv/GetParameters` | 读取 `trajectory_execution.allowed_start_tolerance` |
| 服务客户端 | `moveit_simple_controller_manager/set_parameters_atomically` | `rcl_interfaces/srv/SetParametersAtomically` | 写入 `trajectory_execution.allowed_start_tolerance` |
| Action 客户端 | `move_action` | `moveit_msgs/action/MoveGroup` | `plan_only = true` |
| Action 客户端 | `execute_trajectory` | `moveit_msgs/action/ExecuteTrajectory` | 轨迹执行 |

**RViz 持久化键**：`VelocityScale`、`AccelerationScale`、`LeftRandomTargets`、`RightRandomTargets`（兼容迁移旧键 `RandomTargets`）。`start_tolerance` 不持久化。

## 3. 自动化测试与冒烟工具

- `srdf_goal_contract`（`test/test_srdf_goal_contract.py`）：Pytest 校验 `openarmx_bimanual.srdf` 中 `left_arm` 与 `right_arm` 的 7 轴关节契约。
- `test_goal_panel`（`test/test_goal_panel.cpp`，`QT_QPA_PLATFORM=offscreen`，`ROS_DOMAIN_ID=229`，`ROS_LOCALHOST_ONLY=1`）：**19 项 GTest 用例**。
- 手动冒烟测试（`BUILD_TESTING` 下构建但不安装）：`fake_moveit_smoke`、`guarded_moveit_smoke` 与 `test/run_guarded_moveit_smoke.py`（`OPENARMX_GUARD_TESTING=1`，`ROS_DOMAIN_ID=231`）。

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
