# openarmx_repeatability_panel — 技术详解

[English Reference](REFERENCE.md) | [功能包简介 (CN)](README_CN.md) | [Package Overview (EN)](README.md)

**版本**：`V6.1`

## 1. 核心架构与运行机制

`openarmx_repeatability_panel` 实现了继承自 `rviz_common::Panel` 的插件类 `openarmx_repeatability_panel::RepeatabilityPanel`（`ament_cmake`，C++17，Qt5，`yaml-cpp`、`urdf`、`tinyxml2`，许可证 `CC-BY-NC-SA-4.0`）。

- **节点与线程模型**：复用 RViz 的 ROS 上下文并继承 `use_sim_time`（`use_global_arguments(false)`）。独立后台线程 `executor_thread_` 驱动 `SingleThreadedExecutor`（`2 ms` 休眠）；`/joint_states` 回调以 >=`25 ms` 间隔合并至 Qt 主线程；`robot_description`、`torque_guard_status` 及 Action 回调经 `Qt::QueuedConnection` 投递；`state_timer_` 周期为 `100 ms`。
- **点位交互机制**：点击点位网格中的按钮仅用于选中；运动需显式点击`运动到点`（`move_button_`）并二次确认。面板同时提供`重命名`、`更新姿态`、`删除`按钮及右键菜单。

### 1.1 轨迹构造与运动前安全校验

每次移动生成两点 `FollowJointTrajectory`（`header.stamp = 0`，`goal_time_tolerance = 1.0 s`，仅 J1–J7，起止速度与加速度均为零：起点为 `t = 0` 实测 `q`，终点为 `t = d` 目标 `p`）：

1. **URDF 限位校验（`robot_description`）**：同时支持双臂与独立单臂 URDF，要求存在臂的全部 7 个关节具有有限正速度上限与有效位置限位（存在 `<safety_controller>` 时与硬限位求交）。
2. **状态新鲜度校验（`stateFresh`）**：同时检查本地接收年龄 `<= state_timeout_s_` 与 ROS 时间戳年龄落在 `[-0.1, state_timeout_s_]`。
3. **静止窗口校验（`stateStationary`）**：要求滑动窗口跨度 `>= 0.95 * settling_s_` 且选中臂 J1–J7 最大关节摆幅 `<= 0.000872664626 rad`（`0.05°`）。在采集前、采集确认后、启动序列前、单点发送前及单点确认后均执行复核。
4. **五次多项式峰值速度与加速度校验**：当满足以下任一越界条件时直接拒绝（绝不静默延长时长）：
   $$d + 10^{-6} < \max\!\left(\frac{1.875\,|\Delta q|}{\min(v_{\text{lim}}, v_{\text{urdf}})},\;\sqrt{\frac{5.773502692\,|\Delta q|}{a_{\text{lim}}}}\right)$$
5. **在途看门狗与步间稳定**：运动中若关节反馈过期/非法、URDF 或 Action 离线或耗时超过 `active_duration_s_ + 5.0 s`，立即取消目标。序列中每步完成后等待 `settling_s_ * 1000 + 150 ms` 再启动下一步。
6. **扭矩保护联锁与定向取消**：实施单臂隔离的 `TorqueGuardStatus` 联锁（`age > 0.5 s`、`!feedback_valid`、`state >= STOPPING && state != READY`，并通过 `instance_id`/`event_id` 追踪确认弹窗期间的事件代次）。停止时仅取消面板自身 `goal_handle_`；若目标完成与停止/保护发生竞态，CSV 记为 `"interrupted"` 并中止序列。

## 2. ROS 2 接口详解

| 类型 | 名称 | 消息 / Action 类型 | QoS / 说明 |
| --- | --- | --- | --- |
| 订阅 | `joint_states` | `sensor_msgs/msg/JointState` | `SensorDataQoS().keep_last(1)` |
| 订阅 | `robot_description` | `std_msgs/msg/String` | `KeepLast(1)`、`Reliable`、`TransientLocal` |
| 订阅 | `openarmx_{left,right}_hardware_params/torque_guard_status` | `openarmx_interfaces/msg/TorqueGuardStatus` | `KeepLast(1)`、`Reliable`、`TransientLocal` |
| Action 客户端 | `left_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 左臂 J1–J7 |
| Action 客户端 | `right_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 右臂 J1–J7 |

## 3. 持久化 YAML、CSV 与 RViz 配置结构

数据保存于 `<GenericConfigLocation>/openarmx/repeatability/`（`~/.config/openarmx/repeatability/`）：

- **YAML（`repeatability_panel.yaml`，`QSaveFile` 原子写入）**：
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
        - type: move   # "move" 或 "wait"
          pose: pose_1
          duration_s: 5.0
    right:
      poses: []
      steps: []
  ```
- **CSV（`repeatability_panel_log.csv`，追加写入）**：
  表头：`start_utc,end_utc,run_id,cycle,step,duration_s,arm,pose,result,target_rad,actual_rad,error_rad`
  - `result`：`"succeeded"` | `"canceled"` | `"interrupted"` | `"failed"`；
  - `target_rad`、`actual_rad`、`error_rad`：以 `;` 分隔的 7 轴数值（结束状态无效时 `actual_rad` 与 `error_rad` 留空）。
- **RViz 持久化键**：`selected_arm`、`default_duration_s`、`state_timeout_s`、`repeat_count`。
- **随包安装布局**：`config/repeatability.rviz`（固定帧 `world`，含 `Grid`、`RobotModel`、`Displays` 与 `RepeatabilityPanel`）。

## 4. 自动化测试

- `test_panel_plugin`（`test/test_panel_plugin.cpp`，`QT_QPA_PLATFORM=offscreen`，超时 120 s）：**17 项 GTest 用例**（15 项离线/模拟测试 + 2 项可选联调测试，由 `OPENARMX_PANEL_FAKE_TEST=1` / `OPENARMX_PANEL_MOVEIT_TEST=1` 与 `ROS_DOMAIN_ID=230` 启用）。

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
