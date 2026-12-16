# openarmx_kp_kd_panel — 技术详解

[English Reference](REFERENCE.md) | [功能包简介 (CN)](README_CN.md) | [Package Overview (EN)](README.md)

**版本**：`V6.1`

## 1. 核心架构与运行机制

`openarmx_kp_kd_panel` 实现了继承自 `rviz_common::Panel` 的插件类 `openarmx_kp_kd_panel::KpKdPanel`（版本 `V6.1`，构建类型 `ament_cmake`，C++17，许可证 `CC-BY-NC-SA-4.0`）。

### 1.1 插件与共享节点模型

- **插件导出**：通过包根目录 `plugin_description.xml` 导出库 `openarmx_kp_kd_panel`，插件类名 `openarmx_kp_kd_panel/KpKdPanel`。
- **共享 ROS 2 节点**：通过 `display_context->getRosNodeAbstraction().lock()->get_raw_node()` 直接复用 RViz 共享节点，不额外创建独立执行器。
- **界面结构**：单页可滚动布局，包含目标臂下拉框（`0=右臂`、`1=左臂`、`2=双臂`）、命名空间输入框（编辑完成后重连客户端与模式监控器）、4 组比例滑块及重置按钮、应用按钮、状态标签、模式横幅（`objectName="mode_banner"`）以及 100% 标称基准参考说明。

### 1.2 MIT 模式安全门控（`MitModeMonitor`）

`MitModeMonitor` 以 100 ms 周期轮询 `<prefix>/controller_manager/list_controllers`（最小请求间隔 80 ms，超时 1200 ms，缓存有效期 1500 ms），并订阅硬件与控制器诊断话题（有效时效 700 ms；笛卡尔控制器 `control_mode` 参数以 >=800 ms 间隔查询，有效时效 3000 ms）。

可识别的各侧控制器列表：
- 支持 MIT 模式：`*_forward_position_controller`、`*_forward_velocity_controller`、`*_cartesian_controller`、`*_mit_joint_trajectory_controller`、`*_mit_cartesian_trajectory_controller`。
- 仅 CSP 模式（推导模式 `1.0`）：`*_joint_trajectory_controller`、`*_torque_guard_jtc`、`*_jtc_backend`、`*_cartesian_trajectory_controller`。

仅当所选每一侧同时满足以下全部条件时，滑块、重置与应用按钮才允许操作：
1. 恰好存在一个已识别的 `active` 控制器；
2. 最新有效控制模式为 `0.0`（MIT，拒绝 `1.0` CSP 与 `2.0` Speed）；
3. 硬件 `velocity_trace` 与活动 FPC / MIT-JTC / MIT-CTC `/state` 诊断模式不存在冲突。

### 1.3 五阶段原子写入状态机（`applyKpKdValues`）

由 30 ms Qt 定时器驱动（探测/读写阶段超时 3 s，阶段 5 实时诊断核对超时 2 s）：

1. **阶段 -1 / 0 — 归属权探测**：向 FPC（若 FPC 未就绪则向笛卡尔控制器）调用 `list_parameters({}, 1)` 检查 `{control_mode, kp_joint1, kd_joint1}`：
   - **命中 3/3（增强 MIT 路由）**：校验 `control_mode == "mit"`；将 `kp_joint1..7` / `kd_joint1..7` 写入主控制器及所有已就绪的同侧 MIT 控制器（`*_cartesian_controller`、`*_mit_joint_trajectory_controller`、`*_mit_cartesian_trajectory_controller`）；若 `openarmx_{left,right}_gripper_hardware_params` 就绪则写入 `kp_joint8` / `kd_joint8`（未就绪时跳过 J8 并提示）。
   - **命中 0/3（APT / 旧版硬件路由）**：写入 `openarmx_{left,right}_hardware_params`（J1–J7）及已就绪的 `openarmx_{left,right}_gripper_hardware_params`（J8）。
   - **命中 1–2/3（不完整接口）**：直接报错中止，禁止静默回退至底层硬件参数节点。
2. **阶段 1 — 预检读取**：读取全部目标节点的全部目标参数，校验类型均为 `PARAMETER_DOUBLE` 且数值有限，随后再次复核 `mode_monitor_->allowed()`。
3. **阶段 3 — 原子写入**：向所有目标节点调用 `set_parameters_atomically`。
4. **阶段 4 — 回读校验**：重读所有参数，要求 `|actual - requested| <= 1e-8`。
5. **阶段 5 — 实时诊断核对（增强路由）**：临时订阅当前活动控制器的 `/state` 或 `/diagnostics`（`SensorDataQoS().keep_last(1)`），确认下发后的新鲜报文（<=500 ms）处于 MIT 模式且 J1–J7 增益与请求值一致；若处于 MIT 全覆盖状态（`data[2] > 0 && data[3] == 3`），则给出琥珀色提示。

> **实现说明**：`onApplyClicked()` 入口前置条件检查 `fpc_param_client_*->service_is_ready() || param_client_*->service_is_ready()`，满足后进入 `applyKpKdValues()` 状态机。

## 2. ROS 2 接口详解

### 2.1 调用的服务

| 服务名称 | 类型 | 用途 |
| --- | --- | --- |
| `<prefix>/controller_manager/list_controllers` | `controller_manager_msgs/srv/ListControllers` | `MitModeMonitor` 获取活动控制器列表 |

### 2.2 订阅的话题（`SensorDataQoS`）

| 话题名称 | 消息类型 | 报文结构校验 |
| --- | --- | --- |
| `<prefix>/openarmx_{left,right}_hardware_params/velocity_trace` | `std_msgs/msg/Float64MultiArray` | `size >= 19`，`data[0] == 1.0`，`data[4]` = 模式（`0` MIT、`1` CSP、`2` Speed） |
| `<prefix>/{left,right}_forward_position_controller/state` | `std_msgs/msg/Float64MultiArray` | `size >= 59`，`data[0] == 1.0`，`data[1]` = 模式，`data[2..3]` = 覆盖标志，`data[43..49]` = Kp，`data[50..56]` = Kd |
| `<prefix>/{left,right}_mit_joint_trajectory_controller/state` | `std_msgs/msg/Float64MultiArray` | 同 59 元素结构 |
| `<prefix>/{left,right}_mit_cartesian_trajectory_controller/state` | `std_msgs/msg/Float64MultiArray` | 同 59 元素结构 |
| `<prefix>/{left,right}_cartesian_controller/diagnostics` | `std_msgs/msg/Float64MultiArray` | 仅阶段 5 订阅；`size >= 35`，`data[0] == 1.0`，`data[20]` = 模式，`data[21..27]` = Kp，`data[28..34]` = Kd |

### 2.3 目标参数节点（`AsyncParametersClient`）

| 目标节点（自动附加 `ros_namespace` 前缀） | 读写参数 |
| --- | --- |
| `{left,right}_forward_position_controller` | `control_mode`（读）、`kp_joint1..7`、`kd_joint1..7` |
| `{left,right}_cartesian_controller` | `control_mode`（读）、`kp_joint1..7`、`kd_joint1..7` |
| `{left,right}_mit_joint_trajectory_controller` | `kp_joint1..7`、`kd_joint1..7` |
| `{left,right}_mit_cartesian_trajectory_controller` | `kp_joint1..7`、`kd_joint1..7` |
| `openarmx_{left,right}_hardware_params` | `kp_joint1..7`、`kd_joint1..7`（旧版/APT 回退） |
| `openarmx_{left,right}_gripper_hardware_params` | `kp_joint8`、`kd_joint8` |

## 3. 电机限值、标称值与持久化键

| 关节 | 电机型号 | 硬件 Kp 范围 | 硬件 Kd 范围 | 100% 标称 Kp | 100% 标称 Kd |
| --- | --- | --- | --- | --- | --- |
| J1–J2 | `OB04` | `0.0–5000.0` | `0.0–100.0` | `150.0` | `15.0` |
| J3 | `OB03` | `0.0–5000.0` | `0.0–100.0` | `150.0` | `20.0` |
| J4 | `OB03` | `0.0–5000.0` | `0.0–100.0` | `150.0` | `15.0` |
| J5–J7 | `OB00` | `0.0–500.0` | `0.0–5.0` | `50.0` | `2.5` |
| J8（夹爪） | `OB00` | `0.0–500.0` | `0.0–5.0` | `50.0` | `2.5` |

目标值按 `clamp(nominal[i] * pct / 100.0, hw_min, hw_max)` 计算。

**RViz 持久化键**：`kp_scale_pct`、`kd_scale_pct`、`gripper_kp_scale_pct`、`gripper_kd_scale_pct`、`control_mode`、`ros_namespace`。

## 4. 辅助程序与自动化测试

- **安装的可执行探针**：`legacy_panel_probe`（安装至 `lib/openarmx_kp_kd_panel/legacy_panel_probe`）。
- **CTest 用例（`BUILD_TESTING=ON`）**：
  - `mit_mode_gate`（`mode_gate_probe`，`ROS_DOMAIN_ID=216`，`QT_QPA_PLATFORM=offscreen`）：验证 MIT/CSP/Speed 门控、恢复、控制器非活动/冲突、诊断超时与控制器管理器断连。
  - `legacy_gain_routes`（`legacy_panel_probe`，`ROS_DOMAIN_ID=217`，`QT_QPA_PLATFORM=offscreen`）：验证 100% 默认值、增强 MIT 路由与解耦 J8、CSP 锁定、MIT 全覆盖提示、混合 Cartesian+FPC、命名空间回退及异常拦截。
  - `ament_lint_auto`（已关闭 `copyright`、`cpplint`、`uncrustify`）。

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
