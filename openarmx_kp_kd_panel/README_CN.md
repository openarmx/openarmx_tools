# openarmx_kp_kd_panel

[English](README.md) | [技术详解 (CN)](REFERENCE_CN.md) | [Technical Reference (EN)](REFERENCE.md)

**版本**：`V6.1`

## 功能包简介

`openarmx_kp_kd_panel` 是面向 OpenArmX 机械臂（J1–J7）与解耦夹爪（J8）的 RViz2 运行时 MIT 刚度（`Kp`）与阻尼（`Kd`）比例调节插件（`openarmx_kp_kd_panel/KpKdPanel`）。面板内置严格的 MIT 模式安全门控、多阶段原子参数写入与回读校验，以及实时控制器诊断核对；所有调节均为运行时生效，**不会写入电机 Flash**。

## 核心特性

- **单页百分比滑块界面**：独立提供机械臂 KP（`0–250%`）、机械臂 KD（`0–200%`）、夹爪 KP（`0–250%`）与夹爪 KD（`0–200%`）滑块，配备一键`恢复默认`与实时关节映射值显示。
- **与启动默认完全一致的 100% 标称基准**：
  - **机械臂 J1–J4（`OB04` / `OB03`）**：`Kp = 150.0`；`Kd = 15.0`（J1/J2/J4）、`20.0`（J3）。
  - **机械臂 J5–J7（`OB00`）**：`Kp = 50.0`；`Kd = 2.5`。
  - **夹爪 J8（`OB00`）**：`Kp = 50.0`；`Kd = 2.5`。
- **严格 MIT 模式门控（`MitModeMonitor`）**：持续监控 `controller_manager/list_controllers` 与硬件/控制器诊断数据；检测到 CSP、Speed、控制器冲突或数据过期时，自动禁用全部控件并展示琥珀色横幅提示。
- **多控制器自动路由与同步**：自动识别增强型 MIT 控制器与旧版硬件参数节点，同步写入 `{left,right}_forward_position_controller`、`{left,right}_cartesian_controller`、`{left,right}_mit_joint_trajectory_controller`、`{left,right}_mit_cartesian_trajectory_controller` 以及独立的 `openarmx_{left,right}_gripper_hardware_params`。
- **命名空间支持与配置持久化**：支持自定义 ROS 命名空间，并在 `.rviz` 中持久化目标臂选择、滑块百分比与命名空间。

## 快速开始

### 1. 编译

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select openarmx_kp_kd_panel --parallel-workers 2
source install/setup.bash
```

### 2. 前置条件

以 **MIT** 模式启动 OpenArmX 控制栈。在 CSP 或 Speed 模式下，面板会自动保持只读锁定状态。

### 3. 在 RViz2 中加载

1. 启动 RViz2。
2. 点击 **Panels → Add New Panel**。
3. 选择 **`openarmx_kp_kd_panel/KpKdPanel`** 并点击 **OK**。
4. 确认模式横幅提示当前允许 MIT 调节，选择`右臂`、`左臂`或`双臂`，拖动滑块后点击`应用KP/KD到所有关节`。

## 关键控件与 100% 标称值一览

| 控件 / 参数 | 取值范围 / 选项 | 默认值 | 100% 标称映射值 |
| --- | --- | --- | --- |
| 目标机械臂 | `右臂` / `左臂` / `双臂` | `双臂` | — |
| ROS 命名空间 | 可选前缀字符串 | 空 | 应用于控制器管理器、参数客户端与诊断话题 |
| 臂部 KP | `0–250%` | `100%` | J1–J4：`150.0`（`OB04`/`OB03`），J5–J7：`50.0`（`OB00`） |
| 臂部 KD | `0–200%` | `100%` | J1/J2/J4：`15.0`，J3：`20.0`，J5–J7：`2.5` |
| 夹爪 KP | `0–250%` | `100%` | J8：`50.0`（`OB00`） |
| 夹爪 KD | `0–200%` | `100%` | J8：`2.5`（`OB00`） |

关于 MIT 模式门控规则、五阶段原子下发状态机、ROS 2 接口明细及自动化测试，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
