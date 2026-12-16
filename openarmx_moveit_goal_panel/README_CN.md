# openarmx_moveit_goal_panel

[English](README.md) | [技术详解 (CN)](REFERENCE_CN.md) | [Technical Reference (EN)](REFERENCE.md)

**版本**：`V6.1`

## 功能包简介

`openarmx_moveit_goal_panel` 是面向 OpenArmX 的 MoveIt 2 命名目标规划执行、起点容差在线调节与左右臂独立随机连续测试 RViz2 面板插件（`openarmx_moveit_goal_panel/GoalPanel`）。面板动态读取 `move_group` 发布的 SRDF 命名姿态，并在规划、弹窗确认及轨迹执行全流程实施单臂隔离的扭矩保护安全联锁。

## 核心特性

- **动态加载 SRDF 命名目标**：自动从 `move_group` 读取 `robot_description_semantic` 与 `robot_description`，严格校验并展示 `left_arm` / `right_arm` 的 7 自由度 `<group_state>` 按钮。
- **规划与执行两阶段解耦**：先以 `plan_only = true` 调用 `move_action`（支持 `0.01–1.00` 速度/加速度比例，默认 `0.10`），规划成功后再发送至 `execute_trajectory` 执行。
- **左右臂独立随机连续测试**：左右臂分别配备启停按钮与目标集合选择弹窗（`⚙`）；双臂同时开启时共享 MoveIt 通道交替执行，动作间隔 600 ms，启动前强制弹出警告确认。
- **起点容差热调**：在线读取并原子写入 `/moveit_simple_controller_manager` 的 `trajectory_execution.allowed_start_tolerance`（`0.01°–5.00°`，默认 `0.02 rad ≈ 1.146°`）并执行回读校验。
- **全局停止与扭矩保护联锁**：红色全局停止按钮可立即取消规划/执行并持续发布 `trajectory_execution_event="stop"`；任一侧扭矩保护触发后即刻拦截或中止该臂动作，且保护恢复 `READY` 后绝不自动续跑。

## 快速开始

### 1. 编译

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select openarmx_moveit_goal_panel --parallel-workers 2
source install/setup.bash
```

### 2. 前置条件

启动 `openarmx_bimanual_moveit_config`（仿真或真机），确保 `move_group`、`move_action`、`execute_trajectory` 及 `moveit_simple_controller_manager` 均已在线。

### 3. 在 RViz2 中加载

1. 启动 RViz2。
2. 点击 **Panels → Add New Panel**。
3. 选择 **`openarmx_moveit_goal_panel/GoalPanel`** 并点击 **OK**。
4. 待命名目标加载完成并确认速度/加速度比例后，即可点击单次目标按钮或启动随机连续测试。

## 关键控件与默认配置

| 控件 / 参数 | 取值范围 / 选项 | 默认值 | `.rviz` 持久化 |
| --- | --- | --- | --- |
| 速度比例 | `0.01–1.00` | `0.10` | 是（`VelocityScale`） |
| 加速度比例 | `0.01–1.00` | `0.10` | 是（`AccelerationScale`） |
| 起点容差 | `0.01°–5.00°` | `0.02 rad`（`≈ 1.146°`） | 否（实时读写控制器管理器参数） |
| 随机测试目标集 | 左右臂独立多选（`⚙`） | 全部已加载目标 | 是（`LeftRandomTargets`、`RightRandomTargets`） |

关于 MoveIt Action 约束细节、扭矩保护代次联锁、完整 ROS 2 接口与 20 项自动化测试（19 GTest + 1 pytest），请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
