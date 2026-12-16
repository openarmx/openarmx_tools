# openarmx_repeatability_panel

[English](README.md) | [技术详解 (CN)](REFERENCE_CN.md) | [Technical Reference (EN)](REFERENCE.md)

**版本**：`V6.1`

## 功能包简介

`openarmx_repeatability_panel` 是面向 OpenArmX（J1–J7，兼容双臂及独立单臂 URDF）的 RViz2 关节空间点位录制、多轮循环重复精度测试与实验 CSV 导出插件（`openarmx_repeatability_panel/RepeatabilityPanel`）。面板向关节轨迹控制器发送经五次多项式峰值速度/加速度校验的两点 `FollowJointTrajectory` 目标，并全程实施静止校验、URDF 软硬限位检查与分臂扭矩保护联锁。

## 核心特性

- **点位录制与管理**：通过静止窗口校验（`>= 95% settling_s` 内各轴最大摆幅 `<= 0.05°`）后采集当前 J1–J7 实测姿态；提供独立的`当前位置另存`、`运动到点`、`重命名`、`更新姿态`、`删除`按钮（点击点位仅选中，点击`运动到点`并确认后才开始运动）。
- **自动化多轮流程**：支持编排`移动 / 等待`步骤序列与重复次数（`1–10000`），提供进度条、步间稳定等待以及仅取消面板自身目标句柄的安全停止机制。
- **完备运动学与安全门控**：执行 URDF 软硬限位求交、五次多项式峰值速度与加速度校验（超限时直接拒绝，绝不静默拉长时长）、状态新鲜度检查、在途看门狗及单臂隔离扭矩保护联锁。
- **原子化 YAML 与 CSV 记录**：自动保存点位/序列至 `~/.config/openarmx/repeatability/repeatability_panel.yaml`，并将每次运动的目标值、实测值、误差与结果追加写入 `repeatability_panel_log.csv`，支持一键导出。
- **开箱即用 RViz 布局**：随包安装 `config/repeatability.rviz`，预置 `RobotModel` 与 `RepeatabilityPanel`。

## 快速开始

### 1. 编译

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select openarmx_repeatability_panel --parallel-workers 2
source install/setup.bash
```

### 2. 使用预置布局启动 RViz2

```bash
rviz2 -d "$(ros2 pkg prefix openarmx_repeatability_panel)/share/openarmx_repeatability_panel/config/repeatability.rviz"
```

或在现有 RViz2 中通过 **Panels → Add New Panel** 手动添加 **`openarmx_repeatability_panel/RepeatabilityPanel`**。

## 关键参数与默认配置

| 参数名 | 取值范围 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `default_duration_s` | `0.1–600 s` | `5.0 s` | 新增移动步骤的默认时长 |
| `state_timeout_s` | `0.1–10 s` | `1.0 s` | `/joint_states` 允许的最大延迟 |
| `velocity_limit` | `0.001–3.0 rad/s` | `1.0 rad/s` | 五次多项式峰值关节速度上限（与 URDF 限速取交） |
| `acceleration_limit` | `0.001–10.0 rad/s²` | `1.0 rad/s²` | 五次多项式峰值关节加速度上限 |
| `settling_s` | `0.1–5.0 s` | `0.5 s` | 静止判定窗口与步间稳定等待时长 |
| `repeat_count` | `1–10000` | `1` | 自动化序列重复次数 |

关于五次多项式约束公式、YAML/CSV 数据结构、ROS 2 接口与 17 项 GTest 测试说明，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
