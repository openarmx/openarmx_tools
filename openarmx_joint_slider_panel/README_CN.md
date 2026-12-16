# openarmx_joint_slider_panel

[English](README.md) | [技术详解 (CN)](REFERENCE_CN.md) | [Technical Reference (EN)](REFERENCE.md)

**版本**：`V6.1`

## 功能包简介

`openarmx_joint_slider_panel` 是面向 OpenArmX 双臂机械臂的 RViz2 关节空间滑块控制插件（`openarmx_joint_slider_panel/JointSliderPanel`）。该面板同时支持**夹爪模式**（单侧 7 轴臂 + 1 轴夹爪）与 **O6 灵巧手模式**（单侧 7 轴臂 + 6 自由度 O6 手），内置后台分段步进执行、快捷预设姿态及基于 KDL 的实时 TF 预览功能。

## 核心特性

- **双末端模式切换**：支持在`夹爪模式`（每侧 8 轴）与`手部模式 (O6)`（每侧 7 轴臂 + 6 轴 O6 手）间即时切换。
- **后台分段步进控制**：50 Hz 后台工作线程按单周期最大步长（关节 `1–200 mrad/cycle`、夹爪 `0.1–10.0 mm/cycle`）将发布目标平滑逼近滑块目标，降低大跨度拖动引发的阶跃冲击。
- **安全初始化与空闲同步**：在 `/joint_states` 提供全部必需关节反馈之前，不会发布任何臂部或夹爪指令；空闲状态下自动将滑块同步至实时关节状态。
- **预设姿态与实时预览**：提供 `Hands Up`、`Home 回零`、O6 `张开` / `握拳` 快捷按钮，并持续广播 `preview_<link>` 与 `preview_/<link>` KDL 预览 TF 树。
- **RViz 配置持久化**：自动在 `.rviz` 配置文件中保存并恢复末端模式及关节/夹爪步长。

## 快速开始

### 1. 编译

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select openarmx_joint_slider_panel --parallel-workers 2
source install/setup.bash
```

### 2. 前置条件

使用前请确认机器人底层已启动，且 `left_forward_position_controller` 与 `right_forward_position_controller` 处于激活状态。

> **注意**：本面板直接向 `{left,right}_forward_position_controller/commands` 发布位置指令，不校验当前控制器运行模式。操作滑块前，请确认前馈位置控制器处于位置控制模式（MIT 或 CSP）。

### 3. 在 RViz2 中加载

1. 启动 RViz2。
2. 点击顶部菜单 **Panels → Add New Panel**。
3. 选择 **`openarmx_joint_slider_panel/JointSliderPanel`** 并点击 **OK**。
4. 待状态栏确认已接收 `/joint_states` 并完成初始同步后，即可拖动滑块或点击预设按钮。

## 关键配置与控件一览

| 控件 / 参数 | 取值范围 / 选项 | 默认值 | 说明 |
| --- | --- | --- | --- |
| 末端执行器模式 | `夹爪模式` / `手部模式 (O6)` | `夹爪模式` | 切换 8 轴（臂+夹爪）或 7 轴臂 + 6 自由度 O6 手 |
| 左右臂关节滑块（J1–J7） | 从 URDF 自动读取（回退 `±3.141 rad`） | 同步 `/joint_states` | 界面以角度（°）显示，内部刻度精度 `0.001 rad` |
| 左右夹爪滑块 | `0–44 mm`（`0.000–0.044 m`） | 同步 `/joint_states` | 在 O6 手部模式下自动隐藏 |
| O6 灵巧手滑块（左右各 6 轴） | `0–255` | `0` | 调整或点击按钮后立即发布，不经分段步进 |
| 关节步长 | `1–200 mrad/cycle`（`0.001–0.200 rad`） | `10 mrad`（`0.010 rad`） | 50 Hz 工作线程单周期最大关节增量 |
| 夹爪步长 | `0.1–10.0 mm/cycle` | `1.0 mm` | 50 Hz 工作线程单周期最大夹爪增量 |
| 预设姿态 | `Hands Up` / `Home 回零` | — | `Hands Up`：双臂 J4 = `1.8 rad`、其余归零；`Home`：全归零 |

详细的 ROS 2 话题接口、URDF 获取机制、KDL 预览帧与线程架构请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
