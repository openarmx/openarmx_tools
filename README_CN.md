# openarmx_tools

[English](README.md)

**版本**：`V6.1`

## 功能包集合简介

`openarmx_tools` 是 **OpenArmX V6.1** 双臂机械臂平台的官方 RViz2 可视化面板与命令行工具集合，共包含 12 个独立 ROS 2 功能包，覆盖关节/夹爪/笛卡尔交互控制、MIT 增益在线调节、电机健康与力矩保护监控、MoveIt 目标验证、关节重复精度测试以及轨迹示教回放等完整工程场景。

> **前置条件**：使用本仓库任意工具前，请先确认机器人底层控制栈（`openarmx_bringup` 或 `openarmx_bimanual_moveit_config`）已正常启动。

## 子包一览

### 一、交互控制类面板

| 功能包 | 形态 | 核心功能 | 文档入口 |
| --- | --- | --- | --- |
| `openarmx_joint_slider_panel` | RViz2 面板 | 双臂 7 轴 + 夹爪 / O6 灵巧手关节滑块控制，支持 50 Hz 分段步进与 KDL 实时 TF 预览 | [中文](openarmx_joint_slider_panel/README_CN.md) · [EN](openarmx_joint_slider_panel/README.md) · [详解](openarmx_joint_slider_panel/REFERENCE_CN.md) · [Ref](openarmx_joint_slider_panel/REFERENCE.md) |
| `openarmx_gripper_panel` | RViz2 面板 | 左/右/双夹爪同步开合控制（`0–44 mm`），支持 Action 与 Topic 双后端自动回退 | [中文](openarmx_gripper_panel/README_CN.md) · [EN](openarmx_gripper_panel/README.md) · [详解](openarmx_gripper_panel/REFERENCE_CN.md) · [Ref](openarmx_gripper_panel/REFERENCE.md) |
| `openarmx_kp_kd_panel` | RViz2 面板 | 臂部与夹爪 MIT `Kp`/`Kd` 运行时比例调节，具备严格 MIT 模式门控、原子写入与实时诊断校验 | [中文](openarmx_kp_kd_panel/README_CN.md) · [EN](openarmx_kp_kd_panel/README.md) · [详解](openarmx_kp_kd_panel/REFERENCE_CN.md) · [Ref](openarmx_kp_kd_panel/REFERENCE.md) |
| `openarmx_ik_control_panel` | RViz2 面板 | VR 遥操作 IK 强制使能状态锁存切换（`/openarmx_teleop_vr/ik_enable_override`），启动强制为 OFF | [中文](openarmx_ik_control_panel/README_CN.md) · [EN](openarmx_ik_control_panel/README.md) · [详解](openarmx_ik_control_panel/REFERENCE_CN.md) · [Ref](openarmx_ik_control_panel/REFERENCE.md) |

**`openarmx_joint_slider_panel` 演示**

<img src="./assets/openarmx_joint_slider_panel.gif" alt="openarmx_joint_slider_panel 演示" width="720" />

**`openarmx_gripper_panel` 演示**

<img src="./assets/openarmx_gripper_panel.gif" alt="openarmx_gripper_panel 演示" width="720" />

**`openarmx_kp_kd_panel` 演示**

<img src="./assets/openarmx_kp_kd_panel.gif" alt="openarmx_kp_kd_panel 演示" width="720" />

### 二、笛卡尔点动与轨迹工具集

| 功能包 | 形态 | 核心功能 | 文档入口 |
| --- | --- | --- | --- |
| `openarmx_cartesian_jog_panel` | RViz2 面板 | 6 自由度 XYZ/RPY 按住点动面板，直连 250 Hz 实时笛卡尔控制器，兼容四合一 Mux 待机切换与阻塞保护 | [中文](openarmx_cartesian_jog_panel/README_CN.md) · [EN](openarmx_cartesian_jog_panel/README.md) · [详解](openarmx_cartesian_jog_panel/REFERENCE_CN.md) · [Ref](openarmx_cartesian_jog_panel/REFERENCE.md) |
| `openarmx_cartesian_trajectory/` | 统一套件（含 3 子包） | 统一归档 `openarmx_cartesian_trajectory_panel`（单/双臂航点面板）、`openarmx_cartesian_trajectory_adapter`（KDL/Pinocchio 约束 CLIK 适配器）与 `openarmx_cartesian_trajectory_action`（轻量 CTC Action 封装） | [中文](openarmx_cartesian_trajectory/README_CN.md) · [EN](openarmx_cartesian_trajectory/README.md) · [详解](openarmx_cartesian_trajectory/REFERENCE_CN.md) · [Ref](openarmx_cartesian_trajectory/REFERENCE.md) |

### 三、状态监控、自动化测试与示教工具

| 功能包 | 形态 | 核心功能 | 文档入口 |
| --- | --- | --- | --- |
| `openarmx_motor_load_panel` | RViz2 面板 / 独立程序 | 双臂 16 电机（`OB04`/`OB03`/`OB00`）实时力矩负载、温度、故障码解码、扭矩保护、解耦夹爪/裸法兰状态及单轴重启与双臂恢复控制 | [中文](openarmx_motor_load_panel/README_CN.md) · [EN](openarmx_motor_load_panel/README.md) · [详解](openarmx_motor_load_panel/REFERENCE_CN.md) · [Ref](openarmx_motor_load_panel/REFERENCE.md) |
| `openarmx_moveit_goal_panel` | RViz2 面板 | 动态加载 SRDF 命名目标规划执行、起点容差热调、左右臂独立随机连续测试及扭矩保护联锁 | [中文](openarmx_moveit_goal_panel/README_CN.md) · [EN](openarmx_moveit_goal_panel/README.md) · [详解](openarmx_moveit_goal_panel/REFERENCE_CN.md) · [Ref](openarmx_moveit_goal_panel/REFERENCE.md) |
| `openarmx_repeatability_panel` | RViz2 面板 | 关节空间点位录制、多轮自动化序列执行、五次多项式速度/加速度与静止校验、扭矩保护联锁及 CSV 实验数据导出 | [中文](openarmx_repeatability_panel/README_CN.md) · [EN](openarmx_repeatability_panel/README.md) · [详解](openarmx_repeatability_panel/REFERENCE_CN.md) · [Ref](openarmx_repeatability_panel/REFERENCE.md) |
| `openarmx_teach` | Python 命令行 | 终端 YAML 轨迹录制（`record_joint_states_always`）与双臂/多机并发回放（`play_joint_trajectory`） | [中文](openarmx_teach/README_CN.md) · [EN](openarmx_teach/README.md) · [详解](openarmx_teach/REFERENCE_CN.md) · [Ref](openarmx_teach/REFERENCE.md) |

**`openarmx_teach` 演示**

<img src="./assets/openarmx_teach.gif" alt="openarmx_teach 演示" width="420" />

## 快速编译

在工作空间根目录一次性编译全部 12 个功能包：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select \
  openarmx_joint_slider_panel \
  openarmx_gripper_panel \
  openarmx_kp_kd_panel \
  openarmx_ik_control_panel \
  openarmx_cartesian_jog_panel \
  openarmx_cartesian_trajectory_action \
  openarmx_cartesian_trajectory_adapter \
  openarmx_cartesian_trajectory_panel \
  openarmx_motor_load_panel \
  openarmx_moveit_goal_panel \
  openarmx_repeatability_panel \
  openarmx_teach \
  --parallel-workers 2
source install/setup.bash
```

## 推荐实机联调顺序

1. 启动机器人底层控制栈（`openarmx_bringup` 或 `openarmx_bimanual_moveit_config`）。
2. 启动 `openarmx_motor_load_panel`（或独立程序 `motor_load_monitor`），确认双臂电机在线状态、温度与扭矩保护状态正常。
3. 在 MIT 模式下，如确需在线调整刚度与阻尼，使用 `openarmx_kp_kd_panel` 按比例设置并核对回读。
4. 使用 `openarmx_joint_slider_panel`、`openarmx_gripper_panel`、`openarmx_cartesian_jog_panel` 或 `openarmx_cartesian_trajectory_panel` 进行关节与笛卡尔运动联调。
5. 使用 `openarmx_moveit_goal_panel`、`openarmx_repeatability_panel` 或 `openarmx_teach` 执行自动化测试与示教回放。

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
