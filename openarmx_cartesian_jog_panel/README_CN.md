# openarmx_cartesian_jog_panel

[English](README.md) | [技术详解 (CN)](REFERENCE_CN.md) | [Technical Reference (EN)](REFERENCE.md)

**版本**：`V6.1`

## 功能包简介

`openarmx_cartesian_jog_panel` 是面向 OpenArmX 机械臂的 RViz2 六自由度笛卡尔按住点动（XYZ 平移 / RPY 旋转）插件（`openarmx_cartesian_jog_panel/CartesianJogPanel`）。面板直接连接 250 Hz 实时笛卡尔控制器（`left_cartesian_controller` / `right_cartesian_controller`），原生适配四合一控制器 Mux 待机自动切换机制，内置 Base/Tool 坐标系 3D 标注与基于实时诊断的限位阻塞保护。

## 核心特性

- 可与同机新版 Web GUI 同时打开。网页正在向所选臂发送笛卡尔指令时，点动按钮会禁用并显示占用来源。释放后需重新按下。
- **直连实时笛卡尔控制**：以 200 Hz 频率直接向 `{left,right}_cartesian_controller/target_pose` 发布 `PoseStamped` 目标位姿，无需外置 VR/IK 节点中转。
- **四合一 Mux 无缝联动**：自动识别控制器 `Active` 与 `StandbyMux`（`<side>_controller_mux` 在线且笛卡尔控制器待机）状态，并在 `StandbyMux ↔ Active` 切换过程中保持当前点动会话不断开。
- **Base / Tool 双参考系点动与可视化**：支持按基坐标系或工具坐标系点动，允许自定义 Base/Tool TF 名称，并自动管理 RViz `MarkerArray` 显示项（`"Cartesian Jog Frames"`）。
- **实时诊断阻塞保护**：订阅 `<side>_cartesian_controller/diagnostics`，在控制器受限/阻塞时自动停止点动并在当前位姿 1 mm 邻域内锁存受阻方向，防止持续顶撞限位。
- **RViz 配置持久化**：自动保存目标臂、坐标系名称、线/角速度以及坐标系可视化开关。

## 快速开始

### 1. 编译

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to openarmx_cartesian_jog_panel --parallel-workers 2
source install/setup.bash
```

### 2. 前置条件

启动 OpenArmX 控制栈，确保 `{left,right}_cartesian_controller` 已激活，或已启动四合一统一模式（`{left,right}_controller_mux` 在线，支持按需切换激活）。

### 3. 在 RViz2 中加载

1. 启动 RViz2。
2. 点击 **Panels → Add New Panel**。
3. 选择 **`openarmx_cartesian_jog_panel/CartesianJogPanel`** 并点击 **OK**。
4. 确认后端状态为 `Active` 或 `StandbyMux`，检查坐标系与点动速度后，按住 ±X/±Y/±Z/±R/±P/±Yaw 按钮即可连续点动。

## 关键控件与默认配置

| 控件 / 参数 | 取值范围 / 选项 | 默认值 | 说明 |
| --- | --- | --- | --- |
| 目标臂 | `left` / `right` | `left` | 选择待控制的机械臂侧 |
| Base 坐标系 | 可编辑（`openarmx_body_link0`、`world` 等） | `openarmx_body_link0` | 位姿显示与 Base 模式点动参考系 |
| Tool 坐标系 | 可编辑（`openarmx_<side>_link7_pico`、`openarmx_<side>_hand_tcp` 等） | `openarmx_<side>_link7_pico` | 跟踪的末端坐标系，自动折算至控制器末端 |
| 点动参考模式 | `Base Frame` / `Tool Frame` | `Base Frame` | 选择 XYZ/RPY 增量所对应的坐标系 |
| 线速度 | `0.1–50.0 mm/s` | `2.0 mm/s` | 平移点动速度 |
| 角速度 | `0.1–45.0 deg/s` | `2.0 deg/s` | 旋转点动速度 |

关于双节点线程架构、TF 快照变换公式、阻塞诊断策略与完整 ROS 2 接口，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
