# openarmx_motor_load_panel

[English](README.md) | [技术详解 (CN)](REFERENCE_CN.md) | [Technical Reference (EN)](REFERENCE.md)

**版本**：`V6.1`

## 功能包简介

`openarmx_motor_load_panel` 同时提供 RViz2 监控面板插件（`openarmx_motor_load_panel/MotorLoadPanel`）与独立桌面监控程序（`motor_load_monitor`），用于实时监视 OpenArmX 双臂全部 16 台电机（左/右臂 J1–J7 及 J8 夹爪）的力矩负载、温度、故障码、扭矩保护状态，并支持经安全确认的单轴重启与双臂恢复控制。

## 核心特性

- **16 电机实时负载条与温度监视**：按 OpenArmX 真实电机规格渲染实时力矩进度条——`OB04`（J1–J2：额定 `40 N·m` / 峰值 `120 N·m`）、`OB03`（J3–J4：额定 `20 N·m` / 峰值 `60 N·m`）、`OB00`（J5–J7 与 J8 夹爪：额定 `5 N·m` / 峰值 `14 N·m`），同步记录本次会话峰值与电机温度。
- **故障位解码与常驻安全横幅**：解析 11 项电机底层故障位（过温、驱动芯片、欠/过压、A/B/C 相过流、编码器未标定、硬件识别、位置初始化、堵转/过载），并在面板顶部固定显示故障暂停横幅与扭矩保护横幅。
- **解耦夹爪与裸法兰自适应**：原生接入独立夹爪遥测（`gripper_telemetry`、v2 `motor_health`、`运行 (CSP)` 状态），在无夹爪工况下自动识别并标注为`未装配 / 裸法兰`（不误报故障）。
- **单轴重启与双臂恢复控制**：支持带二次确认弹窗的单轴`重启`（`CLEAR_AND_ENABLE`，J8 自动优先路由至夹爪硬件恢复服务）与全局`恢复双臂控制`（`REARM_CONTROL`）；发生 `CAN_TX_FAILED` 传输故障时自动锁定恢复操作并提示重启控制栈。

## 快速开始

### 1. 编译

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select openarmx_motor_load_panel --parallel-workers 2
source install/setup.bash
```

### 2. 以独立桌面程序运行

```bash
ros2 run openarmx_motor_load_panel motor_load_monitor
```

### 3. 或在 RViz2 中加载

1. 启动 RViz2。
2. 点击 **Panels → Add New Panel**。
3. 选择 **`openarmx_motor_load_panel/MotorLoadPanel`** 并点击 **OK**。
4. 如需自定义命名空间或 5 个主遥测话题，点击右上角齿轮按钮（`⚙`）配置，其余故障/健康/扭矩保护与恢复服务地址由左右电机话题前缀自动推导。

## 电机规格与颜色阈值一览

| 关节 | 电机型号 | 额定力矩 | 峰值力矩 | 负载条颜色规则 |
| --- | --- | --- | --- | --- |
| J1–J2 | `OB04` | `40.0 N·m` | `120.0 N·m` | 绿 `<= 额定`、琥珀 `<= 85% 峰值`、红 `> 85% 峰值` |
| J3–J4 | `OB03` | `20.0 N·m` | `60.0 N·m` | 绿 `<= 额定`、琥珀 `<= 85% 峰值`、红 `> 85% 峰值` |
| J5–J7、J8 | `OB00` | `5.0 N·m` | `14.0 N·m` | 绿 `<= 额定`、琥珀 `<= 85% 峰值`、红 `> 85% 峰值` |

完整的遥测报文格式、故障位表、扭矩保护与恢复联锁逻辑以及 14 项自动化 GTest 用例请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
