# openarmx_gripper_panel

[English](README.md) | [技术详解 (CN)](REFERENCE_CN.md) | [Technical Reference (EN)](REFERENCE.md)

**版本**：`V6.1`

## 功能包简介

`openarmx_gripper_panel` 是面向 OpenArmX 夹爪控制的 RViz2 面板插件（`openarmx_gripper_panel/GripperPanel`），支持左夹爪、右夹爪及双夹爪同步开合控制（`0–44 mm`）。面板按侧自动探测控制后端：优先连接 `GripperCommand` Action 服务，未就绪时自动回退至 `Float64MultiArray` 指令话题。

## 核心特性

- 可与同机新版 Web GUI 同时打开。调整滑块和预选开度不会占用夹爪。点击“应用”时若目标夹爪正被占用，面板将提示重试，双夹爪指令也不会部分执行。
- **灵活的目标选择**：支持`左夹爪`、`右夹爪`与`双夹爪 (同步)`（默认），并将选择持久化至 `.rviz` 配置文件。
- **双后端自动探测**：以 2 Hz 频率分别检测左右两侧后端状态，优先采用 `control_msgs/action/GripperCommand`；若 Action 服务未在线且对应话题存在订阅者，则自动回退为话题下发。
- **预选后确认执行**：快捷预设按钮（`关闭 0mm`、`半开 22mm`、`打开 44mm`）与滑块仅用于设定目标开度，点击`应用 - 执行命令`后才正式下发。
- **在途互斥与超时保护**：Action 执行期间自动禁用按钮以防止并发冲突，若 8 秒内未收到执行结果则自动解锁并给出告警提示。

## 快速开始

### 1. 编译

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to openarmx_gripper_panel --parallel-workers 2
source install/setup.bash
```

### 2. 前置条件

启动 OpenArmX 底层 bringup 或 MoveIt 环境，确保 `{left,right}_gripper_controller`（Action 或 Topic 模式）或 `{left,right}_gripper_forward_position_controller` 处于活动状态。

### 3. 在 RViz2 中加载

1. 启动 RViz2。
2. 点击 **Panels → Add New Panel**。
3. 选择 **`openarmx_gripper_panel/GripperPanel`** 并点击 **OK**。
4. 确认状态栏显示目标侧已连接，设定目标开度后点击`应用 - 执行命令`。

## 关键控件与默认配置

| 控件 / 参数 | 取值范围 / 选项 | 默认值 | 说明 |
| --- | --- | --- | --- |
| 夹爪选择 | `左夹爪` / `右夹爪` / `双夹爪 (同步)` | `双夹爪 (同步)` | 控制目标；持久化键为 `gripper_selection` |
| 开度滑块 | `0–44 mm`（`0.000–0.044 m`） | `0 mm` | 目标手指张开宽度 |
| 快捷预设 | `0 mm` / `22 mm` / `44 mm` | — | 仅预选滑块数值，不立即下发指令 |
| 应用按钮 | Action / Topic 下发 | — | 发送目标开度（Action 默认 `max_effort = 10.0`） |

关于完整 Action / Topic 接口、后端优先级判定及超时状态机，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
