# openarmx_gripper_panel — 技术详解

[English Reference](REFERENCE.md) | [功能包简介 (CN)](README_CN.md) | [Package Overview (EN)](README.md)

**版本**：`V6.1`

## 1. 核心架构与运行机制

`openarmx_gripper_panel` 实现了继承自 `rviz_common::Panel` 的插件类 `openarmx_gripper_panel::GripperPanel`（版本 `V6.1`，构建类型 `ament_cmake`，许可证 `CC-BY-NC-SA-4.0`）。

### 1.1 插件与执行模型

- **插件导出**：通过 `plugins/plugin_description.xml` 导出库 `openarmx_gripper_panel`，插件类名 `openarmx_gripper_panel/GripperPanel`。
- **内部 ROS 2 节点**：面板持有独立节点 `rclcpp::Node("gripper_panel_node")`，由 20 Hz Qt 定时器（`ros_timer_`，50 ms）驱动 `SingleThreadedExecutor`。
- **状态轮询**：2 Hz 定时器（`status_timer_`，500 ms，启动后 250 ms 执行首次探测）持续刷新左右两侧后端连接状态。

### 1.2 单侧后端探测优先级（`detectSideMode`）

面板对左、右两侧分别按以下优先级判定控制链路：

1. **Action 模式（优先）**：对应侧 `{left,right}_gripper_controller/gripper_cmd` Action 服务在线时选用。
2. **Topic 模式（自动回退）**：Action 服务离线时，按顺序选择首个订阅数 `get_subscription_count() > 0` 的话题：
   - 首选话题：`{left,right}_gripper_controller/commands`
   - 次选话题：`{left,right}_gripper_forward_position_controller/commands`
3. **未连接（`None`）**：Action 服务与话题订阅者均不可用。

### 1.3 下发安全与超时机制

- 若任一目标侧处于 `None` 状态（双夹爪模式要求两侧均在线），面板拦截执行并显示红色错误提示。
- 双夹爪 Action 模式下，面板连续调用 `right_gripper_client_->async_send_goal` 与 `left_gripper_client_->async_send_goal`，不引入人为延时。
- Action 执行期间置位 `command_in_flight_ = true`（禁用应用按钮），并通过递增 `command_generation_` 令牌忽略过期异步回调。
- 每次 Action 下发均启动 **8000 ms** 单次超时保护定时器；超时未收到结果时自动解锁按钮并提示告警。

## 2. ROS 2 接口详解

### 2.1 调用的 Action

| Action 名称 | Action 类型 | Goal 字段 |
| --- | --- | --- |
| `left_gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand` | `command.position = slider_mm / 1000.0`、`command.max_effort = 10.0` |
| `right_gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand` | `command.position = slider_mm / 1000.0`、`command.max_effort = 10.0` |

### 2.2 发布的话题（Topic 回退模式）

| 话题名称 | 消息类型 | QoS 配置 | 载荷 |
| --- | --- | --- | --- |
| `left_gripper_controller/commands` | `std_msgs/msg/Float64MultiArray` | `rclcpp::QoS(1)` | 单元素数组 `[position_m]`（首选回退） |
| `right_gripper_controller/commands` | `std_msgs/msg/Float64MultiArray` | `rclcpp::QoS(1)` | 单元素数组 `[position_m]`（首选回退） |
| `left_gripper_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | `rclcpp::QoS(1)` | 单元素数组 `[position_m]`（次选回退） |
| `right_gripper_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | `rclcpp::QoS(1)` | 单元素数组 `[position_m]`（次选回退） |

本包不订阅话题，也不调用服务或读取 ROS 参数。

## 3. 内部常量与持久化配置

| 常量 / 键名 | 数值 | 说明 |
| --- | --- | --- |
| `GRIPPER_CLOSED` | `0.0 m`（`0 mm`） | 关闭预设 |
| `GRIPPER_HALF` | `0.022 m`（`22 mm`） | 半开预设 |
| `GRIPPER_OPEN` | `0.044 m`（`44 mm`） | 打开预设 |
| `SLIDER_MAX` | `44`（`mm`） | 滑块上限 |
| Action `max_effort` | `10.0` | `GripperCommand` 固定最大力限值 |
| `ros_timer_` / `status_timer_` | `50 ms` / `500 ms` | 执行器轮询与后端探测周期 |
| Action 超时阈值 | `8000 ms` | 防止 Action 无响应导致界面锁定 |
| RViz 配置键 | `gripper_selection` | 持久化目标索引（`0`=左、`1`=右、`2`=双） |

## 4. 构建与测试

- **测试配置**：启用 `BUILD_TESTING` 时执行 `ament_lint_auto`（已关闭 `copyright`、`cpplint`、`uncrustify` 规则），无独立单元测试用例。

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
