# openarmx_jog_interlock — 技术详解

[English Reference](REFERENCE.md) | [功能包简介 (CN)](README_CN.md) | [Package Overview (EN)](README.md)

**版本**：`V6.1`

## 1. 核心架构与运行机制

`openarmx_jog_interlock` 构建为一个启用 `POSITION_INDEPENDENT_CODE` 的 C++17 静态库（`ament_cmake`，许可证 `CC-BY-NC-SA-4.0`），通过 `ament_export_targets(export_openarmx_jog_interlock HAS_LIBRARY_TARGET)` 导出供下游包链接。内部由两个解耦模块组成：

1. **通道控制权与占线互斥模块**（`channel.hpp` / `src/channel.cpp`）：针对单臂或单夹爪控制话题提供运行时互斥与抢占保护。
2. **笛卡尔点动数学模块**（`cartesian_jog.hpp`）：纯头文件实现的 6 自由度位姿增量积分工具。

### 1.1 本机原子占锁（Linux `AF_UNIX` 抽象域套接字）

- 每个 `Channel` 实例对应单条手臂上的一个指令通道，**构造时不申请锁**，仅在交互会话开始（`begin()`）时加锁。
- 锁键按 `ROS_DOMAIN_ID` 隔离，避免不同域之间互相干扰：
  - **笛卡尔位姿通道**：`openarmx.jog.<ROS_DOMAIN_ID><pose_topic_name>`
  - **夹爪通道**：`openarmx.jog.<ROS_DOMAIN_ID><node_namespace>/<side>_gripper`
- 调用 `begin()` 时，先检查是否存在远端占线；若空闲且本地尚未持锁，则创建 `SOCK_DGRAM | SOCK_CLOEXEC` 套接字并绑定至 Linux 抽象命名空间（`sun_path[0] == '\0'`）。
- 绑定由内核保证原子性：若本机已有其他进程占用该通道，`bind()` 返回 `EADDRINUSE`，`begin()` 返回 `Source::Local`；若套接字创建失败或锁键长度越界，则返回 `Source::Unavailable`。
- 调用 `end()`、析构 `~Channel()` 或进程异常崩溃退出时，内核立即回收抽象域地址，不在文件系统遗留任何锁文件。

### 1.2 被动话题监听与发布者来源识别

- 内部观测订阅使用 `rclcpp::QoS(1).best_effort()`，空闲期间绝不轮询 ROS 图拓扑。
- 收到每帧样本时提取 RMW `publisher_gid`：
  - 先与自身发布者 GID 比对（`rmw_compare_gids_equal`），自动忽略自身发出的消息；
  - 仅在首次遇到新 GID 时调用 `node.get_publishers_info_by_topic(topic)` 并缓存节点名；若 DDS 尚未完成节点发现（返回 `_NODE_NAME_UNKNOWN_`），会立即生效拦截，并以 `100 ms` 节流间隔重试解析。
- **四合一 Mux 重发滤除**：对 `PoseStamped` 通道，`publish()` 会将最近发送的 32 帧位姿写入环形缓存（`std::array<Pose, 32>`）。当四合一调度器 `<side>_controller_mux` 在切入控制器时补发同一帧最近位姿，若命中缓存则直接忽略，避免误判为外部抢占。
- **竞争来源分类**：
  - `web_gui_jog_worker`（兼容旧名 `vla_jog_worker`）→ `Source::Web`
  - `openarmx_cartesian_jog_panel_tf_node` 或 `gripper_panel_node` → `Source::Rviz`
  - 其他发布者（在既有占线窗口未过期时排除 `<side>_controller_mux`）→ `Source::Other`
- **占线窗口与中断锁存**：
  - 每次收到竞争样本会将活跃窗口延后至 `Clock::now() + 300ms`；
  - 若当前会话正持有本地锁（`fd >= 0`），会将 `interrupted` 置为 `true`。此后即使对方停止发消息，本端 `publish()` 仍持续返回 `false`，直到调用 `end()` 结束本次会话后才解除抑制。

### 1.3 笛卡尔点动增量积分（`cartesian_jog.hpp`）

- `Axes = std::array<double, 6>` 表示归一化六轴输入 `[X, Y, Z, Roll, Pitch, Yaw]`。
- `linearSpeed(int tenths_mm_s)` 将 `0.1 mm/s` 档位换算为 `m/s`（`* 0.0001`）。
- `angularSpeed(int tenths_deg_s)` 将 `0.1 deg/s` 档位换算为 `rad/s`（`* 0.1 * pi / 180`）。
- `tickSeconds(double elapsed)` 将单步积分周期限幅在 `[0.001, 0.050]` 秒范围内，防止卡顿后产生过大位姿步进。
- `integrate(tf2::Transform& target, const Axes& axes, bool tool_mode, double linear, double angular)`：
  - 构造平移增量向量 `(axes[0..2] * linear)`，并按 `X → Y → Z` 顺序合成非零旋转轴（`|amount| >= 1e-12`）的四元数 `rotation`；
  - **工具系模式（`tool_mode == true`）**：将平移量旋转至当前工具坐标系（`target.origin += quatRotate(q, translation)`），姿态右乘（`q * rotation`）；
  - **基座系模式（`tool_mode == false`）**：直接在基座坐标系累加平移（`target.origin += translation`），姿态绕当前工具原点左乘（`rotation * q`）；
  - 每步更新后对结果四元数归一化。

## 2. 公共 C++ API 与 ROS 2 接口详解

### 2.1 `openarmx_jog_interlock::Channel`

| 符号 | 签名 / 取值 | 说明 |
| --- | --- | --- |
| `Source` | `Idle`、`Web`、`Rviz`、`Other`、`Local`、`Unavailable` | 通道占线状态与加锁结果枚举 |
| 臂部构造 | `Channel(rclcpp::Node&, const std::string& side, rclcpp::Publisher<Pose>::SharedPtr)` | 仲裁笛卡尔点动通道，同时监听 `target_pose` / `target_twist` / `target_wrench` |
| 夹爪构造 | `Channel(rclcpp::Node&, const std::string& side, rclcpp::Publisher<Grip>::SharedPtr)` | 仲裁夹爪控制通道并监听对应夹爪命令话题 |
| `activity()` | `Source activity() const` | 查询当前活跃竞争源（无占线时返回 `Source::Idle`） |
| `begin()` | `Source begin()` | 尝试获取本机互斥锁；成功返回 `Source::Idle`，否则返回当前阻塞来源 |
| `end()` | `void end()` | 释放本机互斥锁并复位 `interrupted` 锁存标志 |
| `publish(...)` | `bool publish(const Pose&)`、`bool publish(const Grip&)` | 仅在已持锁且未被中断时发布消息，成功发送返回 `true` |

### 2.2 被动监听的 ROS 2 话题

| 通道模式 | 方向 | 话题名称 | 消息类型 | QoS 配置 |
| --- | --- | --- | --- | --- |
| 臂部（Pose） | 订阅（观测） | `<pose_publisher_topic>` | `geometry_msgs/msg/PoseStamped` | `KeepLast(1)`、`BestEffort` |
| 臂部（Pose） | 订阅（观测） | `<side>_cartesian_controller/target_twist` | `geometry_msgs/msg/TwistStamped` | `KeepLast(1)`、`BestEffort` |
| 臂部（Pose） | 订阅（观测） | `<side>_cartesian_controller/target_wrench` | `geometry_msgs/msg/WrenchStamped` | `KeepLast(1)`、`BestEffort` |
| 夹爪 | 订阅（观测） | `<gripper_publisher_topic>` | `std_msgs/msg/Float64MultiArray` | `KeepLast(1)`、`BestEffort` |

本库不创建独立 ROS 2 节点，也不提供服务、Action 或参数；所有观测订阅均挂载在调用方传入的 `rclcpp::Node` 上。

## 3. 构建与集成说明

- **核心依赖**：`rclcpp`、`geometry_msgs`、`std_msgs`、`tf2`。
- **平台要求**：依赖 Linux 抽象命名空间 Unix 套接字（`sys/socket.h`、`sys/un.h`）。
- **主要下游调用方**：`openarmx_tools` 仓库中的 `openarmx_cartesian_jog_panel` 与 `openarmx_gripper_panel`。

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
