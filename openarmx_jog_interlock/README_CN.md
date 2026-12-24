# openarmx_jog_interlock

[English](README.md) | [技术详解 (CN)](REFERENCE_CN.md) | [Technical Reference (EN)](REFERENCE.md)

**版本**：`V6.1`

## 功能包简介

`openarmx_jog_interlock` 是面向 OpenArmX 交互式点动客户端（如 `openarmx_cartesian_jog_panel`、`openarmx_gripper_panel` 等）的共用 C++17 静态库（`ament_cmake`），提供**多客户端指令通道互斥仲裁**与**共用 6 自由度笛卡尔点动数学计算**。本包本身不提供独立运行的 ROS 2 节点，供下游 RViz2 面板与外部图形客户端链接调用，用于防止多个前端同时向同一条手臂或夹爪发送冲突指令。

## 核心特性

- **本机原子占锁仲裁**：基于 Linux 抽象命名空间 Unix 域套接字（`AF_UNIX`），按 `ROS_DOMAIN_ID` 与目标通道生成唯一锁键，在 DDS 传回首帧之前完成先写者互斥；会话结束或进程异常退出时由内核自动释放锁资源，无残留锁文件。
- **跨节点指令占线检测**：被动订阅目标控制话题（`target_pose`、`target_twist`、`target_wrench` 或夹爪 `commands`），通过 RMW 发布者 GID 过滤自身回环并惰性解析发布者节点名，自动识别竞争来源（`Rviz`、`Web`、`Other`）。
- **抢占中断锁存保护**：在当前会话持有控制权期间一旦检测到其他发布者下发指令，立即抑制后续发布并保持锁定，直至本端显式调用 `end()`（例如松开点动按钮），避免外部输入停止瞬间发生跳变。
- **四合一 Mux 重发滤除**：内置 32 帧 `PoseStamped` 环形发送缓存，自动识别并忽略四合一仲裁器（`<side>_controller_mux`）在控制器切换时补发的最近一帧位姿，避免误触发自中断。
- **共用 6 自由度笛卡尔点动数学库**：以头文件形式提供线速度/角速度单位换算、帧步长限幅（`1–50 ms`）以及基座系/工具系下的 `tf2::Transform` 六轴同步增量积分。

## 快速开始

### 1. 编译

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select openarmx_jog_interlock --parallel-workers 2
source install/setup.bash
```

### 2. 在下游功能包中链接使用

在 `package.xml` 中添加依赖：

```xml
<depend>openarmx_jog_interlock</depend>
```

在 `CMakeLists.txt` 中查找并链接：

```cmake
find_package(openarmx_jog_interlock REQUIRED)
ament_target_dependencies(<your_target> openarmx_jog_interlock)
```

在 C++ 源码中引入头文件：

```cpp
#include <openarmx_jog_interlock/channel.hpp>
#include <openarmx_jog_interlock/cartesian_jog.hpp>
```

## 关键接口一览

| 项目 | 说明 |
| --- | --- |
| 导出库目标 | `openarmx_jog_interlock`（C++17 静态库，启用 `POSITION_INDEPENDENT_CODE`） |
| 公开头文件 | `openarmx_jog_interlock/channel.hpp`、`openarmx_jog_interlock/cartesian_jog.hpp` |
| 核心类型 | `openarmx_jog_interlock::Channel`、`openarmx_jog_interlock::Source`、`openarmx_jog_interlock::cartesian::Axes` |
| 监听的手臂话题 | `<pose_topic>`、`<side>_cartesian_controller/target_twist`、`<side>_cartesian_controller/target_wrench` |
| 监听的夹爪话题 | `<gripper_commands_topic>`（`std_msgs/msg/Float64MultiArray`） |
| 占线活跃保持窗口 | `300 ms` |

关于内部锁机制、发布者来源分类、Mux 滤除逻辑及完整 API 说明，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
