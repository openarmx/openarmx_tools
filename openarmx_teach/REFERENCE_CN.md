# openarmx_teach — 技术详解

[English Reference](REFERENCE.md) | [功能包简介 (CN)](README_CN.md) | [Package Overview (EN)](README.md)

**版本**：`V6.1`

## 1. 核心架构与运行机制

`openarmx_teach`（版本 `V6.1`，`ament_python`，许可证 `CC-BY-NC-SA-4.0`）通过 `setup.py` 安装两个 Python 命令行入口：
- `record_joint_states_always` → `openarmx_teach.record_joint_states_always:main`
- `play_joint_trajectory` → `openarmx_teach.play_joint_trajectory:main`

### 1.1 轨迹录制器（`record_joint_states_always.py`）

- 在守护线程中通过 `SingleThreadedExecutor` 驱动节点 `record_joint_states_always`。
- 按 `timer_period = 1.0 / max(rate, 1e-3)` 周期采样最新 `JointState`。关节顺序在收到首帧 `JointState.name` 后锁定，后续帧按关节名称映射位置（缺失关节补 `0.0`）。
- **单调活动时长计时**：`time_from_start` 基于真实单调活动录制时间计算（`_accumulated_time + (time.monotonic() - _segment_start)`），暂停期间时钟冻结；首点下限为 `timer_period`，后续点保持严格递增（`>= prev + 1e-4 s`）。
- 使用 `termios` cbreak 模式响应单键交互（`SPACE`/`p`、`c`、`w`、`q`）。

### 1.2 轨迹回放器（`play_joint_trajectory.py`）

- 在守护线程中通过 `MultiThreadedExecutor` 驱动节点 `play_joint_trajectory`，并经 `_wait_for_rclpy_future` 桥接至 Python `asyncio`。
- **单控制器模式（`--action <name>`）**：采用首个 `--arm-prefix`；若 `--action` 含 `'gripper'` 则走 `_GripperActionClient`（`GripperCommand`），否则走 `_TrajectoryActionClient`（`FollowJointTrajectory`）。单控制器模式不传递 `sync_feedback`/`sync_margin`。
- **多控制器 / 多机广播模式（默认）**：
  - 对去重并规范化后的每个 `--arm-prefix`，注册 `<tag>_left_arm`、`<tag>_right_arm`（`FollowJointTrajectory`）及 `<tag>_left_gripper`、`<tag>_right_gripper`。
  - 自动按 `openarmx_left_joint1..7`、`openarmx_right_joint1..7`、排序后的 `openarmx_left_finger*` 与 `openarmx_right_finger*` 分组，并通过 `asyncio.gather(..., return_exceptions=True)` 并发执行。
- **夹爪通信、压缩与反馈同步**：
  - `--gripper-mode`：`action` 使用 `GripperCommand`（固定 `max_effort = 50.0`）；`topic` 发布 `Float64MultiArray` 至 `<prefix>/{left,right}_gripper_controller/commands`；`auto` 在无前缀时选 `action`，存在非空前缀时选 `topic`。
  - 将同侧全部手指关节取平均作为标量开度，仅保留满足 `|Δpos| > 1e-4` 或 `Δt >= 0.2 s` 的关键点。
  - 默认按单调时钟（`time.monotonic()`）下发夹爪点；启用 `--sync-feedback` 后等待 `min(arm_feedback_times) + sync_margin >= target_time`（`0.05 s` 轮询，若臂部反馈停滞 `> 2.0 s` 自动回退至本地时钟）。
- **安全说明**：命令行工具不包含扭矩保护或静止联锁；Action 服务超过 `5.0 s` 未就绪则快速报错退出。

## 2. ROS 2 接口详解

### 2.1 `record_joint_states_always`

- **订阅**：`<topic>`（`sensor_msgs/msg/JointState`，队列深度 `10`），优先级为 `--topic` > `/<arm-prefix>/joint_states` > `/joint_states`。

### 2.2 `play_joint_trajectory`

| 类型 | 名称 | 消息 / Action 类型 | 说明 |
| --- | --- | --- | --- |
| Action 客户端 | `<prefix>/left_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 左臂轨迹 |
| Action 客户端 | `<prefix>/right_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 右臂轨迹 |
| Action 客户端 | `<prefix>/{left,right}_gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand` | 夹爪模式为 `action` 时启用（`max_effort = 50.0`） |
| 发布 | `<prefix>/{left,right}_gripper_controller/commands` | `std_msgs/msg/Float64MultiArray` | 队列深度 `10`，夹爪模式为 `topic` 时启用 |

## 3. 完整命令行参数与 YAML 结构

### 3.1 `record_joint_states_always` 参数

- `--topic <str>`（默认 `""`）：显式指定订阅话题（优先于 `--arm-prefix`）。
- `--arm-prefix <str>`（默认 `""`）：机器人命名空间前缀（如 `robot1` → `/robot1/joint_states`）。
- `--outfile <str>`（默认 `""` → `joint_states_stream_YYYYMMDD_HHMMSS.yaml`）。
- `--rate <float>`（默认 `10.0` Hz）。

### 3.2 `play_joint_trajectory` 参数

- `file`（位置参数）：输入 YAML 轨迹文件。
- `--action <str>`：指定单个 Action，跳过自动分组。
- `--rate-scale <float>`（默认 `1.0`）：将 `time_from_start` 除以 `max(rate_scale, 1e-6)`。
- `--joints [name ...]`：自定义关节名称筛选。
- `--left-arm` / `--right-arm` / `--both-arms` / `--all-joints`：预定义关节筛选器（默认回放文件内全部关节）。
- `--sync-feedback` / `--sync-margin <float>`（默认 `0.0` s）：按臂部反馈时间同步夹爪下发。
- `--gripper-mode {auto,action,topic}`（默认 `auto`）。
- `--arm-prefix <str> [<str> ...]`（默认 `['']`）：支持多前缀并发广播。

### 3.3 YAML 轨迹格式

```yaml
joint_names:
  - openarmx_left_joint1
  - openarmx_left_joint2
points:
  - positions: [0.0, 0.0]
    time_from_start: 0.1
```

## 4. 测试说明

`openarmx_teach` 当前未包含独立自动化测试文件。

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
