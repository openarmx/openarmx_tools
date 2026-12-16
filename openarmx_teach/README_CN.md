# openarmx_teach

[English](README.md) | [技术详解 (CN)](REFERENCE_CN.md) | [Technical Reference (EN)](REFERENCE.md)

**版本**：`V6.1`

## 功能包简介

`openarmx_teach` 是面向 OpenArmX 平台的 `ament_python` 命令行轨迹示教工具包，提供两个终端脚本：`record_joint_states_always` 用于从 `/joint_states` 交互式录制 YAML 轨迹（支持暂停冻结单调计时），`play_joint_trajectory` 用于双臂、夹爪及多机并发回放。

## 核心特性

- **交互式终端录制（`record_joint_states_always`）**：支持 `SPACE` / `p` 暂停或继续、`c` 清空缓存（带确认）、`w` 保存 YAML 并退出（带确认）、`q` 直接退出；轨迹时间戳基于真实单调活动录制时长，暂停期间计时自动冻结。
- **自动多控制器拆分回放（`play_joint_trajectory`）**：自动识别左臂、右臂、左夹爪与右夹爪关节，并通过 `asyncio` 并发调度执行。
- **灵活的回放控制**：支持回放倍速（`--rate-scale`）、关节子集筛选（`--left-arm`、`--right-arm`、`--both-arms`、`--all-joints`、`--joints`）、基于臂部反馈的夹爪同步（`--sync-feedback`、`--sync-margin`）以及夹爪通信模式选择（`--gripper-mode auto|action|topic`）。
- **多机同步广播**：支持同时传入多个 `--arm-prefix` 前缀，向多台带命名空间的机器人并发广播同一示教轨迹。

## 快速开始

### 1. 编译

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select openarmx_teach --parallel-workers 2
source install/setup.bash
```

### 2. 录制轨迹

```bash
ros2 run openarmx_teach record_joint_states_always --rate 10.0 --outfile demo_traj.yaml
```

终端按键：`SPACE` / `p`（暂停/继续）、`c`（清空并确认）、`w`（保存并退出）、`q`（不保存退出）。

### 3. 回放轨迹

```bash
# 自动拆分回放（双臂 + 双夹爪，带反馈同步）
ros2 run openarmx_teach play_joint_trajectory demo_traj.yaml --rate-scale 1.0 --sync-feedback

# 多机命名空间同步广播
ros2 run openarmx_teach play_joint_trajectory demo_traj.yaml --arm-prefix robot1 robot2 --gripper-mode auto
```

## 关键命令行参数一览

| 工具 | 参数 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `record_joint_states_always` | `--rate` | `10.0`（`Hz`） | 采样频率 |
| `record_joint_states_always` | `--topic` / `--arm-prefix` | `/joint_states` | 显式 `--topic` 优先于 `--arm-prefix` |
| `record_joint_states_always` | `--outfile` | `joint_states_stream_<ts>.yaml` | 输出 YAML 路径 |
| `play_joint_trajectory` | `file` | 必填 | 待回放 YAML 文件路径 |
| `play_joint_trajectory` | `--rate-scale` | `1.0` | `time_from_start / rate_scale`（`> 1` 加速） |
| `play_joint_trajectory` | `--gripper-mode` | `auto` | `auto`（无前缀用 `action`，有前缀用 `topic`）、`action` 或 `topic` |
| `play_joint_trajectory` | `--arm-prefix` | `['']` | 支持传入多个命名空间前缀并发广播 |
| `play_joint_trajectory` | `--sync-feedback` / `--sync-margin` | `False` / `0.0 s` | 按臂部 Action 反馈时间同步下发夹爪指令 |

完整命令行参数表、YAML 数据格式、夹爪压缩与反馈同步机制以及 ROS 2 接口请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
