# openarmx_cartesian_trajectory

[English](README.md) | [技术详解 (CN)](REFERENCE_CN.md) | [Technical Reference (EN)](REFERENCE.md)

**版本**：`V6.1`

## 功能包套件简介

`openarmx_cartesian_trajectory` 是 OpenArmX 平台的笛卡尔航点编辑与轨迹执行工具套件，统一整合了 3 个相互协作的 ROS 2 功能包，覆盖 RViz2 交互式航点库管理、离线约束 CLIK Action 适配以及控制器内轻量级 Action 封装：

| 功能包 | 定位 | 核心架构 |
| --- | --- | --- |
| `openarmx_cartesian_trajectory_panel` | RViz2 航点库面板 | 单臂与双臂同步航点编辑、JSON v2 持久化、MoveIt 规划预览执行及直连 `FollowCartesianTrajectory` 执行 |
| `openarmx_cartesian_trajectory_adapter` | 独立 Action 适配器 | 提供 `FollowCartesianTrajectory` 服务，基于 KDL/Pinocchio 离线约束 CLIK 求解并转发 `FollowJointTrajectory` 至 CSP/MIT JTC |
| `openarmx_cartesian_trajectory_action` | 控制器 Action 封装 | 轻量级 `FollowCartesianTrajectory` 服务，执行段速校验并转发 `cartesian_reference` 至活动 CTC 控制器 |

## 核心特性

- **RViz2 航点库面板（`openarmx_cartesian_trajectory_panel`）**：
  - 支持左臂、右臂（10 列表）与**双臂同步**（18 列表，并发双臂 CTC 下发）三种模式。
  - 每秒自动扫描 `openarmx_<side>_link7` 及全部 TF 子坐标系；支持 MoveIt 规划预览执行（单臂）与直连 CTC 执行（单臂与双臂）。
  - 在 `~/.config/openarmx/cartesian_trajectory_panel/` 下原子保存多达 1,000 条轨迹（JSON v2）与默认速度配置，支持导入导出。
- **独立约束 CLIK 适配器（`openarmx_cartesian_trajectory_adapter`）**：
  - 仅工作在 ROS 2 Action 层，不占用 `ros2_control` 硬件接口，支持在现有 CSP/MIT JTC 上独立并发运行左右臂笛卡尔轨迹。
  - 支持 `kdl` / `pinocchio` 双运动学后端、SVD 奇异阻尼、活跃集限位锁定、限位边界无偏收敛、关节速度时序拉伸及动态 `strict` / `best_effort` 校验模式。
- **控制器 Action 封装节点（`openarmx_cartesian_trajectory_action`）**：
  - 按 `1.5×` 峰值速度系数及动态 `strict` / `best_effort` 模式完成目标预检后转发至 `<controller_name>/cartesian_reference`。
  - 以 20 Hz 发布基于 TF 的执行进度反馈（`executing` / `settling`），透传 CTC `validation_event` 诊断结果，并在取消、超时或 TF 丢失时发布单点保持指令。

## 快速开始

### 1. 编译全部三个子包

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select \
  openarmx_cartesian_trajectory_action \
  openarmx_cartesian_trajectory_adapter \
  openarmx_cartesian_trajectory_panel \
  --parallel-workers 2
source install/setup.bash
```

### 2. 启动独立适配器（`openarmx_cartesian_trajectory_adapter`）

```bash
ros2 launch openarmx_cartesian_trajectory_adapter cartesian_trajectory_node.launch.py \
  arm_selection:=both \
  ik_backend:=kdl \
  validation_mode:=strict
```

### 3. 或运行控制器 Action 封装节点（`openarmx_cartesian_trajectory_action`）

```bash
ros2 run openarmx_cartesian_trajectory_action cartesian_trajectory_action_node \
  --ros-args \
  -p arm:=left \
  -p controller_name:=left_cartesian_trajectory_controller \
  -p action_name:=left_cartesian_trajectory_controller/follow_cartesian_trajectory \
  -p validation_mode:=strict
```

### 4. 在 RViz2 中加载航点面板（`openarmx_cartesian_trajectory_panel`）

1. 启动 OpenArmX 控制栈（或 MoveIt）及 RViz2。
2. 点击 **Panels → Add New Panel**。
3. 选择 **`openarmx_cartesian_trajectory_panel/CartesianTrajectoryPanel`** 并点击 **OK**。
4. 选择左臂、右臂或双臂同步模式，采集或编辑航点，按需执行 MoveIt 预览（单臂）或直连 CTC 下发。

## 关键参数与限值一览

| 组件 | 参数 / 配置 | 默认值 | 说明 |
| --- | --- | --- | --- |
| 航点面板 | 默认线速度 / 角速度 | `50.0 mm/s` / `10.0 deg/s` | 速度倍率 `0.1–5.0×`；有效上限 `<= 100 mm/s`、`<= 0.5 rad/s` |
| 航点面板 | 预览执行起点漂移门限 | `< 0.02 rad` | 正式执行前复核 `joint_states` 新鲜度（`< 1.0 s`）与起点漂移 |
| 独立适配器 | `ik_backend` / `execution_backend` | `"kdl"` / `"csp"` | `kdl\|pinocchio` 求解器；`csp\|mit` 日志标记 |
| 独立适配器 | `max_cartesian_speed` / `max_angular_speed` / `max_joint_speed` | `0.1 m/s` / `0.5 rad/s` / `1.5 rad/s` | 笛卡尔与关节速度上限（细分周期 `resample_dt = 0.02 s`） |
| 适配器与封装节点 | `validation_mode` | `"strict"` | `"strict"` 或 `"best_effort"`（支持运行时动态修改） |
| Action 封装节点 | `command_max_cartesian_speed` / `command_max_angular_speed` | `0.1 m/s` / `0.5 rad/s` | 段峰值速度校验（`1.5×` 系数）；到位容差 `3 mm` / `0.03 rad` |

关于约束 CLIK 求解算法、全部 ROS 2 接口、完整参数表、错误码、JSON v2 存储格式与自动化测试，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
