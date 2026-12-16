# openarmx_cartesian_trajectory — 技术详解

[English Reference](REFERENCE.md) | [套件简介 (CN)](README_CN.md) | [Suite Overview (EN)](README.md)

**版本**：`V6.1`

本文档汇总说明 `openarmx_cartesian_trajectory` 下全部 3 个功能包的技术架构、算法细节、ROS 2 接口与自动化测试：
1. [`openarmx_cartesian_trajectory_panel`](#1-openarmx_cartesian_trajectory_panel)
2. [`openarmx_cartesian_trajectory_adapter`](#2-openarmx_cartesian_trajectory_adapter)
3. [`openarmx_cartesian_trajectory_action`](#3-openarmx_cartesian_trajectory_action)

---

## 1. `openarmx_cartesian_trajectory_panel`

### 1.1 架构与双执行通道

- **元信息**：版本 `V6.1`，`ament_cmake`，许可证 `CC-BY-NC-SA-4.0`。RViz2 插件（`plugins/plugin_description.xml`）：`openarmx_cartesian_trajectory_panel/CartesianTrajectoryPanel`（类 `openarmx_cartesian_trajectory_panel::CartesianTrajectoryPanel`，继承 `rviz_common::Panel`）。
- **节点与 TF**：内部节点 `rclcpp::Node("openarmx_cartesian_trajectory_panel")` 由 `30 ms` Qt 定时器驱动，配合独立线程化 `tf2_ros::TransformListener`。
- **工作模式**：
  - `"left"` / `"right"`：10 列单臂航点表；
  - `"dual"`：18 列双臂同步航点表，支持同时采集左右工具 TF 位姿及单侧航点禁用。
- **TF 自动发现**：基坐标系提供 `openarmx_body_link0` 与 `world`；工具坐标系每秒扫描 `tf_buffer_` 中 `openarmx_<side>_link7` 及全部子坐标系（始终保留 `openarmx_<side>_link7_pico`）。

#### 通道 A — MoveIt 规划预览执行（仅单臂模式）

双臂模式禁用此通道：
1. **生成仿真轨迹**：校验 `joint_states`（`< 1.0 s`）、实时 TF 及有效速度上限（`<= 100.0 mm/s`、`<= 0.5 rad/s ≈ 28.65 deg/s`），调用 `compute_cartesian_path`（超时 `10 s`，`group_name = "<arm>_arm"`，`max_step = 0.005`，`jump_threshold = 0.0`，`avoid_collisions = true`，速度/加速度缩放 `min(1.0, speed_scale)`）。
2. **预览发布**：要求 `SUCCESS`、`fraction >= 0.999` 且点数 `>= 2`，以 `model_id = "openarmx"` 发布 `DisplayTrajectory` 至 `display_planned_path`。
3. **执行已规划轨迹**：复核 `joint_states` 新鲜度（`< 1.0 s`）及所有起始关节漂移 `< 0.02 rad`，经确认后向 `<side>_joint_trajectory_controller/follow_joint_trajectory` 下发精确规划轨迹。任意编辑航点、坐标系、目标臂或倍率均会立即失效已缓存预览。

#### 通道 B — 直连 CTC 执行（单臂与双臂同步）

1. 读取实时 TF `base -> tool`，校验表中速度（`1–500 mm/s`、`0.1–180 deg/s`）、全局倍率（`0.1–5.0×`）及有效上限（`100.0 mm/s`、`0.5 rad/s ≈ 28.65 deg/s`）。
2. 逐段按 `max(1.5 * dist_mm / eff_lin, 1.5 * ang_deg / eff_ang, 0.01)` 累计计算 `time_from_start`。
3. 弹窗确认后向 `{left,right}_joint_trajectory_controller/follow_cartesian_trajectory` 下发目标（双臂模式并发发送）。

### 1.2 ROS 2 接口（相对名称，兼容命名空间）

| 类型 | 名称 | 消息 / 服务 / Action 类型 | QoS / 说明 |
| --- | --- | --- | --- |
| Action 客户端 | `{left,right}_joint_trajectory_controller/follow_cartesian_trajectory` | `openarmx_interfaces/action/FollowCartesianTrajectory` | 直连 CTC 执行（单臂或双臂并发） |
| Action 客户端 | `{left,right}_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | MoveIt 规划轨迹执行 |
| 服务客户端 | `compute_cartesian_path` | `moveit_msgs/srv/GetCartesianPath` | 超时 `10 s` |
| 发布 | `display_planned_path` | `moveit_msgs/msg/DisplayTrajectory` | `QoS(1).transient_local()` |
| 订阅 | `joint_states` | `sensor_msgs/msg/JointState` | `QoS(10)` |

### 1.3 持久化存储、RViz 配置与测试

通过 `QSaveFile` 原子保存至 `~/.config/openarmx/cartesian_trajectory_panel/`：
- **`settings.json`**：`format = "openarmx_cartesian_trajectory_panel_settings"`，`version = 1`；字段 `default_linear_speed_mm_s`（`50.0`）、`default_angular_speed_deg_s`（`10.0`）、`speed_scale`（`1.0`）。
- **`trajectory_library.json`**：`format = "openarmx_cartesian_trajectory_library"`，写入 `version = 2`（兼容读取 v1 与 v2）；上限 1,000 条轨迹、单条 10,000 点；字段含 `name`、`mode`、`arm`、`base_frame`、`tool_frame`、`{left,right}_{base,tool}_frame`、`points[]` 与 `left_points[]`/`right_points[]`；航点字段含 `name`、`enabled`、`position_m`、`orientation_quaternion_xyzw`、`linear_speed_mm_s`、`angular_speed_deg_s`。支持重名冲突策略导入与单条/全库导出。
- **RViz 持久化键**：`mode`、`arm`、`base_frame`、`{left,right}_base_frame`、`{left,right}_tool_frame`、`tool_frame`、`trajectory`。
- **端到端测试**：`test_cartesian_trajectory_panel_e2e`（`QT_QPA_PLATFORM=offscreen`，超时 90 s，2 项 GTest 用例覆盖单臂与双臂流程；支持 `OPENARMX_CTC_E2E_LIVE`）。

---

## 2. `openarmx_cartesian_trajectory_adapter`

### 2.1 架构与约束 CLIK 算法

- **元信息**：版本 `V6.1`，`ament_cmake`，许可证 `Apache-2.0`。可执行文件：`cartesian_trajectory_node`（默认节点名 `openarmx_cartesian_trajectory_node`）。启动文件：`launch/cartesian_trajectory_node.launch.py`（`arm_selection` 取 `left|right|both`）。
- **URDF 与运动学**：从 `robot_description` 参数或锁存话题（`TransientLocal`）加载 URDF，并在 `goal.base_frame` / `goal.tool_frame` 变更时自动重建链；严格校验链上恰好包含 **7 个**可动关节，并将关节速度上限取为 `min(urdf_vel, max_joint_speed_)`。
  - `kdl` → `kinematics_interface_kdl/KinematicsInterfaceKDL`（根坐标系雅可比；以 `actual_base_transform.linear()` 旋转 `pose_delta`）。
  - `pinocchio` → `kinematics_interface_pinocchio/KinematicsInterfacePinocchio` + 内部 `pinocchio::Model` `nq`/`nv` 索引映射（局部坐标系雅可比；以 `actual.linear().transpose()` 旋转 `pose_delta`）。
- **插值与约束 CLIK（`constrained_clik.hpp`）**：
  1. 要求 7 轴 `joint_states` 新鲜度 `< 1.0 s`，拒绝混用带时间戳与无时间戳航点。无时间戳段按 `dt = max(1.5 * lin / max_cartesian_speed_, 1.5 * ang / max_angular_speed_, 0.02)` 分配时长；带时间戳段按 `1.05 * max_cartesian_speed_` 与 `1.05 * max_angular_speed_` 校验平均速度。
  2. 每段按 `max(1, ceil(dt / resample_dt_), ceil(lin / 0.005), ceil(ang / 0.02))` 细分（平移线性插值 + 四元数 SLERP）。
  3. 逐点运行 `solve_constrained_clik_step`：最多 `100` 次迭代（`pos_tol = 1e-4 m`、`rot_tol = 1e-3 rad`，最终验收 `2e-3 m` / `2e-2 rad`，单步上限 `0.25 rad`），结合 SVD 自适应奇异阻尼（`damping = 0.01`、`singularity_damping = 0.03`、`threshold = 0.03`）、活跃集关节限位锁定及零空间避限位/居中项（`nullspace_gain = 0.5`、`centering_gain = 0.05`、`max_nullspace_step = 0.08`，仅 `free_dof > 6` 时启用并在第 `50–75` 次迭代线性衰减归零，保证精确限位边界无偏收敛）。
  4. `strict` 遇首个失败航点整段拒收（`error_code = 2`）；`best_effort` 截断至最后有效航点前缀（第 1 点失败则拒收），执行有效前缀后返回 `error_code = 2` 及详情。
  5. 后处理 `enforce_joint_velocity_timing` 在 `|dq_i| / vel_limit_i > dt` 时自动拉伸 `dt` 并顺延后续时间戳。
  6. 向下游 `<joint_trajectory_controller_name>/follow_joint_trajectory` 发送纯位置 `JointTrajectory`，并通过正运动学回传笛卡尔进度反馈。

### 2.2 ROS 2 接口与完整参数表（15 项）

| 类型 | 名称 | 消息 / Action 类型 | QoS / 说明 |
| --- | --- | --- | --- |
| Action 服务端 | `<action_name>` | `openarmx_interfaces/action/FollowCartesianTrajectory` | 默认 `<arm>_joint_trajectory_controller/follow_cartesian_trajectory` |
| Action 客户端 | `<joint_trajectory_controller_name>/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 下游 CSP/MIT JTC |
| 订阅 | `<joint_state_topic>` | `sensor_msgs/msg/JointState` | `QoS(10)`，默认 `joint_states` |
| 订阅 | `robot_description` | `std_msgs/msg/String` | `QoS(1).transient_local().reliable()` |

| 参数名 | 类型 | 默认值 | 动态修改 | 说明 |
| --- | --- | --- | --- | --- |
| `arm` | `string` | `"left"` | 否 | 臂侧（`left` / `right`） |
| `ik_backend` | `string` | `"kdl"` | 否 | `kdl` 或 `pinocchio` |
| `execution_backend` | `string` | `"csp"` | 否 | `csp` 或 `mit` 日志标记 |
| `joint_trajectory_controller_name` | `string` | `""`（`<arm>_joint_trajectory_controller`） | 否 | 下游 JTC 名称 |
| `base_frame` | `string` | `"openarmx_body_link0"` | 否 | 默认根坐标系 |
| `tool_frame` | `string` | `""`（`openarmx_<arm>_link7_pico`） | 否 | 默认末端坐标系 |
| `joint_state_topic` | `string` | `"joint_states"` | 否 | 输入关节状态话题 |
| `max_cartesian_speed` | `double` | `0.1`（`m/s`） | 否 | 线速度上限 |
| `max_angular_speed` | `double` | `0.5`（`rad/s`） | 否 | 角速度上限 |
| `max_joint_speed` | `double` | `1.5`（`rad/s`） | 否 | 单关节速度上限 |
| `resample_dt` | `double` | `0.02`（`s`） | 否 | 细分采样周期 |
| `validation_mode` | `string` | `"strict"` | **是** | `"strict"` 或 `"best_effort"` |
| `alpha` | `double` | `0.01` | 否 | 运动学插件阻尼参数 |
| `robot_description` | `string` | `""` | 否 | 可选内联 URDF XML |
| `action_name` | `string` | `""` | 否 | Action 服务名称 |

### 2.3 错误码与单元测试

- **错误码**：`0` 成功、`1` 坐标系/运动学初始化失败、`2` 逆解/超速/部分执行失败、`3` 下游离线、`4` 下游拒绝、`5` 下游执行错误、`6` 已取消、`7` 被抢占。
- **单元测试**：`test_constrained_clik`（6 项 GTest 用例，覆盖 Pinocchio + OpenArmX URDF 轨迹、精确限位点、不可达目标与 `enforce_joint_velocity_timing`）。

---

## 3. `openarmx_cartesian_trajectory_action`

### 3.1 架构与校验协议

- **元信息**：版本 `V6.1`，`ament_cmake`，许可证 `CC-BY-NC-SA-4.0`。可执行文件：`cartesian_trajectory_action_node`（节点名 `openarmx_cartesian_trajectory_action`）。
- **校验逻辑**：检查可选 `arm`/`base_frame`/`tool_frame`/`frame_id`、点列非空、`transforms.size() == 1` 与有限非零四元数。对带时间戳轨迹查询当前 TF `base_frame -> tool_frame`（超时 `50 ms`），强制时间戳严格递增，并以 `peak_speed_ratio = 1.5`（`tol = 1e-9`）执行 `segment_within_speed_limits`：
  - `strict`：任一段超速即前置拒收；
  - `best_effort`：仅索引 `0` 失败时前置拒收，其余转发给 CTC 执行有效前缀并由 `<controller_name>/validation_event` 回传 `PARTIAL|...` 或 `REJECTED|...`。
- **执行监控与保持**：抢占旧目标（`error_code = 7`），向 `<controller_name>/cartesian_reference` 发布轨迹，以 `20 Hz`（`50 ms`）监控 TF 并发布 `"executing"` / `"settling"` 反馈，末点连续 3 个周期满足容差后结束（返回 `0`，若收到 `PARTIAL` 返回 `2`）。取消（`6`）、TF 丢失（`3`）或超时（`9`）时发布当前位姿单点保持轨迹（因 `validation_event` 终止时不补发）。

### 3.2 ROS 2 接口与完整参数表（11 项）

| 类型 | 名称 | 消息 / Action 类型 | QoS / 说明 |
| --- | --- | --- | --- |
| Action 服务端 | `<action_name>` | `openarmx_interfaces/action/FollowCartesianTrajectory` | 默认 `<arm>_joint_trajectory_controller/follow_cartesian_trajectory` |
| 发布 | `<controller_name>/cartesian_reference` | `trajectory_msgs/msg/MultiDOFJointTrajectory` | `QoS(1).reliable()` |
| 订阅 | `<controller_name>/validation_event` | `std_msgs/msg/String` | `SystemDefaultsQoS()` |
| 订阅 | `<controller_name>/controller_state` | `control_msgs/msg/JointTrajectoryControllerState` | `QoS(5)` |
| TF | `base_frame -> tool_frame` | `tf2_ros::TransformListener` | 默认 `openarmx_body_link0 -> openarmx_<arm>_link7_pico` |

| 参数名 | 类型 | 默认值 | 动态修改 | 说明 |
| --- | --- | --- | --- | --- |
| `arm` | `string` | `"left"` | 否 | 臂侧 |
| `base_frame` | `string` | `"openarmx_body_link0"` | 否 | 基坐标系 |
| `tool_frame` | `string` | `"openarmx_" + arm + "_link7_pico"` | 否 | 末端坐标系 |
| `controller_name` | `string` | `arm + "_joint_trajectory_controller"` | 否 | 下游 CTC 前缀 |
| `action_name` | `string` | `arm + "_joint_trajectory_controller/follow_cartesian_trajectory"` | 否 | Action 服务名称 |
| `position_tolerance` | `double` | `0.003`（`m`） | 否 | 位置到位容差 |
| `orientation_tolerance` | `double` | `0.03`（`rad`） | 否 | 姿态到位容差 |
| `execution_timeout_s` | `double` | `30.0`（`s`） | 否 | 执行看门狗超时 |
| `command_max_cartesian_speed` | `double` | `0.1`（`m/s`） | 否 | 须有限且 `> 0` |
| `command_max_angular_speed` | `double` | `0.5`（`rad/s`） | 否 | 须有限且 `> 0` |
| `validation_mode` | `string` | `"strict"` | **是** | `"strict"` 或 `"best_effort"` |

### 3.3 错误码与单元测试

- **错误码**：`0` 成功、`2` 校验拒收或部分执行、`3` TF 丢失超时、`6` 取消、`7` 抢占、`9` 执行超时。
- **单元测试**：`test_cartesian_speed_limit`（4 项 GTest 用例验证 `segment_within_speed_limits`）。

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
