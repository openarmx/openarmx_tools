# openarmx_motor_load_panel — Technical Reference

[中文技术详解](REFERENCE_CN.md) | [Package Overview (EN)](README.md) | [功能包简介 (CN)](README_CN.md)

**Version**: `V6.1`

## 1. Architecture & Operating Mechanism

`openarmx_motor_load_panel` (`ament_cmake`, C++17, Qt5, license `CC-BY-NC-SA-4.0`) exports the RViz2 plugin `openarmx_motor_load_panel/MotorLoadPanel` and installs the standalone executable `motor_load_monitor` (1000×850 Qt window).

- **Threading & Refresh**: Internal `rclcpp::Node("openarmx_motor_load_panel")` spun by `SingleThreadedExecutor` on a 40 Hz (`25 ms`) `spin_timer_`, with coalesced 10 Hz (`100 ms`) `ui_timer_` and `25 ms` single-shot `health_coalesce_timer_`.
- **UI Layout**: Fixed header (title, `⚙` topic config modal for 5 base topics, global status, red `faultPauseL`/`faultPauseR` banners, `torqueGuardL`/`torqueGuardR` banners, legend), scrollable `QScrollArea` containing Left/Right 8×7 grids (`J1–J7`, `Gripper` × `Motor`, `Load Bar`, `Current`, `Temp`, `Session Peak`, `Motor Status`, per-axis `Restart` button), and fixed footer (`Restore Dual-Arm Control` + `Clear Session Peaks`).
- **Staleness Timeout**: Uniform `0.5 s` (`500 ms`) freshness window across torque, temperature, `joint_states`, health, `safety_alert`, `torque_guard_status`, and per-motor feedback age.

### 1.1 Health, Decoupled Gripper & Bare-Flange Arbitration

- **Primary Arm Health**: Prefers `<arm_prefix>motor_health` (v1 schema, 61 floats: `[1, seq, sec, nsec, expected_active, (id, present, pattern, fault, age_ms, seq, health)×8]`). Once observed, never reverts to legacy `motor_state_trace` (schema 2, 123 floats, J1–J7 only).
- **Decoupled Gripper Telemetry**: Subscribes to `<gripper_prefix>gripper_telemetry` (v1 schema, >=7 or 14 floats) and `<gripper_prefix>motor_health` (v2 single-motor schema, 12 floats). When fresh (`< 0.5 s`), overrides J8 torque/temperature/health and displays `Running (CSP)` when `mode_code >= 0.5`.
- **Bare-Flange Detection**: When J8 has no gripper telemetry, `openarmx_{left,right}_finger_joint1` is absent from `/joint_states`, and either arm health reports J8 absent or arm joints are fresh, row J8 displays `Unmounted / Bare Flange` (grey, non-fault).

### 1.2 Fault Bitmask Decoding (`decodeFaultMask(uint32_t)`)

| Bit | Decoded Fault | Bit | Decoded Fault |
| --- | --- | --- | --- |
| `0` | Motor Over-Temperature | `7` | Encoder Uncalibrated |
| `1` | Driver IC Fault | `8` | Hardware ID Fault |
| `2` | Under-Voltage | `9` | Position Initialization Fault |
| `3` | Over-Voltage | `14` | Stall / Overload Protection |
| `4` | Phase B Overcurrent | `16` | Phase A Overcurrent |
| `5` | Phase C Overcurrent | — | — |

### 1.3 Safety Alerts, Torque Guard & Recovery Interlocks

- **`safety_alert` Parser**: Parses `MOTION_PAUSED` (including `first=`, `inhibited=`, `cause=CAN_TX_FAILED` / `transport=CAN_TX_FAILED`, `tx_arm=`, `tx_joint=`, `errno=`, `phase=`), legacy `FAULT_LATCHED`, `MOTOR_HEALTH_FAULT`, `OK`, and `MOTION_REARMED`.
- **`TorqueGuardStatus` Decoder**: States `0..7` (`Disabled`, `Normal`, `Over-Limit Timing`, `Stopping`, `Hold`, `Waiting Recovery`, `Ready`, `Fault Latched`), reasons `0..8` (reason `4` = stop timeout). Invalid payloads (`state > 7`, non-finite ratios, `release_ratio >= trip_ratio`) mark the guard invalid while retaining the last valid event.
- **Per-Axis Recovery (`CLEAR_AND_ENABLE`, `joint_index = 1..8`, `operator_confirmed = true`)**: Confirmation-gated; enabled only when telemetry is fresh, motor present, not bare flange, no `CAN_TX_FAILED` block, service ready, and the motor has a fault / Reset (`0`) / Calib (`1`) / age `> 500 ms` / `inhibited` / first-cause fault. For J8 (`joint == 7`), routes to `gripper_recover_clients_[arm]` if ready, else `recover_clients_[arm]`.
- **Global Rearm (`REARM_CONTROL`, `joint_index = 0`, `operator_confirmed = true`)**: Enabled when any arm is paused, service ready, and no `CAN_TX_FAILED`; invokes `REARM_CONTROL` on both ready arm services. On `CAN_TX_FAILED`, both recovery and rearm are disabled with button label `"CAN TX Failed — Restart Control Stack"`. Pending requests time out after `5 s`.

## 2. ROS 2 Interfaces

Default arm prefix `openarmx_{left,right}_hardware_params/` is derived from the configured left/right motor torque topics; gripper prefix is `openarmx_{left,right}_gripper_hardware_params/`.

| Kind | Topic / Service | Type | QoS |
| --- | --- | --- | --- |
| Sub | `joint_states` | `sensor_msgs/msg/JointState` | `SensorDataQoS` (J1–J7 fallback effort only) |
| Sub | `<arm_prefix>motor_torque` | `std_msgs/msg/Float64MultiArray` | `SensorDataQoS` (v1, >=12 floats) |
| Sub | `<arm_prefix>motor_temperature` | `std_msgs/msg/Float64MultiArray` | `SensorDataQoS` (v1, >=12 floats) |
| Sub | `<arm_prefix>safety_alert` | `std_msgs/msg/String` | `KeepLast(1)`, `Reliable`, `TransientLocal` |
| Sub | `<arm_prefix>torque_guard_status` | `openarmx_interfaces/msg/TorqueGuardStatus` | `KeepLast(1)`, `Reliable`, `TransientLocal` |
| Sub | `<arm_prefix>motor_health` | `std_msgs/msg/Float64MultiArray` | `SensorDataQoS` (v1, 61 floats) |
| Sub | `<arm_prefix>motor_state_trace` | `std_msgs/msg/Float64MultiArray` | `SensorDataQoS` (legacy v2, 123 floats) |
| Sub | `<gripper_prefix>gripper_telemetry` | `std_msgs/msg/Float64MultiArray` | `SensorDataQoS` (v1, >=7/14 floats) |
| Sub | `<gripper_prefix>motor_health` | `std_msgs/msg/Float64MultiArray` | `SensorDataQoS` (v2, 12 floats) |
| Service Client | `<arm_prefix>recover_motor` | `openarmx_interfaces/srv/RecoverMotor` | Left & right arm recovery/rearm |
| Service Client | `<gripper_prefix>recover_motor` | `openarmx_interfaces/srv/RecoverMotor` | Decoupled left & right J8 recovery |

**RViz Persistence Keys**: `joint_state_topic`, `left_motor_topic`, `right_motor_topic`, `left_temperature_topic`, `right_temperature_topic`.

## 3. Automated Tests

- `test_motor_health_panel` (`test/test_motor_health_panel.cpp`, `QT_QPA_PLATFORM=offscreen`, `ROS_DOMAIN_ID=221`, `ROS_LOCALHOST_ONLY=1`): **14 GTest cases** covering layout, fault/timeout detection, first-cause restart gating, legacy trace fallback, planned disable, CAN TX blocking, torque guard & dual stop-timeout banners, `inhibited` field handling, decoupled gripper telemetry/J8 routing, and bare-flange detection.

---

## 📞 Contact Us

### Chengdu Changshu Robotics Co., Ltd.
**成都长数机器人有限公司**

| Contact | Information |
|---------|-------------|
| 📧 Email | openarmrobot@gmail.com |
| 📱 Phone / WeChat | +86-17746530375 |
| 🌐 Website | https://openarmx.com/ |
| 🌐 Documentation | http://docs.openarmx.com/ |
| 📍 Address | Daochao Robotics Experience Base (Tomorrow City), Tianjin Humanoid Robot Center, Xiqing District, Tianjin, China |
| 👤 Contact | Mr. Wang |
