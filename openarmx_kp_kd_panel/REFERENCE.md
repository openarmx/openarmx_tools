# openarmx_kp_kd_panel — Technical Reference

[中文技术详解](REFERENCE_CN.md) | [Package Overview (EN)](README.md) | [功能包简介 (CN)](README_CN.md)

**Version**: `V6.1`

## 1. Architecture & Operating Mechanism

`openarmx_kp_kd_panel` implements `openarmx_kp_kd_panel::KpKdPanel` inheriting from `rviz_common::Panel` (`ament_cmake`, C++17, license `CC-BY-NC-SA-4.0`).

### 1.1 Plugin & Shared-Node Model

- **Pluginlib Export**: Declared in root `plugin_description.xml` as library `openarmx_kp_kd_panel`, class `openarmx_kp_kd_panel/KpKdPanel`.
- **ROS 2 Node Reuse**: Acquires RViz's shared ROS node via `display_context->getRosNodeAbstraction().lock()->get_raw_node()` instead of creating an independent executor.
- **UI Layout**: Strictly a single-page scrollable view with arm selector (`0=Right`, `1=Left`, `2=Both`), namespace input (`editingFinished` reconnects clients/monitor), 4 proportional sliders + reset buttons, Apply button, status label, mode banner (`objectName="mode_banner"`), and static nominal reference label.

### 1.2 MIT Mode Gate (`MitModeMonitor`)

`MitModeMonitor` polls `<prefix>/controller_manager/list_controllers` (100 ms tick; min request interval 80 ms, timeout 1200 ms, max cache age 1500 ms) and subscribes to hardware and active controller diagnostics (700 ms freshness window; Cartesian `control_mode` parameter polled at >=800 ms interval with 3000 ms freshness).

Recognized per-side controllers:
- MIT-capable: `*_forward_position_controller`, `*_forward_velocity_controller`, `*_cartesian_controller`, `*_mit_joint_trajectory_controller`, `*_mit_cartesian_trajectory_controller`.
- CSP-only (inferred mode `1.0`): `*_joint_trajectory_controller`, `*_torque_guard_jtc`, `*_jtc_backend`, `*_cartesian_trajectory_controller`.

All sliders, reset buttons, and Apply are enabled **only** when every selected side simultaneously satisfies:
1. Exactly one recognized controller is `active`.
2. Fresh valid mode equals `0.0` (MIT; rejects `1.0` CSP and `2.0` Speed).
3. No mode conflict between hardware `velocity_trace` and active FPC / MIT-JTC / MIT-CTC `/state` diagnostics.

### 1.3 Multi-Phase Apply State Machine (`applyKpKdValues`)

Driven by a 30 ms Qt timer (3 s per-phase timeout, 2 s Phase 5 verification timeout):

1. **Phase -1 / 0 — Ownership Probe**: Calls `list_parameters({}, 1)` on FPC (or Cartesian controller if FPC is not ready) looking for `{control_mode, kp_joint1, kd_joint1}`:
   - **3 of 3 found (Enhanced MIT Route)**: Verifies `control_mode == "mit"`; writes `kp_joint1..7` / `kd_joint1..7` to the primary controller plus all other ready MIT controllers (`*_cartesian_controller`, `*_mit_joint_trajectory_controller`, `*_mit_cartesian_trajectory_controller`); writes `kp_joint8` / `kd_joint8` to `openarmx_{left,right}_gripper_hardware_params` if ready (skips J8 with status note if absent).
   - **0 of 3 found (APT / Legacy Route)**: Writes `kp_joint1..7` / `kd_joint1..7` to `openarmx_{left,right}_hardware_params` and `kp_joint8` / `kd_joint8` to `openarmx_{left,right}_gripper_hardware_params` if ready.
   - **1–2 of 3 found (Partial Interface)**: Aborts with error; never silently falls back to hardware nodes.
2. **Phase 1 — Preflight Read**: Reads all target parameters across all target nodes, validating `PARAMETER_DOUBLE` and finite values, then re-checks `mode_monitor_->allowed()`.
3. **Phase 3 — Atomic Write**: Calls `set_parameters_atomically` across all target nodes.
4. **Phase 4 — Readback Verification**: Re-reads all written parameters and requires `|actual - requested| <= 1e-8`.
5. **Phase 5 — Real-Time Diagnostics Check (Enhanced Route)**: Subscribes to the active controller's `/state` or `/diagnostics` (`SensorDataQoS().keep_last(1)`) to confirm a fresh post-send packet (<=500 ms) in MIT mode reflects the requested J1–J7 gains. If MIT full-command override is active (`data[2] > 0 && data[3] == 3`), reports an amber status notice.

> **Implementation Note**: The initial `onApplyClicked()` readiness guard checks `fpc_param_client_*->service_is_ready() || param_client_*->service_is_ready()` before entering `applyKpKdValues()`.

## 2. ROS 2 Interfaces

### 2.1 Services Called

| Service | Type | Purpose |
| --- | --- | --- |
| `<prefix>/controller_manager/list_controllers` | `controller_manager_msgs/srv/ListControllers` | Active controller discovery for `MitModeMonitor` |

### 2.2 Subscribed Topics (`SensorDataQoS`)

| Topic | Type | Packet Schema Checked |
| --- | --- | --- |
| `<prefix>/openarmx_{left,right}_hardware_params/velocity_trace` | `std_msgs/msg/Float64MultiArray` | `size >= 19`, `data[0] == 1.0`, `data[4]` = mode (`0` MIT, `1` CSP, `2` Speed) |
| `<prefix>/{left,right}_forward_position_controller/state` | `std_msgs/msg/Float64MultiArray` | `size >= 59`, `data[0] == 1.0`, `data[1]` = mode, `data[2..3]` = override flags, `data[43..49]` = Kp, `data[50..56]` = Kd |
| `<prefix>/{left,right}_mit_joint_trajectory_controller/state` | `std_msgs/msg/Float64MultiArray` | Same 59-float layout |
| `<prefix>/{left,right}_mit_cartesian_trajectory_controller/state` | `std_msgs/msg/Float64MultiArray` | Same 59-float layout |
| `<prefix>/{left,right}_cartesian_controller/diagnostics` | `std_msgs/msg/Float64MultiArray` | Phase 5 only; `size >= 35`, `data[0] == 1.0`, `data[20]` = mode, `data[21..27]` = Kp, `data[28..34]` = Kd |

### 2.3 Target Parameter Nodes (`AsyncParametersClient`)

| Node (prefixed by `ros_namespace`) | Parameters |
| --- | --- |
| `{left,right}_forward_position_controller` | `control_mode` (read), `kp_joint1..7`, `kd_joint1..7` |
| `{left,right}_cartesian_controller` | `control_mode` (read), `kp_joint1..7`, `kd_joint1..7` |
| `{left,right}_mit_joint_trajectory_controller` | `kp_joint1..7`, `kd_joint1..7` |
| `{left,right}_mit_cartesian_trajectory_controller` | `kp_joint1..7`, `kd_joint1..7` |
| `openarmx_{left,right}_hardware_params` | `kp_joint1..7`, `kd_joint1..7` (legacy/APT fallback) |
| `openarmx_{left,right}_gripper_hardware_params` | `kp_joint8`, `kd_joint8` |

## 3. Motor Limits, Nominal Values & Config Keys

| Joint(s) | Motor Model | Hardware Kp Range | Hardware Kd Range | Nominal 100% Kp | Nominal 100% Kd |
| --- | --- | --- | --- | --- | --- |
| J1–J2 | `OB04` | `0.0–5000.0` | `0.0–100.0` | `150.0` | `15.0` |
| J3 | `OB03` | `0.0–5000.0` | `0.0–100.0` | `150.0` | `20.0` |
| J4 | `OB03` | `0.0–5000.0` | `0.0–100.0` | `150.0` | `15.0` |
| J5–J7 | `OB00` | `0.0–500.0` | `0.0–5.0` | `50.0` | `2.5` |
| J8 (Gripper) | `OB00` | `0.0–500.0` | `0.0–5.0` | `50.0` | `2.5` |

Scaled values are computed as `clamp(nominal[i] * pct / 100.0, hw_min, hw_max)`.

**RViz Persistence Keys**: `kp_scale_pct`, `kd_scale_pct`, `gripper_kp_scale_pct`, `gripper_kd_scale_pct`, `control_mode`, `ros_namespace`.

## 4. Binaries & Automated Tests

- **Installed Helper Binary**: `legacy_panel_probe` (installed to `lib/openarmx_kp_kd_panel/legacy_panel_probe`).
- **CTest Targets (`BUILD_TESTING=ON`)**:
  - `mit_mode_gate` (`mode_gate_probe`, `ROS_DOMAIN_ID=216`, `QT_QPA_PLATFORM=offscreen`): validates MIT/CSP/Speed gating, recovery, inactive/conflicting controllers, stale diagnostics, and disconnected `controller_manager`.
  - `legacy_gain_routes` (`legacy_panel_probe`, `ROS_DOMAIN_ID=217`, `QT_QPA_PLATFORM=offscreen`): validates 100% defaults, enhanced MIT routing + decoupled J8, CSP lock, MIT full-override amber status, mixed Cartesian+FPC controllers, namespaced APT fallback, and error blocking.
  - `ament_lint_auto` (with `copyright`, `cpplint`, and `uncrustify` disabled).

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
