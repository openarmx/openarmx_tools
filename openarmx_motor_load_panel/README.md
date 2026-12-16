# openarmx_motor_load_panel

[中文版](README_CN.md) | [Technical Reference (EN)](REFERENCE.md) | [技术详解 (CN)](REFERENCE_CN.md)

**Version**: `V6.1`

## Package Overview

`openarmx_motor_load_panel` provides both an RViz2 plugin (`openarmx_motor_load_panel/MotorLoadPanel`) and a standalone desktop application (`motor_load_monitor`) for real-time telemetry, fault diagnostics, torque-guard monitoring, and motor recovery across all 16 OpenArmX motors (left/right J1–J7 arms + J8 grippers).

## Key Capabilities

- **16-Motor Real-Time Load & Temperature Bars**: Displays torque bars calibrated to OpenArmX motor specs — `OB04` (J1–J2: 40 Nm rated / 120 Nm peak), `OB03` (J3–J4: 20 Nm rated / 60 Nm peak), and `OB00` (J5–J7 & J8 gripper: 5 Nm rated / 14 Nm peak) — alongside live temperature and session peak torque.
- **Fault Decoding & Safety Banners**: Decodes 11 motor fault bits (over-temp, driver fault, under/over-voltage, phase A/B/C overcurrent, uncalibrated encoder, hardware ID error, position init error, stall/overload) and presents fixed top-level fault-pause and torque-guard banners.
- **Decoupled Gripper & Bare-Flange Support**: Integrates independent J8 gripper telemetry (`gripper_telemetry`, v2 `motor_health`, `Running (CSP)` status) and automatically recognizes unmounted grippers as **Unmounted / Bare Flange** rather than a fault.
- **Per-Axis Recovery & Global Bimanual Rearm**: Supports confirmation-gated per-axis motor restart (`CLEAR_AND_ENABLE`, automatically routing J8 to the gripper hardware service when available) and global bimanual control rearm (`REARM_CONTROL`), while blocking unsafe recovery on `CAN_TX_FAILED` transport failures.

## Quick Start

### 1. Build

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select openarmx_motor_load_panel --parallel-workers 2
source install/setup.bash
```

### 2. Run as Standalone Monitor

```bash
ros2 run openarmx_motor_load_panel motor_load_monitor
```

### 3. Or Load in RViz2

1. Launch RViz2.
2. Select **Panels → Add New Panel**.
3. Choose **`openarmx_motor_load_panel/MotorLoadPanel`** and click **OK**.
4. Click the top-right gear icon (`⚙`) if you need to customize the 5 primary topic names (fault/guard/health endpoints are derived automatically from the left/right motor topic prefix).

## Motor Specification Reference

| Joint(s) | Motor Model | Rated Torque | Peak Torque | Bar Color Thresholds |
| --- | --- | --- | --- | --- |
| J1–J2 | `OB04` | `40.0 N·m` | `120.0 N·m` | Green `<= rated`, Amber `<= 85% peak`, Red `> 85% peak` |
| J3–J4 | `OB03` | `20.0 N·m` | `60.0 N·m` | Green `<= rated`, Amber `<= 85% peak`, Red `> 85% peak` |
| J5–J7, J8 | `OB00` | `5.0 N·m` | `14.0 N·m` | Green `<= rated`, Amber `<= 85% peak`, Red `> 85% peak` |

For exact telemetry packet schemas, fault bitmask definitions, recovery/rearm interlocks, and the 14-case GTest suite, see [REFERENCE.md](REFERENCE.md).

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
