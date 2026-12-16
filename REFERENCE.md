# openarmx_manager — Technical Reference

[中文技术详解](REFERENCE_CN.md) | [Package Overview (EN)](README.md) | [套件简介 (CN)](README_CN.md)

**Version**: `V6.1`

## 1. Architecture & Dual-Process Isolation

`openarmx_manager` provides two pure-Python packages (`openarmx_arm_driver` and `openarmx_manager`, Python >= 3.10, `COLCON_IGNORE`) executed directly from source without `pip install` or virtual environment wrappers.

### 1.1 Why Two Separate Qt / Python Processes Exist

- **Main GUI Process (`python3 openarmx_manager_gui.py`, PySide6 / Qt 6)**: Entry point `openarmx_manager.app:main`. Never imports `rclpy` or `PyQt5`. Directly owns all SocketCAN maintenance operations through `openarmx_arm_driver` and can run even on hosts without ROS 2 installed.
- **Isolated ROS 2 Helper Subprocess (`/usr/bin/python3`, `rclpy` + `PyQt5.QtCore`)**: Spawned by `RosConsoleBridge` (`openarmx_manager/utils/ros_console_bridge.py`) via `QProcess` executing `/bin/bash -c 'source "$1" && source "$2" && exec /usr/bin/python3 -u "$3" "$4"'` on `openarmx_manager/scripts/ros_console_backend.py`, keeping Qt 6 (GUI) and ROS Humble Qt 5 / `rclpy` cleanly isolated across processes.
- **Self-Contained Backend (`openarmx_manager/ros_backend/`)**: Contains `backend.py` (`RosWorker`, `full_name`), `process.py` (`ManagedProcess`), `schema.py` (parameter catalogues and launch validation), and `monitor.py` (`decode_state`, etc.) — zero dependency on any external GUI package.
- **IPC Protocol**: Newline-delimited UTF-8 JSON over stdin/stdout:
  - Commands (GUI → Backend): `start_control`, `stop_control`, `start_moveit`, `stop_moveit`, `start_bridge`, `stop_bridge`, `start_ik`, `stop_ik`, `read`, `set`, `read_pipeline`, `set_pipeline`, `focus_rviz`, `shutdown`.
  - Events (Backend → GUI): `ready`, `graph`, `snapshot`, `process`, `parameters`, `pipeline_parameters`, `error`, `log`.
- **Safety Guarantee**: The helper `rclpy` node (`ConsoleWorker`) is strictly observational and parameter-only — it exposes **zero** motion command publishers.

### 1.2 Portable XDG Paths (`openarmx_manager/paths.py`)

| Resource | Resolution Order / Default |
| --- | --- |
| User Config Directory | `$OPENARMX_CONFIG_DIR` → `$XDG_CONFIG_HOME/openarmx` → `~/.config/openarmx` (dir mode `0o700`, atomic writes via `mkstemp` + `os.replace`) |
| State Directory | `$OPENARMX_STATE_DIR` → `$XDG_STATE_HOME/openarmx` → `~/.local/state/openarmx` |
| Motor Parameter Backups | `<state_dir>/motor_parameter_backups/<side>_<timestamp_ns>.json` |
| Managed Subprocess Logs | `~/.ros/log/openarmx_manager/` |
| ROS Workspace Setup | `$OPENARMX_WS/install/setup.bash` → ancestor containing `src/` + `install/setup.bash` (or `src/openarmx_ros2`) → relative `install/setup.bash` |

---

## 2. `openarmx_arm_driver` Architecture & Protocol

Zero ROS / Qt / NumPy dependencies (`python-can>=4.0`, `PyYAML>=6.0`).

### 2.1 Motor Specifications (`openarmx_arm_driver/config/motor_config.yaml`)

| Joint(s) | Motor Model | Position Range | Torque Range | Velocity Limit | Current Limit | Kp Range | Kd Range |
| --- | --- | --- | --- | --- | --- | --- | --- |
| J1–J2 | `OB04` | `±12.57 rad` | `±120.0 N·m` | `±15.0 rad/s` | `90.0 A` | `0–5000` | `0–100` |
| J3–J4 | `OB03` | `±12.57 rad` | `±60.0 N·m` | `±20.0 rad/s` | `43.0 A` | `0–5000` | `0–100` |
| J5–J8 | `OB00` | `±12.57 rad` | `±14.0 N·m` | `±33.0 rad/s` | `16.0 A` | `0–500` | `0–5` |

### 2.2 Encapsulated Motor CAN Protocol (`openarmx_arm_driver` Binary Wheel)

Low-level CAN frame encoding, register addressing, and feedback decoding are encapsulated inside the pre-compiled binary `openarmx_arm_driver` wheel package:

| Operation Category | SDK Capability | Purpose |
| --- | --- | --- |
| Dynamic MIT Control | `mit_motion_control` / `Arm.move_joints_mit` | Real-time 5-parameter MIT dynamic control (`pos`, `vel`, `kp`, `kd`, `torque`) |
| Status & Telemetry | `get_motor_status_readonly` / `decode_fresh_status_frame` | Read-only status polling & feedback decode (angle, velocity, torque, temperature, mode Reset/Cali/Motor, fault mask) |
| Lifecycle & Zeroing | `enable_motor` / `disable_motor` / `set_motor_zero` / `set_motor_canid` | Safe enable, stop/disable, mechanical zero calibration, and CAN ID assignment (`1–127`) |
| Internal Parameters | `MotorParameterClient.read_by_name` / `write_and_verify_by_name` | Bounds-checked parameter read/write with mandatory CAN readback verification (`cur_kp`, `cur_ki`, `cur_filt_gain`, `loc_kp`, `spd_kp`, `spd_ki`, `spd_filt_gain`, `acc_rad`, `limit_spd`, `limit_cur`, `canTimeout`) |
| Flash Persistence | `MotorParameterClient.save_to_flash` | Persist verified parameter updates to motor non-volatile Flash |

### 2.3 High-Level Python Classes

- **`Arm` (`openarmx_arm_driver.Arm`)**: Single-arm SocketCAN controller (`can.Bus(bustype='socketcan')`, direction multipliers from `arm_direction_config.yaml`, `enable`/`disable`, `set_mode(mode, motor_id)`, MIT/CSP motion, status queries).
- **`Robot` (`openarmx_arm_driver.Robot`)**: Bimanual coordinator (default `right_can_channel='can0'`, `left_can_channel='can1'`), supporting `set_mode_all`, `set_mode_left`, `set_mode_right`, `enable_all`, `disable_all`, `move_joints_mit`, `move_all_to_zero`, and `shutdown()`.
- **`MotorParameterClient` (`openarmx_arm_driver.MotorParameterClient`)**: Model-bounds-checked `read_by_name()`, `write_and_verify_by_name()` (mandatory CAN readback verification), and explicit `save_to_flash()`.
- **`send_extended_frame_with_retry`**: Retries on `state != 0` or `CANTimeoutError` up to `max_retries` before raising `CANTimeoutError` (propagates `CANTransmissionError` immediately).

---

## 3. CAN Ownership Interlock (`openarmx_manager/utils/ros_control_interlock.py`)

Prevents simultaneous SocketCAN writes by Python maintenance and ROS 2 `ros2_control` with **zero extra CAN traffic**:

1. **OS File Lock Probe (`probe_can_lock`)**: Non-blocking `LOCK_EX | LOCK_NB` test on `/tmp/openarmx_can_<iface>.lock` (the exact lock held by C++ `openarmx_can::CANSocket`).
2. **`/proc` Process & Parameter Inspection**: Scans `/proc/<pid>/{cmdline,stat}` (skipping zombies) and parses `robot_description` / `--params-file` YAML XML `<ros2_control>` tags to distinguish `openarmx_hardware/*` (blocks matching CAN channels) from `mock_components/GenericSystem` (does not block physical CAN).
3. **Three Bus Wrappers**:
   - `InterlockedBus`: Blocks all Python motion/enable/disable/zero TX whenever ROS 2 owns the channel; latches `_blocked_reason` until `reset_interlock()`.
   - `MotorStatusBus`: Narrow exemption permitting only read-only status queries (J1–J8) validated by `is_readonly_status_request_frame()` during active ROS 2 control.
   - `MotorParameterBus`: Narrow exemption permitting only whitelisted parameter reads, writes, and Flash saves (J1–J8) validated by `is_allowed_parameter_frame()`, while continuing to block all motion/enable/zero frames.
4. **Identity-Verified Process Stopping (`stop_openarmx_launch`)**: Verifies `(cmdline, start_time)` before signaling to prevent PID-reuse mis-kills; escalates `SIGINT` (5 s) → `SIGTERM` (2 s) → `SIGKILL` (0.5 s).

---

## 4. Cooperative Safe Homing Engine (`openarmx_manager/homing/`)

Executed by `RobotWorker._go_home` across 7 modular files (`csp_home.py`, `slow_home.py`, `home_motion.py`, `home_feedback.py`, `home_setup_io.py`, `home_transport.py`, `home_stop.py`):

- **Start Gate**: All 16 joints (J1–J8 on both arms) must respond fault-free and lie within `±90°` of zero.
- **CSP Safe Transition (`csp_home.py` + `home_setup_io.py`)**: Preflights `limit_cur`/`limit_spd`/`loc_kp`/`spd_kp`/`spd_ki` (never alters gains, current limits, zero, or Flash); per axis: disable → confirm `Reset模式` & fault `0` → set CSP mode & readback → verify `limit_spd` → cross-check high-resolution mechanical position against status angle (`<= 0.05°`) → seed position target while disabled & verify readback (`<= 1e-4 rad`) → enable & verify `<= 1°` jump. While configuring subsequent axes, `SetupBus` slices `recv()` into `5 ms` chunks and pumps keepalive frames for already-enabled axes.
- **Trajectory & Loop (`slow_home.py`, `home_motion.py`, `home_feedback.py`, `home_transport.py`)**:
  - 5th-order minimum-jerk polynomial `10u³ - 15u⁴ + 6u⁵` (`0.5–10.0 deg/s`, `5.0 deg/s²`, min duration `2.0 s`; MIT mode ramps `Kp` over the first `1.0 s`).
  - `50 Hz` per-axis target pacing, `>= 0.5 ms` per-bus inter-frame gap, `ENOBUFS`/`EAGAIN` backpressure retry (up to `60 ms`), kernel-timestamp stale-frame rejection.
  - Freezes reference progress on feedback age `> 120 ms` or backpressure; aborts immediately on feedback age `> 150 ms` or tracking error `> 10°`.
  - Completes when all axes remain within `<= 1.0°` of zero with `<= 0.1°` step delta continuously for `0.5 s`.
- **Verified Stop (`home_stop.py`)**: Sends disable frames to all axes first via `send_motor_stop_frame()`, then verifies fresh `Reset模式` & `fault_code == 0` on every axis.

---

## 5. ROS 2 Orchestration & Subprocess Lifecycle

### 5.1 Managed Process Slots (`openarmx_manager/scripts/ros_console_backend.py`)

| Slot | Launched Target | Key Pre-Flight Checks |
| --- | --- | --- |
| `control` | Temp `/tmp/openarmx_manager_*.launch.py` → `openarmx.control_v2.launch.py` (or `launch/modules/{left,right}_gripper.launch.py`) | Graph `< 2 s`, no existing `controller_manager` in namespace, CAN interlock on real hardware, `95 s` active-controller readiness deadline |
| `moveit` | `ros2 launch openarmx_bimanual_moveit_config move_group_v2.launch.py` | Dual-arm trajectory controllers + `/follow_joint_trajectory` + `robot_description` + no VR mapper or external publisher conflict |
| `bridge` | Temp `/tmp/openarmx_vr_bridge_*.launch.py` bundling **both** `openarmx_teleop_bridge_vr_node` and `vr_cartesian_rt_mapper` | Namespace/process checks; seamless `unified` / `cartesian_rt` VR support |
| `ik` | `ros2 run openarmx_cartesian_vr_adapter vr_cartesian_rt_mapper --ros-args --params-file <tmp.yaml>` | Active/standby `*_cartesian_controller` present, no MoveIt/publisher conflict |
| `ctc` | `ros2 launch <temp openarmx_auto_ctc_*.launch.py>` (`openarmx_cartesian_trajectory_adapter`) | Auto-launched alongside pure `trajectory` control stacks (`unified` / `cartesian` already bundle CTC in `openarmx.control_v2.launch.py`); auto-stopped before `control` |

- **Ordered Shutdown**: `ik → moveit → bridge → control` (`SIGINT` → `SIGTERM` at 5 s → `SIGKILL` at 8 s across session PGIDs); stdin EOF or `SIGTERM` triggers full cleanup and removes `/tmp/openarmx_*` files.
- **Modular Launch & Bus-Load Estimator (`utils/modular_launch_builder.py`)**: Supports `control_v2` and solo left/right gripper topologies, per-side control mode overrides, `openarmx_hand` vs. `none`, `shared_can` vs. `standalone_can`, 250 Hz gripper divider (`1..50`, default `5` = `50 Hz`), and peak CAN wire-load calculation (`150 us` classic CAN / `65 us` CAN-FD, redline `<= 65%`).

### 5.2 Motor Parameter Editor (`ui/MotorParameterDialog.py`)

- Embedded in Maintenance Settings Tab 3; wraps existing arm buses in `MotorParameterBus`.
- Edits 11 registers (`cur_kp`, `cur_ki`, `cur_filt_gain`, `loc_kp`, `spd_kp`, `spd_ki`, `spd_filt_gain`, `acc_rad`, `limit_spd`, `limit_cur`, optional `canTimeout` at `0.05 ms/tick`).
- Requires complete J1–J8 readback before unlocking writes, provides full Undo/Redo, saves automatic pre-write JSON backups, and explicitly separates **RAM-only write+verify** from **write+verify+Flash save** (Flash save frame sent only to modified joints).

---

## 6. Standalone CLI Scripts Index (`scripts/`)

Run directly from any working directory via `python3 scripts/<name>.py` (each SDK script automatically resolves the repository root into `sys.path`):

| Script | Dependency | Purpose |
| --- | --- | --- |
| `inspect_sdk.py` | Pure Python SDK | Prints SDK version (`V6.1`), import origin, and J1 (`OB04`) limits JSON |
| `en_all_can.py` / `dis_all_can.py` | Pure Python SDK | Enable / disable all detected SocketCAN interfaces (`1 Mbps`) |
| `check_motor_status.py` | Pure Python SDK | Auto-pair CAN channels (`can0`=right, `can1`=left) and print 16-motor status |
| `en_all_motors.py` / `dis_all_motors.py` | Pure Python SDK | Enable / disable all motors across paired robots |
| `set_motor_zero.py` | Pure Python SDK | Interactive mechanical zeroing across paired robots |
| `control_motor_gohome.py` | Pure Python SDK | Simple MIT zero-return script (`can0`=right, `can1`=left, calls `robot.shutdown()`) |
| `test_motor_one_by_one.py` / `test_motor_all_random.py` | Pure Python SDK | Sequential and random multi-motor bench test utilities |
| `test_motor_one_MIT.py` / `test_motor_one_hold_MIT.py` | Pure Python SDK | Single-motor MIT motion and hold bench tests |
| `test_motor_one_CSP.py` / `test_motor_one_CSP_hold.py` | Pure Python SDK | Single-motor CSP motion and hold bench tests |
| `control_arms_grippers_action.py` | ROS 2 (`rclpy`) | Example `FollowJointTrajectory` + `GripperCommand` Action client demo |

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
