# openarmx_manager

[中文版](README_CN.md) | [Technical Reference (EN)](REFERENCE.md) | [技术详解 (CN)](REFERENCE_CN.md)

**Version**: `V6.1`

## Package Overview

`openarmx_manager` is the standalone PySide6 desktop management console suite for the **OpenArmX V6.1** bimanual manipulator platform (low-level CAN communication is backed by the `openarmx-arm-driver` Python package).

## Directory Structure

```text
openarmx_manager/
├── openarmx_manager/             # PySide6 desktop application
│   ├── config/                   # Defaults & XDG config manager (~/.config/openarmx/config.yaml)
│   ├── homing/                   # 7-module cooperative CSP/MIT safe homing engine
│   ├── ros_backend/              # Self-contained ROS 2 worker, process manager, schema & state decoder
│   ├── scripts/                  # Isolated ROS 2 JSON-lines subprocess (ros_console_backend.py)
│   ├── ui/                       # PySide6 multi-robot pages, dialogs, stylesheets & bilingual i18n
│   └── utils/                    # CAN detector, CAN/ROS ownership interlock, bridge & modular launch builder
├── scripts/                      # 15 standalone CLI maintenance, test & inspection utilities
├── openarmx_manager_gui.py       # Desktop GUI entry point
├── requirements.txt              # Python runtime dependencies (python-can, PyYAML, PySide6)
└── COLCON_IGNORE                 # Excludes repository from colcon build
```

## Key Capabilities

- **Multi-Robot Desktop Console**: Manage one or more OpenArmX robots concurrently in tabs with cross-tab CAN uniqueness checks, bilingual live UI switching (`zh_CN` / `en_US`), and offline/fake-hardware workspace support when no CAN adapter is attached.
- **CAN Management & Motor Maintenance**: Host-wide SocketCAN enable/disable/status monitoring (`ip link`), read-only 16-motor status tables (`OB04` / `OB03` / `OB00`), safe zero setting, single/all-motor tests, and an embedded 11-parameter editor separating volatile RAM writes from Flash saves with automatic JSON backups.
- **Cooperative Safe Homing (`openarmx_manager/homing/`)**: 5th-order minimum-jerk homing supporting both CSP and MIT modes with ±90° start-range gating, kernel-timestamp freshness verification, `SetupBus` keepalive, backpressure retry, 10° tracking-error abort, and verified post-stop Reset confirmation.
- **Hardware Ownership Interlock**: Prevents dual-master CAN contention between direct Python maintenance and ROS 2 `ros2_control` using non-blocking OS `flock` probes and `/proc` inspection, while still permitting read-only status checks and parameter inspection.
- **Process-Isolated ROS 2 Orchestration**: Launches and monitors `openarmx.control_v2.launch.py` (with modular topology, per-side modes, J8 gripper bus divider, and peak bus-load estimation), `move_group_v2.launch.py`, VR reception (`openarmx_teleop_bridge_vr_node` + `vr_cartesian_rt_mapper`), and standalone `openarmx_cartesian_trajectory_adapter` with strict ordered shutdown (`ik → moveit → bridge → control`).

## Quick Start

### 1. Install Dependencies

Install the low-level driver and GUI runtime dependencies via `pip`:

```bash
pip install openarmx-arm-driver
cd /path/to/openarmx_ws/src/openarmx_motor_manager
pip install -r requirements.txt
```

### 2. Launch Desktop Manager

```bash
python3 openarmx_manager_gui.py
```

`openarmx_manager_gui.py` launches the PySide6 desktop console directly from the source directory. When opening ROS 2 orchestration pages, it automatically locates the workspace `install/setup.bash` (via `$OPENARMX_WS` or ancestor traversal) and spawns the isolated ROS 2 helper subprocess.

### 3. Run Standalone CLI Utilities (`scripts/`)

```bash
python3 scripts/inspect_sdk.py
python3 scripts/check_motor_status.py
```

## Desktop Pages Overview

| Page | Primary Function |
| --- | --- |
| **Devices & Connections** | Live right/left CAN interface status (`UP`/`DOWN`/`BUS-OFF`, bitrate, error counts) and host-wide CAN start/stop |
| **Motor Maintenance** | Safe Homing / Stop Homing, Set Zero, Test All Motors, Read-Only 16-Motor Status Table, and 3-tab Maintenance Settings (Homing, Display Units, 11-Parameter RAM/Flash Editor) |
| **ROS Control Stack** | Fake/Real hardware toggle, MIT/CSP/Speed modes, Unified/Trajectory/Forward/Cartesian RT topology, QP/DLS/FD solver, modular gripper & 250 Hz divider, live bus-load estimate |
| **MoveIt** | Velocity/acceleration scaling, start-tolerance configuration, and `move_group_v2.launch.py` lifecycle management |
| **VR Receiver** | Host IPv4 discovery for Pico configuration, one-click bundled launch of `openarmx_teleop_bridge_vr_node` + `vr_cartesian_rt_mapper`, and live pose Hz telemetry |
| **Cartesian Trajectory CTC** | Standalone dual-arm `openarmx_cartesian_trajectory_adapter` launcher (blocks duplicate launch when Unified stack already provides CTC) |
| **Diagnostics** | Live interlock state, ROS nodes/controllers/actions snapshot, and identity-verified stop controls for residual OpenArmX ROS 2 processes |

For the `openarmx_arm_driver` semantic API, interlock rules, homing state machine, dual-Qt JSON-lines IPC protocol, and CLI script index, see [REFERENCE.md](REFERENCE.md).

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
