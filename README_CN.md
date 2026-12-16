# openarmx_manager

[English](README.md) | [技术详解 (CN)](REFERENCE_CN.md) | [Technical Reference (EN)](REFERENCE.md)

**版本**：`V6.1`

## 套件简介

`openarmx_manager` 是面向 **OpenArmX V6.1** 双臂机械臂平台的独立 PySide6 桌面总控台套件（底层 CAN 通信通过 `openarmx-arm-driver` 驱动包调用）。

## 目录结构

```text
openarmx_manager/
├── openarmx_manager/             # PySide6 桌面总控台应用
│   ├── config/                   # 出厂默认配置与 XDG 用户配置管理（~/.config/openarmx/config.yaml）
│   ├── homing/                   # 7 模块协同安全回零引擎（CSP / MIT）
│   ├── ros_backend/              # 自包含 ROS 2 监控工作线程、进程组管理器、参数目录与状态解码器
│   ├── scripts/                  # 独立隔离的 ROS 2 JSON 行协议后端进程（ros_console_backend.py）
│   ├── ui/                       # PySide6 多机器人功能页、弹窗、样式表与中英文实时切换
│   └── utils/                    # CAN 探测、总线互锁、ROS 桥接与模块化启动构建器
├── scripts/                      # 15 个脱离 GUI 的命令行运维、测试与自检脚本
├── openarmx_manager_gui.py       # 桌面总控台启动入口
├── requirements.txt              # Python 运行依赖（python-can、PyYAML、PySide6）
└── COLCON_IGNORE                 # 声明排除出 colcon 编译
```

## 核心特性

- **多机器人桌面总控台**：支持标签页管理多套 OpenArmX 机械臂并强制跨页 CAN 通道去重；内置中英文界面实时热切换；无物理 CAN 适配器时支持创建离线仿真工作区。
- **CAN 管理与电机维护**：宿主机级 SocketCAN 启停与错误计数监控、16 电机只读状态表（`OB04` / `OB03` / `OB00`）、安全设零、单轴/全轴运动测试，以及内嵌式 11 项底层参数编辑器（支持自动 JSON 快照备份，明确分离「仅写入 RAM」与「写入并保存 Flash」）。
- **协同安全回零引擎（`openarmx_manager/homing/`）**：支持 CSP 与 MIT 双模式五次多项式最小加加速度平滑回零，内置 ±90° 起始门禁、内核时间戳过滤旧帧、`SetupBus` 保活、总线背压重试、10° 跟踪误差急停及停机后逐轴 Reset 状态复核。
- **CAN 总线所有权防冲突互锁**：不产生任何额外 CAN 流量，仅通过操作系统 `flock` 文件锁与 `/proc` 进程树解析自动隔离 Python 维护与 ROS 2 `ros2_control` 双主冲突，同时在 ROS 运行期间例外放行只读状态查询与参数读取。
- **双 Qt 进程隔离的 ROS 2 编排**：统一管理 `openarmx.control_v2.launch.py`（支持模块化拓扑、分侧控制模式、J8 夹爪 250 Hz 分频与实时总线负载估算）、`move_group_v2.launch.py`、VR 接收（自动联启 `openarmx_teleop_bridge_vr_node` + `vr_cartesian_rt_mapper`）及独立 `openarmx_cartesian_trajectory_adapter`，退出时严格按 `ik → moveit → bridge → control` 顺序安全停机。

## 快速开始

### 1. 安装依赖

通过 `pip` 安装底层驱动与界面运行依赖：

```bash
pip install openarmx-arm-driver
cd /path/to/openarmx_ws/src/openarmx_motor_manager
pip install -r requirements.txt
```

### 2. 启动桌面总控台

```bash
python3 openarmx_manager_gui.py
```

直接从源码目录启动 PySide6 桌面总控台；当打开 ROS 2 编排页面时，程序会自动定位工作区 `install/setup.bash`（优先读取 `$OPENARMX_WS`，否则向上自动查找）并启动独立隔离的 ROS 2 辅助子进程。

### 3. 运行独立命令行工具（`scripts/`）

```bash
python3 scripts/inspect_sdk.py
python3 scripts/check_motor_status.py
```

## 桌面功能页一览

| 功能页 | 核心职责 |
| --- | --- |
| **设备与连接** | 左右臂 CAN 通道实时状态（`UP`/`DOWN`/`BUS-OFF`、比特率、累计错误）及宿主机级 CAN 启停 |
| **电机维护** | 安全回零 / 停止回零、设零、全轴测试、16 电机只读状态表与三标签维护设置（回零参数、显示单位、11 项参数 RAM/Flash 编辑器） |
| **ROS 控制栈** | 仿真/真机切换、MIT/CSP/Speed 模式、四合一/轨迹/前向/实时笛卡尔拓扑、QP/DLS/FD 求解器、模块化夹爪与 250 Hz 分频及总线负载估算 |
| **MoveIt** | 速度/加速度比例、起点容差设置与 `move_group_v2.launch.py` 生命周期管理 |
| **VR 接收** | 自动检测本机 IPv4 供 Pico 填地址，一键联启 `openarmx_teleop_bridge_vr_node` 与 `vr_cartesian_rt_mapper`，并实时监视左右手帧率 |
| **笛卡尔轨迹 CTC** | 独立托管双臂 `openarmx_cartesian_trajectory_adapter`（当四合一栈已内置 CTC 时自动防止重复启动） |
| **诊断页** | 展示互锁状态、ROS 节点/控制器/Action 快照，支持经 PID 身份核验的残留 OpenArmX 进程一键清理 |

关于 `openarmx_arm_driver` 语义化 API、互锁规则、安全回零状态机、双 Qt JSON 行通信协议及 15 个 CLI 脚本清单，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
