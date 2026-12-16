# openarmx_manager — 技术详解

[English Reference](REFERENCE.md) | [套件简介 (CN)](README_CN.md) | [Package Overview (EN)](README.md)

**版本**：`V6.1`

## 1. 核心架构与双进程隔离机制

`openarmx_manager` 包含两个纯 Python 源码包（`openarmx_arm_driver` 与 `openarmx_manager`，Python >= 3.10，根目录含 `COLCON_IGNORE`），安装 `requirements.txt` 依赖后即可直接通过 `python3` 运行，无需创建独立虚拟环境或打包安装。

### 1.1 双 Qt / 双进程隔离设计

- **主界面进程（`python3 openarmx_manager_gui.py`，PySide6 / Qt 6）**：入口为 `openarmx_manager.app:main`。主进程不导入任何 `rclpy` 或 `PyQt5` 模块，所有底层 CAN 维护直接经 `openarmx_arm_driver` 完成，即便宿主机未安装 ROS 2 也可独立运行。
- **独立 ROS 2 辅助子进程（`/usr/bin/python3`，`rclpy` + `PyQt5.QtCore`）**：由 `RosConsoleBridge`（`openarmx_manager/utils/ros_console_bridge.py`）通过 `QProcess` 执行 `/bin/bash -c 'source "$1" && source "$2" && exec /usr/bin/python3 -u "$3" "$4"'` 启动 `openarmx_manager/scripts/ros_console_backend.py`，彻底隔离主界面 PySide6（Qt 6）与系统 ROS Humble 的 `rclpy` / PyQt5 环境。
- **自包含后端模块（`openarmx_manager/ros_backend/`）**：完整内化 `backend.py`（`RosWorker`、`full_name`）、`process.py`（`ManagedProcess`）、`schema.py`（参数目录与启动校验）与 `monitor.py`（`decode_state` 等），不依赖任何外部调试 GUI 包。
- **跨进程通信协议**：基于标准输入/输出的 UTF-8 换行 JSON 协议：
  - 指令（GUI → 后端）：`start_control`、`stop_control`、`start_moveit`、`stop_moveit`、`start_bridge`、`stop_bridge`、`start_ik`、`stop_ik`、`read`、`set`、`read_pipeline`、`set_pipeline`、`focus_rviz`、`shutdown`。
  - 事件（后端 → GUI）：`ready`、`graph`、`snapshot`、`process`、`parameters`、`pipeline_parameters`、`error`、`log`。
- **安全边界**：辅助进程内的 `ConsoleWorker` 仅做只读观测、进程编排与参数服务读写，**不暴露任何运动控制发布者**。

### 1.2 XDG 持久化路径（`openarmx_manager/paths.py`）

| 数据项 | 解析顺序 / 默认路径 |
| --- | --- |
| 用户配置目录 | `$OPENARMX_CONFIG_DIR` → `$XDG_CONFIG_HOME/openarmx` → `~/.config/openarmx`（目录权限 `0o700`，经 `mkstemp` + `os.replace` 原子写入） |
| 运行状态目录 | `$OPENARMX_STATE_DIR` → `$XDG_STATE_HOME/openarmx` → `~/.local/state/openarmx` |
| 电机参数写入前备份 | `<state_dir>/motor_parameter_backups/<side>_<timestamp_ns>.json` |
| 托管子进程日志 | `~/.ros/log/openarmx_manager/` |
| ROS 工作区 setup | `$OPENARMX_WS/install/setup.bash` → 上溯首个含 `src/` + `install/setup.bash`（或 `src/openarmx_ros2`）的工作区根目录 → 相对路径 `install/setup.bash` |

---

## 2. `openarmx_arm_driver` 架构与 CAN 协议

纯 Python 实现，零 ROS / Qt / NumPy 依赖（`python-can>=4.0`、`PyYAML>=6.0`）。

### 2.1 电机型号与硬限值（`openarmx_arm_driver/config/motor_config.yaml`）

| 关节 | 电机型号 | 位置量程 | 力矩范围 | 速度上限 | 电流上限 | Kp 范围 | Kd 范围 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| J1–J2 | `OB04` | `±12.57 rad` | `±120.0 N·m` | `±15.0 rad/s` | `90.0 A` | `0–5000` | `0–100` |
| J3–J4 | `OB03` | `±12.57 rad` | `±60.0 N·m` | `±20.0 rad/s` | `43.0 A` | `0–5000` | `0–100` |
| J5–J8 | `OB00` | `±12.57 rad` | `±14.0 N·m` | `±33.0 rad/s` | `16.0 A` | `0–500` | `0–5` |

### 2.2 闭源电机 CAN 通信协议封装（`openarmx_arm_driver` 二进制 Wheel）

底层 CAN 帧编码、内部参数寻址与反馈解包统一封装在预编译的 `openarmx_arm_driver` 二进制 `.whl` 安装包中，上层通过语义化 Python API 调用：

| 功能分类 | SDK 接口 | 功能说明 |
| --- | --- | --- |
| MIT 运控 | `mit_motion_control` / `Arm.move_joints_mit` | 五参实时运控（`pos`、`vel`、`kp`、`kd`、`torque`） |
| 状态与遥测 | `get_motor_status_readonly` / `decode_fresh_status_frame` | 只读状态查询与反馈解码（角度、转速、力矩、温度、模式 Reset/Cali/Motor 及故障掩码） |
| 生命周期与零位 | `enable_motor` / `disable_motor` / `set_motor_zero` / `set_motor_canid` | 电机使能、失能停止、机械零位标定与 CAN ID 重分配（`1–127`） |
| 内部参数读写 | `MotorParameterClient.read_by_name` / `write_and_verify_by_name` | 按语义名称进行带型号限幅校验的参数读取与写后强制回读校验（`cur_kp`、`cur_ki`、`cur_filt_gain`、`loc_kp`、`spd_kp`、`spd_ki`、`spd_filt_gain`、`acc_rad`、`limit_spd`、`limit_cur`、`canTimeout`） |
| Flash 持久化 | `MotorParameterClient.save_to_flash` | 将已校验修改的参数持久化保存至电机非易失 Flash |

### 2.3 高层封装类

- **`Arm`（`openarmx_arm_driver.Arm`）**：单臂 SocketCAN 封装（`can.Bus(bustype='socketcan')`、自动应用 `arm_direction_config.yaml` 方向系数、支持 `enable`/`disable`、`set_mode(mode, motor_id)`、MIT/CSP 控制与状态读取）。
- **`Robot`（`openarmx_arm_driver.Robot`）**：双臂封装（默认 `right_can_channel='can0'`、`left_can_channel='can1'`），提供 `set_mode_all`、`set_mode_left`、`set_mode_right`、`enable_all`、`disable_all`、`move_joints_mit`、`move_all_to_zero` 与 `shutdown()`。
- **`MotorParameterClient`（`openarmx_arm_driver.MotorParameterClient`）**：带型号限幅校验的 `read_by_name()`、写后强制回读校验的 `write_and_verify_by_name()` 以及显式 `save_to_flash()`。
- **`send_extended_frame_with_retry`**：在返回 `state != 0` 或 `CANTimeoutError` 时按 `max_retries` 自动重试，耗尽后抛出 `CANTimeoutError`（`CANTransmissionError` 直接抛出不重试）。

---

## 3. CAN 总线所有权互锁（`openarmx_manager/utils/ros_control_interlock.py`）

以**零 CAN 额外通信**防止 Python 维护与 ROS 2 `ros2_control` 双主冲突：

1. **OS 文件锁探测（`probe_can_lock`）**：对 C++ `openarmx_can::CANSocket` 持有的 `/tmp/openarmx_can_<iface>.lock` 执行非阻塞 `LOCK_EX | LOCK_NB` 检测。
2. **`/proc` 进程与参数扫描**：遍历 `/proc/<pid>/{cmdline,stat}`（过滤僵尸进程）并解析 `robot_description` 与 `--params-file` 中的 `<ros2_control>` 标签，精准区分 `openarmx_hardware/*`（仅按实际占用通道阻断）与 `mock_components/GenericSystem`（不阻断物理 CAN）。
3. **三层总线包装器**：
   - `InterlockedBus`：ROS 2 占用目标通道时拦截 Python 侧全部运动/使能/失能/设零帧，并锁存 `_blocked_reason` 直至新任务调用 `reset_interlock()`。
   - `MotorStatusBus`：通过 SDK `is_readonly_status_request_frame()` 例外放行 J1–J8 只读状态查询帧，使 ROS 2 运行期间仍可检查电机角度与故障。
   - `MotorParameterBus`：通过 SDK `is_allowed_parameter_frame()` 例外放行白名单内参数读取、写入与存 Flash，同时继续拦截运动/使能/设零帧。
4. **身份校验安全停机（`stop_openarmx_launch`）**：发送信号前复核进程 `(cmdline, start_time)` 防止 PID 复用误杀，按 `SIGINT`（5 s）→ `SIGTERM`（2 s）→ `SIGKILL`（0.5 s）逐级清理目标进程树。

---

## 4. 协同安全回零引擎（`openarmx_manager/homing/`）

由 `RobotWorker._go_home` 调度，包含 7 个协同模块（`csp_home.py`、`slow_home.py`、`home_motion.py`、`home_feedback.py`、`home_setup_io.py`、`home_transport.py`、`home_stop.py`）：

- **起跳门禁**：双臂全部 16 轴（J1–J8）均须无故障且位于零点 `±90°` 以内。
- **CSP 安全切入（`csp_home.py` + `home_setup_io.py`）**：预检 `limit_cur`/`limit_spd`/`loc_kp`/`spd_kp`/`spd_ki`（绝不修改增益、电流限值、零位或 Flash）；逐轴依次失能 → 确认 `Reset模式` 且无故障 → 切换 CSP 模式并回读确认 → 校验 `limit_spd` → 核对高精度机械位置与状态帧角度偏差 `<= 0.05°` → 失能态写入当前位置参考并回读确认 `<= 1e-4 rad` → 使能并确认跳变 `<= 1°`。配置后续轴期间，`SetupBus` 将阻塞接收切片为 `5 ms` 并为已使能轴持续发送保活帧。
- **轨迹生成与循环保护（`slow_home.py`、`home_motion.py`、`home_feedback.py`、`home_transport.py`）**：
  - 五次多项式最小加加速度轨迹 `10u³ - 15u⁴ + 6u⁵`（速度 `0.5–10.0 deg/s`、加速度 `5.0 deg/s²`、最短 `2.0 s`；MIT 模式首 `1.0 s` 平滑爬升 `Kp`）。
  - 单轴 `50 Hz` 发送节拍、单总线 `>= 0.5 ms` 帧间隔、`ENOBUFS`/`EAGAIN` 背压重试（预算 `60 ms`）、基于 SocketCAN 内核时间戳过滤历史旧帧。
  - 反馈年龄 `> 120 ms` 或总线背压时冻结参考进度；反馈年龄 `> 150 ms` 或任意轴跟踪误差 `> 10°` 立即中止。
  - 全部轴连续 `0.5 s` 满足距零点 `<= 1.0°` 且帧间变化 `<= 0.1°` 判定到位。
- **验证式停机（`home_stop.py`）**：优先通过 `send_motor_stop_frame()` 向全部轴发送失能帧，随后逐轴读取新鲜反馈确认全部回到 `Reset模式` 且 `fault_code == 0`。

---

## 5. ROS 2 编排与子进程生命周期

### 5.1 托管进程槽位（`openarmx_manager/scripts/ros_console_backend.py`）

| 槽位 | 启动目标 | 核心前置校验 |
| --- | --- | --- |
| `control` | 临时 `/tmp/openarmx_manager_*.launch.py` → `openarmx.control_v2.launch.py`（或 `launch/modules/{left,right}_gripper.launch.py`） | 节点图 `< 2 s`、同命名空间无既有 `controller_manager`、真机过 CAN 互锁、`95 s` 活动控制器就绪超时 |
| `moveit` | `ros2 launch openarmx_bimanual_moveit_config move_group_v2.launch.py` | 双臂轨迹控制器 + `/follow_joint_trajectory` + `robot_description` + 无 VR 映射或外部发布者冲突 |
| `bridge` | 临时 `/tmp/openarmx_vr_bridge_*.launch.py` 同时联启 `openarmx_teleop_bridge_vr_node` 与 `vr_cartesian_rt_mapper` | 命名空间与冲突检查；原生适配 `unified` / `cartesian_rt` |
| `ik` | `ros2 run openarmx_cartesian_vr_adapter vr_cartesian_rt_mapper --ros-args --params-file <tmp.yaml>` | 检测到活动/待机 `*_cartesian_controller` 且无 MoveIt/发布者冲突 |
| `ctc` | `ros2 launch <临时 openarmx_auto_ctc_*.launch.py>`（`openarmx_cartesian_trajectory_adapter`） | 随纯 `trajectory` 轨迹控制栈自动联动拉起（`unified` / `cartesian` 已由 `openarmx.control_v2.launch.py` 内置拉起）；停止控制栈时优先自动停止 |

- **有序停机**：按 `ik → moveit → bridge → control` 逐级停止（会话 PGID 级 `SIGINT` → 5 s `SIGTERM` → 8 s `SIGKILL`）；标准输入 EOF 或 `SIGTERM` 自动触发全量清理并删除 `/tmp/openarmx_*` 临时文件。
- **模块化启动与总线负载估算（`utils/modular_launch_builder.py`）**：支持 `control_v2` 与单侧独立夹爪拓扑、分侧控制模式覆盖、`openarmx_hand` / `none`、共享/独立 CAN、250 Hz 夹爪分频（`1..50`，默认 `5` = `50 Hz`）及峰值总线负载估算（经典 CAN `150 us`/帧、CAN-FD `65 us`/帧，红线 `<= 65%`）。

### 5.2 电机底层参数编辑器（`ui/MotorParameterDialog.py`）

- 嵌入在维护设置第 3 标签页，通过 `MotorParameterBus` 复用机械臂总线。
- 支持 11 项参数（`cur_kp`、`cur_ki`、`cur_filt_gain`、`loc_kp`、`spd_kp`、`spd_ki`、`spd_filt_gain`、`acc_rad`、`limit_spd`、`limit_cur` 及可选 `canTimeout`，步进 `0.05 ms/tick`）。
- 要求 J1–J8 必选参数完整回读后方可解锁写入，内置完整撤销/重做栈、写入前自动 JSON 快照备份，并严格区分**「仅写入运行时参数（不存 Flash）」**与**「写入校验并发送 Flash 保存」**（仅对已修改关节发送 Flash 持久化保存帧）。

---

## 6. 独立命令行工具清单（`scripts/`）

直接执行 `python3 scripts/<脚本名>.py`（各 SDK 脚本会自动将仓库根目录加入 `sys.path`，无需设置 `PYTHONPATH`）：

| 脚本 | 依赖 | 用途 |
| --- | --- | --- |
| `inspect_sdk.py` | 纯 Python SDK | 输出 SDK 版本（`V6.1`）、模块路径及 J1（`OB04`）限值 JSON |
| `en_all_can.py` / `dis_all_can.py` | 纯 Python SDK | 批量启用 / 关闭所有检测到的 SocketCAN 接口（`1 Mbps`） |
| `check_motor_status.py` | 纯 Python SDK | 自动配对 CAN 通道（`can0`=右臂、`can1`=左臂）并打印 16 电机状态 |
| `en_all_motors.py` / `dis_all_motors.py` | 纯 Python SDK | 批量使能 / 失能配对机器人全部电机 |
| `set_motor_zero.py` | 纯 Python SDK | 交互式批量设置机械零位 |
| `control_motor_gohome.py` | 纯 Python SDK | 简易 MIT 回零脚本（`can0`=右臂、`can1`=左臂，退出调用 `robot.shutdown()`） |
| `test_motor_one_by_one.py` / `test_motor_all_random.py` | 纯 Python SDK | 逐轴与随机多轴台架测试脚本 |
| `test_motor_one_MIT.py` / `test_motor_one_hold_MIT.py` | 纯 Python SDK | 单轴 MIT 运动与保持测试 |
| `test_motor_one_CSP.py` / `test_motor_one_CSP_hold.py` | 纯 Python SDK | 单轴 CSP 运动与保持测试 |
| `control_arms_grippers_action.py` | ROS 2（`rclpy`） | `FollowJointTrajectory` 与 `GripperCommand` Action 调用示例 |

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
