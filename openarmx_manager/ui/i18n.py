"""Small, dependency-free Qt translation helpers used by every manager page."""
from __future__ import annotations

from pathlib import Path
from typing import Mapping
import re
import yaml
from PySide6.QtWidgets import (QAbstractButton, QComboBox, QGroupBox, QLabel,
                               QLineEdit, QMenu, QTabWidget, QWidget, QPlainTextEdit,
                               QTableWidget)
from PySide6.QtGui import QAction
from PySide6.QtCore import Qt


# Text that was historically created directly in pages.  Keeping this table
# here lets old pages participate in live language switching while they are
# migrated to keyed resources.  Technical identifiers are intentionally absent.
STATIC_TRANSLATIONS = {
    '设备与连接': 'Devices & Connections', '查看双臂 CAN 接口状态，并执行接口级操作': 'View both-arm CAN interface status and perform interface operations',
    '刷新状态': 'Refresh status', '状态待检查': 'Status not checked', '尚未检查': 'Not checked',
    '点击“检查状态”读取接口状态': 'Click “Check status” to read the interface state',
    'CAN 接口管理': 'CAN interface management', '作用范围：本机全部真实 CAN 接口，包含其他机器人绑定的接口。': 'Scope: all real CAN interfaces on this host, including interfaces assigned to other robots.',
    '真机控制栈占用接口时，启用和禁用操作自动锁定；可将鼠标移到按钮查看原因。': 'Enable and disable operations are locked while the real control stack owns the interfaces; hover for the reason.',
    '连接与使用说明': 'Connection and usage', '运行诊断': 'Runtime diagnostics',
    '停止 ROS2 Launch': 'Stop ROS2 Launch', '正在停止…': 'Stopping…', '停止回零': 'Stop homing',
    '仿真硬件 Fake': 'Fake simulation hardware', '真机硬件 CAN': 'Real hardware CAN',
    '双臂': 'Both arms', '左臂': 'Left arm', '右臂': 'Right arm',
    '运行环境': 'Runtime environment', '启用手臂': 'Enabled arms', '控制模式': 'Control mode', '执行方式': 'Execution',
    'Forward · 实时指令': 'Forward · real-time commands', 'Trajectory · 轨迹动作': 'Trajectory · trajectory action',
    '启动控制栈': 'Start control stack', '停止自有控制栈': 'Stop own control stack', '查看启动配置': 'View launch configuration',
    '启动命令与接口说明': 'Command and interface details', '复制命令': 'Copy command',
    '启动命令（可复制）': 'Launch command (copyable)', '命令接收接口与数据说明': 'Command interfaces and data',
    '启动配置': 'Startup configuration', '运行参数': 'Runtime parameters', '读取实际参数': 'Read actual parameters',
    '应用修改并读回': 'Apply and read back', '导出实际参数': 'Export actual parameters', '目标控制器': 'Target controller',
    '尚未取得参数目录。': 'Parameter catalog is not available yet.', '读取实际控制器模式和速度控制律。': 'The actual controller mode and velocity law have not been read.',
    'ROS 控制栈': 'ROS control stack', '连接 ROS 环境（只读）': 'Connect ROS environment (read-only)', '⚙ ROS 环境': '⚙ ROS environment',
    '连接 ROS 环境': 'Connect ROS environment', '断开 ROS 环境': 'Disconnect ROS environment', 'ROS 未连接。电机维护与内部参数功能不依赖 ROS。': 'ROS is not connected. Motor maintenance and internal parameters do not depend on ROS.',
    '启动接收器': 'Start receiver', '停止自有接收器': 'Stop own receiver', '启动 IK': 'Start IK', '停止自有 IK': 'Stop own IK',
    '⚙ 启动参数': '⚙ Startup parameters', '读取当前参数': 'Read current parameters', '写入运行参数（不保存 Flash）': 'Write runtime parameters (no Flash)',
    '写入、校验并发送 Flash 保存': 'Write, verify and save to Flash', '电机参数操作': 'Motor parameter operation',
    '电机内部参数读写（独立 CAN）': 'Motor internal parameters (direct CAN)', '电机内部参数': 'Internal motor parameters',
    '电机维护设置': 'Motor maintenance settings', '在此直接读取和编辑 J1–J8 的电机参数。表格复用当前机器人 CAN 连接；写入前请停止运动并确认机械臂处于安全状态。': 'Read and edit J1–J8 motor parameters here. The table reuses this robot’s CAN connection; stop motion and confirm a safe robot posture before writing.',
    '连接机器人后，电机参数表格会显示在这里。': 'Connect the robot to show the motor parameter table here.', '全部填入默认值': 'Fill all defaults',
    '参数说明': 'Parameter notes',
    '• 直接 SocketCAN 读取 J1–J8，不依赖 ROS 2、MIT 控制器或参数服务。': '• Reads J1–J8 directly through SocketCAN; ROS 2, the MIT controller, and parameter services are not required.',
    '• 黄色表示界面有未应用修改；橙色表示运行参数已写入，Flash 持久性需安全重启后复读。': '• Yellow means unapplied edits; orange means runtime parameters were written. Verify Flash persistence after a safe restart.',
    '• 先读取，再修改；RAM 写入不保存 Flash；Flash 只提交已修改项目。': '• Read first, then edit. RAM writes do not save Flash; Flash writes submit only changed items.',
    '• 写入前请停止运动并确认机械臂安全；看门狗未读回时保持禁用。': '• Stop motion and confirm a safe robot posture before writing; an unread watchdog remains disabled.',
    '回零设置': 'Homing settings', '监控单位': 'Monitor units', '电机参数': 'Motor parameters',
    '确定': 'OK', '取消': 'Cancel', '保存': 'Save',
    '打开电机参数编辑器': 'Open motor parameter editor',
    '在这里打开独立的电机参数编辑器。编辑器会复用当前机器人已打开的 CAN 连接，支持读取、修改、校验和 Flash 保存 J1–J8 参数。打开前请停止运动并确认机械臂处于安全状态。': 'Open the standalone motor parameter editor here. It reuses this robot’s existing CAN connection and supports reading, editing, verifying, and saving J1–J8 parameters to Flash. Stop motion and make sure the robot is safe before opening it.',
    '接口 UP 仅表示系统接口已启用，不代表 J1–J8 已有电机反馈；请到“电机维护”检查。\n机器人添加、自动配对与手工配对位于顶部“机器人”菜单；每个机器人独立绑定左右 CAN。\n电机内部参数位于“电机维护”页面右上角齿轮的“电机参数”选项卡；ROS 功能需要在“ROS 控制栈”页单独连接环境。\n打开此页和刷新状态只检查接口，不会连接电机或发送使能、运动指令。': 'Interface UP only means the system interface is enabled; it does not confirm motor feedback for J1–J8. Check Motor Maintenance.\nAdd robots and pair CAN channels from the Robot menu; each robot has its own left/right CAN assignment.\nInternal motor parameters are in the Motor Parameters tab opened from the upper-right gear on the Motor Maintenance page. Connect to ROS separately on the ROS Control Stack page.\nOpening this page and refreshing status only checks interfaces; it does not connect to motors or send enable/motion commands.',
    '欢迎': 'Welcome', '电机维护': 'Motor maintenance', '诊断': 'Diagnostics', '日志': 'Logs',
    '连接 ROS 后获取当前安装版本的参数目录。': 'Connect to ROS to discover parameters from the current installation.',
    '＋ 添加机器人': '＋ Add Robot',
    'ROS 控制栈': 'ROS control stack', '实际状态：未知；选择框仅表示下次启动配置。': 'Actual state: unknown; selections apply to the next launch only.',
    '连接环境': 'Connect environment', '连接 ROS 后读取实际配置。': 'Connect to ROS to read the active configuration.',
    '启动配置 · MIT / CSP / Speed · Forward / Trajectory': 'Bringup · MIT / CSP / Speed · Forward / Trajectory',
    '运行参数': 'Runtime parameters', '启动配置': 'Startup configuration', 'MoveIt · 连接当前机器人已有轨迹栈': 'MoveIt · connect to the active robot trajectory stack',
    '先连接 ROS 环境，并启动 MIT/CSP Trajectory 控制栈。': 'Connect to ROS and start the MIT/CSP Trajectory control stack first.',
    '确认启动真机 IK': 'Confirm real-robot IK',
    '即将启动 IK 节点并发布关节参考。请确认机械臂及周围空间安全、当前输入源已经处于安全状态。': 'The IK node is about to start and publish joint references. Confirm that the robot, workspace, and current input source are safe.',
    '⚙ 关联参数': '⚙ Startup parameters',
    '命名空间：/；仅修改下次启动配置，不切换当前控制模式。': 'Namespace: /; changes apply on next launch and do not switch the active control mode.',
    '波特率 — · CAN Error —': 'Bitrate — · CAN error —',
    '未检测到真机 ROS2 控制栈；允许本软件直接操作 CAN。': 'No real-robot ROS 2 control stack detected; direct CAN operations are allowed.',
    '成都长数机器人有限公司': 'Oribot Intelligent Robotics Co., Ltd.',
    '关联参数': 'Startup parameters',
    '回零设置': 'Homing settings',
    '监控单位': 'Monitor units',
    '最近检查 ': 'Last checked ',
    '波特率 ': 'Bitrate ',
    '累计错误 ': 'Total errors ',
    '接口可用': 'interfaces available',
    '实际控制器模式和速度控制律': 'active controller mode and velocity law',
    '命名空间：': 'Namespace: ',
    '仅修改下次启动配置': 'changes apply on next launch only',
    '不切换当前控制模式。': 'the active control mode is unchanged.',
    '读取实际控制器模式和速度控制律。': 'Read the active controller mode and velocity law.',
    '尚未取得参数目录。': 'Parameter catalog is not available yet.',
    '尚未取得参数目录。读取实际控制器模式和速度控制律。': 'Parameter catalog is not available yet. Read the active controller mode and velocity law.',
    '尚未读取实际控制器模式和速度控制律。': 'The active controller mode and velocity law have not been read yet.',
    '停止 IK': 'Stop IK', '停止 VR 接收器': 'Stop VR receiver',
    'VR 接收启动参数': 'VR receiver startup parameters', 'IK 启动参数': 'IK startup parameters',
    '确定只保存下次启动配置；当前运行参数不变。': 'OK saves settings for the next launch; active runtime parameters remain unchanged.',
    '接收器运行参数只读；修改启动配置后重启生效。': 'Receiver runtime parameters are read-only; restart to apply startup configuration changes.',
    '先读取实际值；黄色表示未应用修改。算法及输出格式一起原子应用。': 'Read actual values first; yellow indicates unapplied edits. Algorithm and output format are applied atomically.',
    'ROS 控制栈': 'ROS control stack', 'Bringup · MIT / CSP / Speed · Forward / Trajectory': 'Bringup · MIT / CSP / Speed · Forward / Trajectory',
    '下次启动配置 · 随上方选择联动更新': 'Next launch configuration · updates with the selections above',
    '查看 launch 参数文本（只读）': 'View launch parameter text (read-only)', '导入启动配置': 'Import launch configuration', '导出启动配置': 'Export launch configuration',
    'MIT 扭矩补偿': 'MIT torque compensation', '启用内部 RNEA 动力学补偿': 'Enable internal RNEA dynamics compensation',
    'MIT 扭矩补偿': 'MIT torque compensation', '读取实际参数': 'Read actual parameters', '应用修改并读回': 'Apply changes and read back',
    '环境已连接': 'Environment connected', '环境和命名空间在本次连接期间锁定；请先停止自有进程并断开后台。': 'Environment and namespace are locked for this session; stop owned processes and disconnect the backend first.',
    '关闭前确认安全': 'Confirm safe shutdown', '关闭前确认': 'Confirm before closing',
    '的 ROS 控制节点仍在运行。确认机械臂已有安全支撑，并停止本软件启动的节点后退出？': ' still has ROS control nodes running. Confirm the robot is safely supported and stop nodes started by this application before exiting?',
    '检测到节点：': 'Detected nodes: ', '外部启动的节点不会被本软件强制终止。': 'Externally started nodes will not be force-terminated by this application.',
    '的 ROS 节点仍可能在运行，但 ROS 后台当前不可用，无法由本软件确认并停止。': ' may still have ROS nodes running, but the ROS backend is unavailable and this application cannot verify or stop them.',
    '是否仍要退出？建议先从 ROS2 Launch 或终端停止这些节点。': 'Exit anyway? Stop these nodes from ROS2 Launch or a terminal first.',
    '确认安全后启动真机': 'Confirm safety before starting real hardware', '确认机械臂处于安全位置': 'Confirm the robot is in a safe position',
    '停止 MoveIt': 'Stop MoveIt', '确认停止本软件启动的 MoveIt / RViz？正在执行的规划任务会中断。': 'Stop the MoveIt / RViz instances started by this application? Active planning will be interrupted.',
    '操作未完成': 'Operation incomplete', '实际控制器模式：': 'Actual controller mode: ', '实际状态：': 'Actual state: ',
    '运行环境': 'Runtime environment', '启用手臂': 'Arms to activate', '控制模式': 'Control mode', '执行方式': 'Execution mode',
    '仿真硬件 Fake': 'Fake simulation hardware', '真机硬件 CAN': 'Real hardware CAN', '双臂': 'Both arms', '左臂': 'Left arm', '右臂': 'Right arm',
    'Forward · 实时指令': 'Forward · real-time commands', 'Trajectory · 轨迹动作': 'Trajectory · trajectory actions',
    '读取实际控制器模式和速度控制律。': 'Read the active controller mode and velocity law.',
    '请在控制栈页面连接 ROS 环境。': 'Connect to the ROS environment on the Control Stack page.',
    'VR 接收': 'VR Receiver', '通用 IK': 'General IK', 'IK 逆运动学': 'Inverse Kinematics · IK',
    '响应模式': 'Response mode', '精准模式': 'Precision mode', '快速模式': 'Fast mode',
    'Pico UDP → ROS 姿态与按键': 'Pico UDP → ROS pose and buttons', '独立于输入源，可接收 VR 或控制面板目标并输出关节参考': 'Independent of the input source. Accepts VR or control-panel targets and publishes joint references.', '输入目标 → 双臂关节参考 · 复用当前 Forward 控制栈': 'Input targets → dual-arm joint references · uses the active Forward control stack',
    '运行诊断': 'Runtime diagnostics', '真机控制栈占用接口时，启用和禁用操作自动锁定；可将鼠标移到按钮查看原因。': 'Enable/disable operations are locked while the real control stack owns the interfaces; hover over a button for details.',
    '接口 UP 仅表示系统接口已启用，不代表 J1–J8 已有电机反馈；请到“电机维护”检查。': 'Interface UP only means the system interface is enabled; it does not confirm motor feedback for J1–J8. Check Motor Maintenance.',
    '机器人添加、自动配对与手工配对位于顶部“机器人”菜单；每个机器人独立绑定左右 CAN。': 'Add robots and pair CAN channels from the Robot menu; each robot has its own left/right CAN assignment.',
    '电机内部参数位于侧栏左下角；ROS 功能需要在“ROS 控制栈”页单独连接环境。': 'Motor parameters are at the bottom of the sidebar; connect to ROS separately on the ROS Control Stack page.',
    '打开此页和刷新状态只检查接口，不会连接电机或发送使能、运动指令。': 'Opening this page and refreshing status only checks interfaces; it does not connect to motors or send enable/motion commands.',
    '只读刷新当前机器人左右臂绑定的 CAN 接口状态。': 'Read-only refresh of CAN interface status assigned to this robot.',
    '回零设置': 'Homing settings', '监控单位': 'Monitor units', 'CSP 位置模式（默认）': 'CSP position mode (default)',
    'MIT 运控模式': 'MIT motion control mode', '位置单位': 'Position unit', '速度单位': 'Velocity unit', '度 (°)': 'Degrees (°)', '弧度 (rad)': 'Radians (rad)',
    '度每秒 (°/s)': 'Degrees per second (°/s)', '弧度每秒 (rad/s)': 'Radians per second (rad/s)',
    '仅改变表格显示单位，已有读数在确定后立即转换；不改变控制指令。': 'Changes table display units only; existing readings convert immediately on confirmation. Commands are unchanged.',
    '设置只作用于当前页面，不访问CAN。': 'This setting applies to this page only and does not access CAN.',
    '选择手臂': 'Select arm', '电机': 'Motor', '读取当前参数': 'Read current parameters',
    '选择手臂后读取真实 CAN 参数；预填值仅作参考，不代表电机当前值。': 'Select an arm and read actual CAN parameters. Prefilled values are references, not current motor values.',
    '只把所选手臂 J1–J8 的驱动预设值填入界面，不写入电机；确认无误后再单独点击 Flash 保存。': 'Fills the UI with driver presets for J1–J8 on the selected arm; it does not write to motors. Verify values before saving to Flash.',
    '写入运行参数（不保存 Flash）': 'Write runtime parameters (do not save Flash)',
    '写入、校验并发送 Flash 保存': 'Write, verify, and save to Flash',
    '撤销最近一次界面参数修改；不会向电机发送指令。': 'Undo the last parameter edit in the UI; no motor command is sent.',
    '重做最近一次撤销的界面参数修改；不会向电机发送指令。': 'Redo the last undone parameter edit in the UI; no motor command is sent.',
    '空闲': 'Idle', '任务启动': 'Operation started', '需要先完整读取': 'Read all parameters first',
    '参数事务正在进行': 'Parameter transaction in progress', '没有检测到参数改动；未写入 CAN，也未发送 Flash 保存帧。': 'No parameter changes detected; nothing was written to CAN and no Flash-save frame was sent.',
    '撤销': 'Undo', '重做': 'Redo', '手臂': 'Arm', '型号': 'Model', 'CAN 状态': 'CAN status',
    '关节': 'Joint', '位置 (°)': 'Position (°)', '温度 (°C)': 'Temperature (°C)', '状态': 'Status', '未读取': 'Not read',
    '读取当前参数': 'Read current parameters', '全部填入默认值': 'Fill all defaults',
    '未连接 ROS，连接后自动发现控制器': 'ROS is disconnected; connect to discover controllers',
    'ROS 发现信息已过期，等待刷新': 'ROS discovery information is stale; waiting for refresh',
    '未发现可调试的 Forward 控制器': 'No debuggable Forward controller found',
    '请输入机器人名称:': 'Enter robot name:', '请选择右臂CAN通道:': 'Select the right-arm CAN channel:',
    '请选择左臂CAN通道:': 'Select the left-arm CAN channel:',
    '脚本文件名:': 'Script filename:', '请选择脚本文件路径...': 'Select a script path...',
    '请输入sudo密码...': 'Enter the sudo password...', '请选择文件': 'Select a file',
    'CAN 看门狗：输入和显示均为毫秒，0 = 关闭；0.05 ms = 1 tick。保存时自动换算为 uint32。': 'CAN watchdog is entered and shown in milliseconds; 0 disables it and 0.05 ms equals one tick. Converted to uint32 on save.',
    '仅改变表格显示单位，已有读数在确定后立即转换；不改变控制指令。\n设置只作用于当前页面，不访问CAN。': 'Changes table display units only; existing readings convert on confirmation. Commands are unchanged. Applies to this page only and does not access CAN.',
    '✓ 已刷新': '✓ Refreshed', '✓ 已扫描': '✓ Scanned', '✓ 已复制': '✓ Copied',
    '✓ 已填入默认值': '✓ Defaults filled', '无修改项': 'No changes',
    '检查中…': 'Checking…', '设置零点中…': 'Setting zero…', '测试中…': 'Testing…',
    '正在启动…': 'Starting…', '正在禁用…': 'Disabling…', '正在检查…': 'Checking…',
    '停止控制栈': 'Stop control stack', '正在启动控制栈…': 'Starting control stack…',
    '正在停止控制栈…': 'Stopping control stack…', '正在启动 MoveIt…': 'Starting MoveIt…',
    '正在停止 MoveIt…': 'Stopping MoveIt…', '停止接收器': 'Stop receiver',
    '正在启动接收器…': 'Starting receiver…', '正在停止接收器…': 'Stopping receiver…',
    '正在启动 IK…': 'Starting IK…', '正在停止 IK…': 'Stopping IK…',
    '末端配置、250Hz 分频与单件独立调试': 'End-effector, 250 Hz bus divider & solo bench options',
    '调试场景': 'Launch scenario', '侧别': 'Side', '单臂模式覆盖': 'Per-arm mode override',
    '末端执行器 (J8 / 裸法兰)': 'End-effector (J8 / bare flange)', '夹爪模式': 'Gripper mode',
    '末端通道与 250Hz 分频': 'End-effector bus & 250 Hz divider', '独立末端 CAN': 'Standalone EE CAN',
    '双足下肢对接槽位': 'Bipedal lower-body mount slot', 'MIT（默认）': 'MIT (default)',
    '跟随全局模式': 'Follow global mode', '左夹爪:': 'Left gripper:', '右夹爪:': 'Right gripper:',
    '8 号原装夹爪 (openarmx_hand)': 'J8 standard gripper (openarmx_hand)',
    '无内置夹爪 · 裸法兰 / 外部自研末端 (none)': 'No built-in gripper · bare flange / custom EE (none)',
    '同臂 CAN 时分 (shared_can)': 'Shared arm CAN (shared_can)',
    '独立 CAN (standalone_can)': 'Dedicated CAN (standalone_can)',
    # New streamlined ROS Control Stack labels & hints
    '初级模式': 'Basic',
    '高级模式': 'Advanced',
    '初级模式默认配置：双臂 · 四合一 · QP 求解 · 快速模式（切换至「高级模式」可自定义全部参数）。': 'Basic mode defaults: Both arms · Unified · QP solver · Fast mode (switch to Advanced to customize all options).',
    '初级模式：仅选择运行环境与控制模式（默认双臂 · 四合一 · QP 求解 · 快速模式）': 'Basic mode: choose runtime environment and control mode only (defaults: both arms · Unified · QP · Fast)',
    '高级模式：展开全部控制器功能、求解算法、响应速度与模块化高级配置': 'Advanced mode: expose all controller modes, solvers, response speeds, and modular settings',
    '仿真 (Fake)': 'Sim (Fake)',
    '真机 (CAN)': 'Real (CAN)',
    '速度 (Speed)': 'Speed',
    '控制器功能': 'Controller mode',
    '四合一': 'Unified',
    '轨迹控制': 'Trajectory',
    '关节实时': 'Joint RT',
    '笛卡尔实时': 'Cartesian RT',
    '笛卡尔求解算法': 'Cartesian solver',
    '默认响应速度': 'Default response speed',
    '启动 RViz2': 'Launch RViz2',
    '内部 RNEA 重力补偿': 'Internal RNEA gravity compensation',
    '高级设置（策略、末端配置与 250Hz 分频）': 'Advanced settings (policies, end-effector & 250 Hz divider)',
    'CTC 轨迹校验模式': 'CTC validation mode',
    '严格校验 (strict · 默认)': 'Strict validation (strict · default)',
    '尽量执行 (best_effort)': 'Best effort (best_effort)',
    '笛卡尔未收敛策略': 'Cartesian non-converged policy',
    '尽力而为 (best_effort · 默认)': 'Best effort (best_effort · default)',
    '保留最后 (hold_last)': 'Hold last (hold_last)',
    '严格执行 (strict)': 'Strict stop (strict)',
    '四合一：已内置 CTC 笛卡尔轨迹与 4 通道自动无缝切换，无需额外手动启动。': 'Unified: built-in CTC Cartesian trajectory and 4-channel auto-switching; no separate launch needed.',
    '轨迹控制：包含 MoveIt 关节轨迹，控制栈就绪后自动联动拉起 CTC 笛卡尔轨迹服务。': 'Trajectory: MoveIt joint trajectory with automatic CTC Cartesian trajectory launch on ready.',
    '关节实时：高频关节位置 / 速度 / MIT 实时控制通道。': 'Joint RT: high-rate real-time joint position / velocity / MIT command stream.',
    '笛卡尔实时：250 Hz 末端位姿 / 速度 / 导纳实时跟踪通道。': 'Cartesian RT: 250 Hz real-time end-effector pose / twist / wrench tracking.',
    '速度模式支持四合一、关节实时与笛卡尔实时（不支持纯轨迹动作）。': 'Speed mode supports Unified, Joint RT, and Cartesian RT (pure Trajectory is unavailable).',
    '常规控制栈 · 跟随上方启用手臂 (openarmx.control_v2.launch.py)': 'Standard control stack · follows arm selection above (openarmx.control_v2.launch.py)',
    '仅单左夹爪台架调试 · 不启手臂 (left_gripper.launch.py)': 'Solo left gripper bench test · no arms (left_gripper.launch.py)',
    '仅单右夹爪台架调试 · 不启手臂 (right_gripper.launch.py)': 'Solo right gripper bench test · no arms (right_gripper.launch.py)',
    '<b>左侧 (Left)</b>': '<b>Left side</b>',
    '<b>右侧 (Right)</b>': '<b>Right side</b>',
    '单臂模式': 'Arm mode',
    '末端执行器': 'End-effector',
    '总线与分频': 'Bus & divider',
    '无内置夹爪 · 裸法兰 (none)': 'No built-in gripper · bare flange (none)',
    '固定底座 / 标准双臂躯干 (openarmx_body)': 'Fixed base / standard dual-arm torso (openarmx_body)',
    '预留双足下肢法兰 pelvis_upper_mount (humanoid_stub)': 'Reserved bipedal mount pelvis_upper_mount (humanoid_stub)',
    # VR receiver subtitle
    'Pico UDP → ROS 姿态与按键 · 自动联动映射至 250 Hz 实时笛卡尔控制器与夹爪': 'Pico UDP → ROS pose & buttons · auto-mapped to 250 Hz Cartesian RT controller & grippers',
    # Device & Connection multi-CAN overview & status
    'UP · 已启用': 'UP · Active',
    'DOWN · 未启用': 'DOWN · Inactive',
    '未检测到接口': 'Interface not found',
    '接口未启用': 'Interface DOWN',
    '接口状态异常': 'Interface fault',
    '未检测到': 'Not detected',
    '请检查 CAN 适配器和连接线。': 'Check the CAN adapter and cables.',
    '系统接口为 DOWN，可在下方启用。': 'System interface is DOWN; enable it below.',
    '接口可用；电机反馈请到“电机维护”检查。': 'Interface ready; check motor feedback in Motor Maintenance.',
    '本机全部已发现 CAN 接口': 'All discovered host CAN interfaces',
    '接入多个 CAN 盒时，此处自动列出本机全部 can* 通道、链路状态及所属机器人/模块绑定。': 'Lists all host can* channels, link states, and robot/module bindings when multiple CAN adapters are connected.',
    '未绑定 / 其他通道': 'Unbound / other channel',
    '待检测': 'Pending',
    '0 个接口': '0 interfaces',
    '本机暂未检测到 SocketCAN 接口（can0/can1/…）。请检查 CAN 盒 USB 连接与驱动。': 'No SocketCAN interfaces (can0/can1/…) detected on this host. Check USB CAN adapters and drivers.',
    # Motor maintenance & settings dialogs
    '等待检查': 'Pending',
    '缺失 / 未响应': 'Missing / No reply',
    '高级': 'Advanced',
    '开始(S)': 'Start(S)',
    '看门狗 canTimeout\n(ms)': 'Watchdog canTimeout\n(ms)',
    '读取完成': 'Read OK',
    '写入读回完成': 'Write verified',
    '读取不完整': 'Incomplete read',
    '未读取/不完整': 'Unread / incomplete',
    '基础已读/看门狗未读回': 'Base read / watchdog unread',
    '回零模式': 'Homing mode',
    'CSP使用电机内部位置/速度环，MIT Kp/Kd不参与。切换前逐轴停止，校验模式及速度限制，以实测位置初始化目标。内部增益和限流保持当前值。': 'CSP uses the motor internal position/velocity loop (MIT Kp/Kd unused). Stops each axis before switching, validates mode and speed limits, and initializes target from measured position. Internal gains and current limits stay unchanged.',
    '回零速度上限': 'Homing speed limit',
    'CSP/MIT均适用，范围0.5–10°/s，默认10°/s（原CSP默认5°/s的2倍）。各轴平滑加减速；CSP夹爪保留当前更低限速。加速度仍为5°/s²，短距离不一定达到设定速度。': 'Applies to both CSP and MIT (0.5–10 °/s, default 10 °/s). Smooth per-axis acceleration/deceleration at 5 °/s²; CSP grippers keep their lower limit.',
    'MIT 回零 Kp': 'MIT homing Kp',
    '仅MIT模式：位置增益，越大纠正位置偏差的力越强，刚度也越高。首秒从不超过10平滑升至设定值。': 'MIT mode only: position stiffness gain. Ramps smoothly from ≤10 to the configured value during the first second.',
    'MIT 回零 Kd': 'MIT homing Kd',
    '仅MIT模式：速度增益，抑制实际速度与参考速度之间的偏差，提供阻尼；过大可能放大速度反馈噪声。': 'MIT mode only: velocity damping gain. Suppresses velocity tracking error; excessive values may amplify feedback noise.',
    '到位基础等待': 'Settle base timeout',
    '轨迹结束后保持零位并检查到位，不包含前面的运动时间；未到位轴仍持续收敛时自动延长。连续无进展达到此时间则停止，总等待上限为60秒与此值3倍中的较大值。': 'Holds zero and checks settling after trajectory completion (excluding motion time). Auto-extends while axes converge; stops if stalled for this duration (capped at max(60 s, 3×)).',
    '到位要求：各轴距零≤1°且连续稳定0.5秒。CSP按所选速度临时设置运行限速并读回校验，不写Flash。回零完成或手动停止后，全部电机失能并核验。\n确定后用于下一次回零；不会立即启动运动或修改机械零点。': 'Settling criterion: every axis within ±1° of zero for 0.5 s. CSP temporarily applies the chosen speed limit with readback (no Flash write). All motors are disabled and verified on completion or stop.\nTakes effect on the next homing run; does not move the robot or alter mechanical zero.',
}

PHRASE_TRANSLATIONS = {
    'ROS未连接': 'ROS disconnected', 'ROS已连接': 'ROS connected',
    'ROS发现信息陈旧': 'ROS discovery information is stale', 'ROS正在连接': 'Connecting to ROS',
    '无控制栈': 'No control stack', '外部控制栈': 'External control stack',
    '本软件拥有控制进程': 'Control process owned by this application', '启动/停止处理中': 'Starting/stopping',
    '实际状态：': 'Actual state: ', '活动控制器：': 'Active controllers: ',
    '尚无新鲜 FPC 运行反馈；不会使用启动选择框充当实测。': 'No fresh FPC runtime feedback; startup selections are not used as measurements.',
    '控制器模式: ': ' controller mode: ', '控制周期频率 ': ' control frequency ', '未知': 'unknown',
    '（FPC dt）': '(FPC dt)', '请连接 ROS 环境，等待新鲜发现信息': 'Connect to ROS and wait for fresh discovery information',
    '节点未在线': 'Node is offline', '节点发现中': 'Discovering node', '正在启动': 'Starting',
    '在线': 'Online', '外部节点': 'External node', '本软件启动': 'Started by this application',
    '活动配置：': 'Active configuration: ', '当前运行算法：': 'Running solver: ', '当前运行：': 'Running: ',
    '模式 = 精准模式': 'mode = Precision', '模式 = 快速模式': 'mode = Fast',
    '暂无新鲜输入': 'no fresh input', '下次启动：': 'Next start: ',
    '监听全部网卡': 'Listen on all network interfaces', '当前有线：': 'Wired: ',
    '当前无线：': 'Wireless: ', '未检测到活动网络地址': 'No active network address detected',
    '监听地址：': 'Listen address: ', 'UDP端口：': 'UDP port: ', '时间戳：': 'Timestamp: ',
    '参数目录。': 'parameter catalog.', '请释放两侧 Grip、结束按键动作后提交。': 'Release both Grips and buttons before applying.',
    '算法及输出格式一起原子应用。': 'Algorithm and output format are applied atomically.',
    '确定只保存下次启动配置；当前运行参数不变。': 'OK saves the next-start configuration; current runtime parameters are unchanged.',
    '环境连接用于发现控制栈和读取参数；启动控制栈需单独点击。': 'Connecting to the environment discovers the control stack and reads parameters; start the control stack separately.',
    '① 连接 ROS 环境 → ② 启动或发现控制栈 → ③ 选择目标控制器并读取实际参数。': '① Connect to ROS → ② Start or discover the control stack → ③ Select a controller and read its actual parameters.',
    '逐臂读取和提交，只修改当前选中控制器。黄色为未应用修改；缺失参数不可写。': 'Read and apply one arm at a time; only the selected controller is changed. Yellow marks unapplied edits; unavailable parameters cannot be written.',
    'CSP/JTC不支持 FPC 热写；MIT full 自带增益可覆盖控制器默认值；ROS 参数不会写入电机 Flash。': 'CSP/JTC do not support FPC live writes. MIT full gains can override controller defaults. ROS parameters are not written to motor Flash.',
    '执行后端：': 'Execution backend: ', 'MIT 内部 RNEA：': 'Internal MIT RNEA: ',
    '开启（下次启动；Forward / Trajectory 均适用）。': 'enabled (next launch; applies to Forward and Trajectory).',
    '关闭（下次启动；Forward / Trajectory 均适用）。': 'disabled (next launch; applies to Forward and Trajectory).',
    'J8 普通夹爪保持 MIT。': 'J8 standard grippers remain in MIT mode.',
    '内部 RNEA：开启': 'Internal RNEA: enabled', '内部 RNEA：关闭': 'Internal RNEA: disabled',
    '左臂': 'Left arm', '右臂': 'Right arm', '仿真硬件 Fake': 'Fake simulation hardware', '实时指令': 'real-time commands',
    '轨迹 Action 已发现，启动前再次校验控制器/模型。': 'Trajectory action discovered; controllers and model will be checked again before launch.',
    '等待当前命名空间双臂轨迹 Action 和控制器就绪。': 'Waiting for the dual-arm trajectory actions and controllers in this namespace.',
    '等待当前命名空间的双臂轨迹控制器。': 'Waiting for the dual-arm trajectory controllers in the current namespace.',
    '停止 MoveIt': 'Stop MoveIt', '启动 MoveIt': 'Start MoveIt',
    '先连接 ROS 环境，并启动 MIT/CSP Trajectory 控制栈。': 'Connect to ROS and start the MIT/CSP Trajectory control stack first.',
    '接口 UP 仅表示系统接口已启用，不代表 J1–J8 已有电机反馈；请到“电机维护”检查。': 'Interface UP only means the system interface is enabled; it does not confirm motor feedback for J1–J8. Check Motor Maintenance.',
    '机器人添加、自动配对与手工配对位于顶部“机器人”菜单；每个机器人独立绑定左右 CAN。': 'Add robots and pair CAN channels in the Robot menu; each robot has independent left/right CAN assignments.',
    '电机内部参数位于侧栏左下角；ROS 功能需要在“ROS 控制栈”页单独连接环境。': 'Motor parameters are at the bottom of the sidebar. Connect to ROS separately from the ROS Control Stack page.',
    '打开此页和刷新状态只检查接口，不会连接电机或发送使能、运动指令。': 'Opening this page and refreshing status only checks interfaces; it does not connect to motors or send enable/motion commands.',
    '规划与执行在 RViz 完成。此页不发布运动目标。': 'Planning and execution take place in RViz. This page does not publish motion targets.',
    'MoveIt 只复用已有 robot_description 和轨迹 Action，不再启动第二套硬件。': 'MoveIt reuses the existing robot_description and trajectory actions; it does not start another hardware stack.',
    '多机器人 ROS 并发及单臂 MoveIt 需要专项验收，本轮先使用一套双臂轨迹栈。': 'Concurrent multi-robot ROS and single-arm MoveIt require separate validation. This workflow uses one dual-arm trajectory stack.',
    '电机参数窗口正在使用 CAN。': 'The motor parameter window is using CAN.',
    '规划最大速度 (rad/s)': 'Maximum planning velocity (rad/s)', '规划最大加速度 (rad/s²)': 'Maximum planning acceleration (rad/s²)',
    '起点容差 (°)': 'Start-state tolerance (°)', '启动 MoveIt': 'Start MoveIt', '停止 MoveIt': 'Stop MoveIt',
    '等待当前命名空间的双臂轨迹控制器。': 'Waiting for the dual-arm trajectory controllers in the current namespace.',
    '当前控制栈为 ': 'The current control stack is ', '不是轨迹控制器，无法启动 MoveIt。请在 ROS 控制栈页停止当前控制栈，选择 Trajectory · 轨迹动作后重新启动。': ' rather than a trajectory controller, so MoveIt cannot start. Stop the current stack on the ROS Control Stack page, select Trajectory, and start it again.',
    '等待当前命名空间双臂轨迹控制器。': 'Waiting for dual-arm trajectory controllers in the current namespace.',
    '共发现 ': 'Found ', ' 个本机接口': ' host interfaces',
    ' · 总线状态异常': ' · Bus fault', ' · 有累计错误记录': ' · Error history',
    'CAN 总线状态：': 'CAN bus state: ', '异常 · ': 'Fault · ',
    '独立右夹爪': 'Standalone right gripper', '独立左夹爪': 'Standalone left gripper',
    '目标入口：': 'Launch target: ',
    '标准分体式主控制栈': 'Standard modular control stack',
    '左线': 'Left bus', '右线': 'Right bus', '峰值 ': 'Peak ',
    '未启用': 'Disabled', '独占 ': 'dedicated ', '（无内置 J8）': ' (no built-in J8)',
    ' · 下肢槽位：已预留 pelvis_upper_mount（外部双足进程通过 ROS Topic/TF 对接）': ' · Lower-body slot: pelvis_upper_mount reserved (external bipedal stack connects via ROS Topic/TF)',
    '原版四插件预加载 + C++ Mux 自动切换': '4 original plugins preloaded + C++ Mux auto-switch',
    '笛卡尔核 ': 'Cartesian solver ', '尽力而为': 'best_effort', '保留最后': 'hold_last', '严格执行': 'strict',
    '四通道常驻在线：关节实时 · 关节轨迹(MoveIt) · 笛卡尔实时(Pose/视觉伺服Twist/导纳Wrench) · 笛卡尔轨迹': 'All 4 channels online: Joint RT · Joint Trajectory (MoveIt) · Cartesian RT (Pose/Twist/Wrench) · Cartesian Trajectory',
    '开启（下次启动；Unified / Forward / Trajectory / Cartesian RT 均适用）。': 'enabled (next launch; applies to Unified / Forward / Trajectory / Cartesian RT).',
    '关闭（下次启动；Unified / Forward / Trajectory / Cartesian RT 均适用）。': 'disabled (next launch; applies to Unified / Forward / Trajectory / Cartesian RT).',
    'J8 普通夹爪保持 MIT（可选独立切换 CSP）。': 'J8 standard gripper defaults to MIT (optional independent CSP override).',
    '本页面电机任务正在执行，请等待完成。': 'A motor task is running on this page; please wait.',
    '本页面 ROS 栈正在启动或运行。': 'The ROS stack on this page is starting or running.',
    '正在停止 ROS2 Launch，请等待完成。': 'Stopping ROS 2 launch; please wait.',
    '设备不存在': 'Device not found',
}


_TRANSLATIONS_FILE_CACHE: tuple[tuple[int, int] | None, dict] = (None, {})
_REVERSE_MAP_CACHE: dict[tuple[int, str], tuple[Mapping, dict[str, str]]] = {}
_PATTERN_CACHE: dict[int, tuple[dict[str, str], re.Pattern[str] | None, dict[str, str]]] = {}
_TRANSLATED_TEXT_CACHE: dict[tuple[int, str], str] = {}


def load_translations() -> dict:
    global _TRANSLATIONS_FILE_CACHE
    path = Path(__file__).with_name('translations.yaml')
    try:
        st = path.stat()
        stamp = (st.st_mtime_ns, st.st_size)
        if _TRANSLATIONS_FILE_CACHE[0] == stamp:
            return _TRANSLATIONS_FILE_CACHE[1]
        with path.open(encoding='utf-8') as stream:
            loaded = yaml.safe_load(stream) or {}
        _TRANSLATIONS_FILE_CACHE = (stamp, loaded)
        return loaded
    except (OSError, yaml.YAMLError):
        return {}


def normalize_language(language: str) -> str:
    return language if language in ('zh_CN', 'en_US') else 'zh_CN'


def apply_current_language(root: QWidget, translations: Mapping | None = None) -> None:
    node = root.parentWidget()
    language = None
    while node is not None:
        language = getattr(node, 'current_language', None)
        if language:
            break
        manager = getattr(node, 'config_manager', None)
        if manager is not None and hasattr(manager, 'get_language'):
            language = manager.get_language()
            break
        node = node.parentWidget()
    translate_widget_tree(root, language or 'zh_CN', translations or load_translations())


def _reverse_map(translations: Mapping, language: str) -> dict[str, str]:
    if language != 'en_US':
        return {}
    cache_key = (id(translations), language)
    cached = _REVERSE_MAP_CACHE.get(cache_key)
    if cached is not None and cached[0] is translations:
        return cached[1]
    # The source language of the legacy UI is Simplified Chinese.  Keep only
    # Chinese source keys here: English values must never become source keys
    # for a later replacement pass (that used to corrupt already translated
    # strings such as ``启动配置`` -> ``Startup configuration``).
    result = {
        source: target for source, target in STATIC_TRANSLATIONS.items()
        if isinstance(source, str) and any('\u4e00' <= char <= '\u9fff' for char in source)
    }
    for key, zh in (translations.get('zh_CN') or {}).items():
        en = (translations.get('en_US') or {}).get(key)
        if isinstance(zh, str) and isinstance(en, str) and zh != en and '\n' not in zh:
            result.setdefault(zh, en)
    for source, target in PHRASE_TRANSLATIONS.items():
        if isinstance(source, str) and any('\u4e00' <= char <= '\u9fff' for char in source):
            result.setdefault(source, target)
    if len(_REVERSE_MAP_CACHE) >= 16:
        _REVERSE_MAP_CACHE.clear()
    _REVERSE_MAP_CACHE[cache_key] = (translations, result)
    return result


def _compiled_phrases(mapping: dict[str, str]) -> tuple[re.Pattern[str] | None, dict[str, str]]:
    cached = _PATTERN_CACHE.get(id(mapping))
    if cached is not None and cached[0] is mapping:
        return cached[1], cached[2]
    phrases = [
        (phrase, translated) for phrase, translated in mapping.items()
        if isinstance(phrase, str) and len(phrase) >= 2
        and any('\u4e00' <= char <= '\u9fff' for char in phrase)
        and phrase != translated
    ]
    if not phrases:
        pattern = None
        replacements: dict[str, str] = {}
    else:
        pattern = re.compile('|'.join(re.escape(item[0]) for item in sorted(phrases, key=lambda item: -len(item[0]))))
        replacements = dict(phrases)
    if len(_PATTERN_CACHE) >= 16:
        _PATTERN_CACHE.clear()
    _PATTERN_CACHE[id(mapping)] = (mapping, pattern, replacements)
    return pattern, replacements


def translate_text(source: str, language: str, mapping: dict[str, str]) -> str:
    if language != 'en_US' or not source or not mapping:
        return source
    exact = mapping.get(source)
    if exact is not None:
        return exact
    cache_key = (id(mapping), source)
    cached = _TRANSLATED_TEXT_CACHE.get(cache_key)
    if cached is not None:
        return cached
    # Replace only source-language phrases, in one pass.  Sequentially
    # replacing the output of an earlier phrase is unsafe because translated
    # English text may contain words that happen to be source keys.
    pattern, replacements = _compiled_phrases(mapping)
    if pattern is None:
        return source
    out = pattern.sub(lambda match: replacements[match.group(0)], source)
    if len(_TRANSLATED_TEXT_CACHE) >= 4096:
        _TRANSLATED_TEXT_CACHE.clear()
    _TRANSLATED_TEXT_CACHE[cache_key] = out
    return out


def translate_key(translations: Mapping, language: str, key: str) -> str:
    """Resolve a key with a safe Chinese/source fallback for incomplete catalogs."""
    language = normalize_language(language)
    value = (translations.get(language) or {}).get(key)
    if value is None:
        value = (translations.get('zh_CN') or {}).get(key, key)
    return translate_text(str(value), language, _reverse_map(translations, language))


def _set_translated(obj, setter, source_attr: str, value: str, lang: str, mapping: dict[str, str]):
    source = getattr(obj, source_attr, None)
    last_output = getattr(obj, source_attr + '_last_output', None)
    if lang != 'en_US':
        # Switching back to Chinese: restore cached Chinese source ONLY if the
        # widget still holds our previous English translation. If the owner
        # already refreshed it via self.tr() with fresh Chinese text, keep it!
        if source is not None and value == last_output and source != value:
            setter(source)
            setattr(obj, source_attr + '_last_output', source)
        else:
            setattr(obj, source_attr, value)
            setattr(obj, source_attr + '_last_output', value)
        return
    # Dynamic status labels may be refreshed in Chinese.  Record a new source
    # only when the widget was actually changed by its owner since our last
    # translation.
    if source is None or (value != last_output and value != source):
        source = value
        setattr(obj, source_attr, source)
    translated = translate_text(source, lang, mapping)
    if translated != value:
        setter(translated)
    setattr(obj, source_attr + '_last_output', translated)


def _translate_pair_state(current: str, saved_source, saved_last, lang: str, mapping: dict[str, str]):
    """Stateful bidirectional translation helper for items without arbitrary Python attrs."""
    if lang != 'en_US':
        if saved_source is not None and current == saved_last and saved_source != current:
            return saved_source, saved_source, saved_source
        return current, current, current
    source = saved_source
    if source is None or (current != saved_last and current != source):
        source = current
    translated = translate_text(source, lang, mapping)
    return translated, source, translated


def translate_widget_tree(root: QWidget, language: str, translations: Mapping | None = None) -> None:
    """Translate static Qt properties recursively without touching user input."""
    language = normalize_language(language)
    translations = translations or load_translations()
    mapping = _reverse_map(translations, language)
    title = root.windowTitle()
    if title:
        _set_translated(root, root.setWindowTitle, '_i18n_title', title, language, mapping)
    for widget in [root, *root.findChildren(QWidget)]:
        if isinstance(widget, (QLineEdit, QPlainTextEdit)):
            placeholder = widget.placeholderText()
            if placeholder:
                _set_translated(widget, widget.setPlaceholderText, '_i18n_placeholder', placeholder, language, mapping)
            continue
        if isinstance(widget, (QAbstractButton, QLabel)):
            text = widget.text()
            if text:
                _set_translated(widget, widget.setText, '_i18n_text', text, language, mapping)
            tip = widget.toolTip()
            if tip:
                _set_translated(widget, widget.setToolTip, '_i18n_tip', tip, language, mapping)
        if isinstance(widget, QGroupBox):
            _set_translated(widget, widget.setTitle, '_i18n_text', widget.title(), language, mapping)
        if isinstance(widget, QMenu):
            _set_translated(widget, widget.setTitle, '_i18n_title', widget.title(), language, mapping)
        if isinstance(widget, QComboBox):
            for index in range(widget.count()):
                cur = widget.itemText(index)
                saved_src = widget.itemData(index, Qt.ItemDataRole.UserRole + 99)
                saved_last = widget.itemData(index, Qt.ItemDataRole.UserRole + 100)
                new_txt, new_src, new_last = _translate_pair_state(cur, saved_src, saved_last, language, mapping)
                widget.setItemData(index, new_src, Qt.ItemDataRole.UserRole + 99)
                widget.setItemData(index, new_last, Qt.ItemDataRole.UserRole + 100)
                if cur != new_txt:
                    widget.setItemText(index, new_txt)
        if isinstance(widget, QTableWidget):
            for column in range(widget.columnCount()):
                item = widget.horizontalHeaderItem(column)
                if item is not None:
                    cur = item.text()
                    saved_src = item.data(Qt.ItemDataRole.UserRole + 99)
                    saved_last = item.data(Qt.ItemDataRole.UserRole + 100)
                    new_txt, new_src, new_last = _translate_pair_state(cur, saved_src, saved_last, language, mapping)
                    item.setData(Qt.ItemDataRole.UserRole + 99, new_src)
                    item.setData(Qt.ItemDataRole.UserRole + 100, new_last)
                    if cur != new_txt:
                        item.setText(new_txt)
            for row in range(widget.rowCount()):
                for column in range(widget.columnCount()):
                    item = widget.item(row, column)
                    if item is not None and item.text():
                        cur = item.text()
                        saved_src = item.data(Qt.ItemDataRole.UserRole + 99)
                        saved_last = item.data(Qt.ItemDataRole.UserRole + 100)
                        new_txt, new_src, new_last = _translate_pair_state(cur, saved_src, saved_last, language, mapping)
                        item.setData(Qt.ItemDataRole.UserRole + 99, new_src)
                        item.setData(Qt.ItemDataRole.UserRole + 100, new_last)
                        if cur != new_txt:
                            item.setText(new_txt)
        if isinstance(widget, QTabWidget):
            bar = widget.tabBar()
            for index in range(widget.count()):
                cur = widget.tabText(index)
                raw = bar.tabData(index)
                if isinstance(raw, tuple) and len(raw) == 2:
                    saved_src, saved_last = raw
                elif isinstance(raw, str):
                    saved_src, saved_last = raw, raw
                else:
                    saved_src, saved_last = None, None
                new_txt, new_src, new_last = _translate_pair_state(cur, saved_src, saved_last, language, mapping)
                bar.setTabData(index, (new_src, new_last))
                if cur != new_txt:
                    widget.setTabText(index, new_txt)
    for action in root.findChildren(QAction):
        text = action.text()
        if text:
            _set_translated(action, action.setText, '_i18n_text', text, language, mapping)
