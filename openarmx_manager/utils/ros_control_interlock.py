"""Conflict-scoped local ROS control / CAN ownership check for OpenArmX Manager.

No ROS commands, graph discovery, or hardware CAN traffic are used.
Blocking is strictly scoped to genuine resource conflicts:
  1. Active OS-level ``flock`` ownership on target ``/tmp/openarmx_can_<iface>.lock``;
  2. Running OpenArmX real-hardware launch / ``ros2_control_node`` / container
     processes whose hardware plugins and CAN interfaces overlap the target channels.
Unrelated ROS 2 processes (cameras, Nav2, generic ``component_container*``,
non-OpenArmX ``ros2_control_node``, fake stacks, teleop/VR/description launches)
never trigger false blocks.
"""
from dataclasses import dataclass
import errno
import fcntl
from pathlib import Path
import os
import re
import signal
import threading
import time
import xml.etree.ElementTree as ET

import yaml


class DirectCANBlocked(RuntimeError):
    pass


@dataclass(frozen=True)
class InterlockState:
    blocked: bool
    reason: str


@dataclass(frozen=True)
class ProcessInfo:
    pid: int
    ppid: int
    args: tuple[str, ...]
    start_time: str | None = None
    state: str = '?'


def _normalize_channels(channels):
    if channels is None:
        return None
    if isinstance(channels, str):
        channels = (channels,)
    normalized = frozenset(str(ch).strip() for ch in channels if str(ch or '').strip())
    return normalized if normalized else None


def can_lock_path(interface: str, lock_dir=Path('/tmp')) -> Path:
    """Return the exact lock path used by C++ ``CANSocket::initialize_socket``."""
    sanitized = ''.join(ch if (ch.isalnum() or ch == '-') else '_' for ch in str(interface))
    return Path(lock_dir) / f'openarmx_can_{sanitized}.lock'


def probe_can_lock(interface: str, lock_dir=Path('/tmp')) -> bool:
    """Return True if another process currently holds the exclusive CAN flock."""
    if lock_dir is None:
        return False
    path = can_lock_path(interface, lock_dir)
    if not path.exists():
        return False
    fd = None
    try:
        fd = os.open(str(path), os.O_RDWR | os.O_CLOEXEC)
    except FileNotFoundError:
        return False
    except PermissionError:
        # Lock file exists and is owned by another user; treat conservatively as busy.
        return True
    except OSError:
        return False
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        return True
    except OSError as exc:
        if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
            return True
        return False
    else:
        try:
            fcntl.flock(fd, fcntl.LOCK_UN)
        except OSError:
            pass
        return False
    finally:
        if fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass


def _probe_locked_channels(channels, lock_dir):
    """Return sorted list of CAN interfaces whose OS flock is held by another process."""
    if lock_dir is None:
        return []
    lock_root = Path(lock_dir)
    if not lock_root.is_dir():
        return []
    if channels is not None:
        candidates = sorted(channels)
    else:
        candidates = []
        try:
            for entry in sorted(lock_root.glob('openarmx_can_*.lock')):
                stem = entry.name[len('openarmx_can_'):-len('.lock')]
                if stem:
                    candidates.append(stem)
        except OSError:
            return []
    return [ch for ch in candidates if probe_can_lock(ch, lock_root)]


_RELEVANT_CMDLINE_HINTS = (
    b'ros2', b'openarmx', b'controller_manager', b'ros2_control',
    b'component_container',
)


def _read_single_process(proc_root_str: str, pid_str: str) -> ProcessInfo | None:
    base = os.path.join(proc_root_str, pid_str)
    try:
        with open(os.path.join(base, 'cmdline'), 'rb') as f:
            raw_cmd = f.read()
        if not raw_cmd:
            return None
        with open(os.path.join(base, 'stat'), 'r', encoding='utf-8', errors='replace') as f:
            stat = f.read()
        args = tuple(v.decode('utf-8', errors='replace') for v in raw_cmd.split(b'\x00') if v)
        if not args:
            return None
        stat_fields = stat.rsplit(')', 1)[1].split()
        state = stat_fields[0]
        ppid = int(stat_fields[1])
        start_time = stat_fields[19] if len(stat_fields) > 19 else None
        return ProcessInfo(int(pid_str), ppid, args, start_time, state)
    except (FileNotFoundError, ProcessLookupError, PermissionError):
        return None
    except (OSError, ValueError) as exc:
        raise RuntimeError(f'无法确认 PID {pid_str} 的进程身份：{exc}') from exc


def _process_snapshot(proc_root=Path('/proc'), *, fast_filter: bool = True):
    proc_root_str = str(proc_root)
    # Keep full scan behavior when unit tests pass a synthetic proc_root.
    use_fast = fast_filter and (proc_root_str == '/proc')
    processes = {}
    try:
        with os.scandir(proc_root_str) as it:
            entries = [e.name for e in it if e.name.isdigit()]
    except OSError:
        return None
    for pid_str in entries:
        base = os.path.join(proc_root_str, pid_str)
        try:
            with open(os.path.join(base, 'cmdline'), 'rb') as f:
                raw_cmd = f.read()
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        except OSError as exc:
            raise RuntimeError(f'无法确认 PID {pid_str} 的进程身份：{exc}') from exc
        if not raw_cmd:
            continue
        if use_fast:
            low = raw_cmd.lower()
            if not any(tok in low for tok in _RELEVANT_CMDLINE_HINTS):
                continue
        try:
            with open(os.path.join(base, 'stat'), 'r', encoding='utf-8', errors='replace') as f:
                stat = f.read()
            args = tuple(v.decode('utf-8', errors='replace') for v in raw_cmd.split(b'\x00') if v)
            if not args:
                continue
            stat_fields = stat.rsplit(')', 1)[1].split()
            state = stat_fields[0]
            ppid = int(stat_fields[1])
            start_time = stat_fields[19] if len(stat_fields) > 19 else None
            processes[int(pid_str)] = ProcessInfo(int(pid_str), ppid, args, start_time, state)
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        except (OSError, ValueError) as exc:
            raise RuntimeError(f'无法确认 PID {pid_str} 的进程身份：{exc}') from exc
    if use_fast and processes:
        # Lazily populate any non-matching ancestor PIDs needed for ppid walking.
        pending = {p.ppid for p in processes.values() if p.ppid > 1 and p.ppid not in processes}
        while pending:
            next_pending = set()
            for ppid in pending:
                info = _read_single_process(proc_root_str, str(ppid))
                if info is not None:
                    processes[ppid] = info
                    if info.ppid > 1 and info.ppid not in processes:
                        next_pending.add(info.ppid)
            pending = next_pending
    return processes


_OPENARMX_NODE_EXECUTABLES = frozenset({
    'openarmx_teleop_bridge_vr_node',
    'openarmx_teleop_ker',
    'cartesian_trajectory_node',
    'cartesian_trajectory_action_node',
    'mit_trajectory_adapter',
    'mit_trajectory_topic_adapter',
    'torque_guard_coordinator',
    'torque_guard_trajectory_gate',
    'cartesian_vr_adapter',
    'openarmx_cartesian_vr_adapter',
    'vr_cartesian_rt_mapper',
    'controller_mux_node',
})

_NON_HARDWARE_LAUNCH_TOKENS = (
    'openarmx_vr_bridge_',
    'teleop_bridge',
    'teleop_ker',
    'cartesian_vr_adapter',
    'vr_cartesian_rt_mapper',
    'move_group',
    'moveit_rviz',
    'demo_sim',
    'spawn_controllers',
    'static_virtual_joint_tfs',
    'setup_assistant',
    'cartesian_trajectory_adapter',
    'cartesian_trajectory_node',
    'display_',
    '_description',
)

_HARDWARE_LAUNCH_PACKAGES = frozenset({
    'openarmx_bringup',
    'openarmx_teleop_bimanual',
})

_HARDWARE_LAUNCH_BASENAMES = frozenset({
    'bimanual.launch.py',
    'left_arm.launch.py',
    'right_arm.launch.py',
    'left_gripper.launch.py',
    'right_gripper.launch.py',
    'robot.launch.py',
})

_HARDWARE_LAUNCH_PREFIXES = (
    'openarmx.control',
    'openarmx.bimanual',
    'openarmx.cartesian',
    'openarmx_manager_',
    'openarmx_solo_gripper_',
    'openarmx_gui_control_',
)


def _is_non_hardware_openarmx_launch(args):
    if 'launch' not in args:
        return False
    position = args.index('launch')
    launch_slice = ' '.join(args[position + 1:position + 3]).lower()
    return any(token in launch_slice for token in _NON_HARDWARE_LAUNCH_TOKENS)


def _is_openarmx_launch(args):
    executables = [Path(a).name.lower() for a in args[:2]]
    if 'ros2' not in executables or 'launch' not in args:
        return False
    position = args.index('launch')
    return any('openarmx' in a.lower() for a in args[position + 1:position + 3])


def _is_hardware_openarmx_launch(args):
    """Match only ros2 launch invocations that bring up OpenArmX CAN hardware."""
    if not _is_openarmx_launch(args) or _is_non_hardware_openarmx_launch(args):
        return False
    position = args.index('launch')
    targets = args[position + 1:position + 3]
    if not targets:
        return False
    first = targets[0].lower()
    second = targets[1].lower() if len(targets) > 1 else ''
    if first in _HARDWARE_LAUNCH_PACKAGES:
        return True
    if first == 'openarmx_bimanual_moveit_config' and Path(second).name == 'demo.launch.py':
        return True
    for token in targets:
        base = Path(token).name.lower()
        if any(base.startswith(prefix) for prefix in _HARDWARE_LAUNCH_PREFIXES):
            return True
        if 'openarmx' in token.lower() and base in _HARDWARE_LAUNCH_BASENAMES:
            return True
    return False


def _is_openarmx_run(args):
    executables = [Path(a).name.lower() for a in args[:2]]
    if 'ros2' not in executables or 'run' not in args:
        return False
    position = args.index('run')
    return any('openarmx' in a.lower() for a in args[position + 1:position + 3])


def _is_openarmx_node_process(args):
    executables = [Path(a).name.lower() for a in args[:2]]
    if any(exe in _OPENARMX_NODE_EXECUTABLES for exe in executables):
        return True
    if any(exe in ('ros2_control_node', 'controller_manager') for exe in executables):
        return any('openarmx' in a.lower() for a in args[1:])
    return False


def _is_stoppable_openarmx_process(process, processes):
    """Match live OpenArmX launch/run wrappers and orphaned OpenArmX ROS nodes."""
    if process.state == 'Z':
        return False
    args = process.args
    if _is_openarmx_launch(args) or _is_openarmx_run(args):
        return True
    if not _is_openarmx_node_process(args):
        return False
    # Do not duplicate child nodes when their owning OpenArmX launch/run wrapper is still alive.
    visited = {process.pid}
    ppid = process.ppid
    while ppid in processes and ppid not in visited:
        visited.add(ppid)
        ancestor = processes[ppid]
        if _is_openarmx_launch(ancestor.args) or _is_openarmx_run(ancestor.args):
            return False
        ppid = ancestor.ppid
    return True


_launches_lock = threading.Lock()
_last_launches_time = 0.0
_last_launches: list[ProcessInfo] = []
_params_cache_lock = threading.Lock()
_params_file_cache: dict[tuple[str, int, int], tuple[tuple[str | None, frozenset[str] | None], ...]] = {}


def find_openarmx_launches(proc_root=Path('/proc'), max_age: float = 0.0):
    """Return locally running stoppable OpenArmX ROS 2 launch/run/orphan node processes."""
    global _last_launches_time, _last_launches
    default_proc = Path(proc_root) == Path('/proc')
    if default_proc and max_age > 0:
        with _launches_lock:
            now = time.monotonic()
            if _last_launches_time > 0 and now - _last_launches_time < max_age:
                return list(_last_launches)
    processes = _process_snapshot(proc_root)
    if processes is None:
        result = []
    else:
        result = [process for process in processes.values()
                  if _is_stoppable_openarmx_process(process, processes)]
    if default_proc:
        with _launches_lock:
            _last_launches = list(result)
            _last_launches_time = time.monotonic()
    return result


def stop_openarmx_launch(pid, *, proc_root=Path('/proc'), grace_s=5.0,
                         terminate_grace_s=2.0, kill=os.kill, sleep=time.sleep,
                         monotonic=time.monotonic, expected=None):
    """Stop only a verified OpenArmX launch/node and its snapshotted descendants.

    SIGINT gives ROS 2 launch/nodes a chance to shut down cleanly. If needed,
    escalation is limited to PIDs captured from that process's tree.
    """
    pid = int(pid)
    processes = _process_snapshot(proc_root)
    if processes is None or pid not in processes or not _is_stoppable_openarmx_process(processes[pid], processes):
        raise RuntimeError(f'PID {pid} 已不是可识别的 OpenArmX ROS2 launch 或节点进程，未发送信号。')
    if expected is not None and (processes[pid].args != expected.args or
                                processes[pid].start_time != expected.start_time):
        raise RuntimeError(f'PID {pid} 的进程身份已改变，请重新确认，未发送信号。')
    tree = {pid}
    identities = {pid: processes[pid].start_time}
    changed = True
    while changed:
        changed = False
        for child_pid, process in processes.items():
            if process.ppid in tree and child_pid not in tree:
                tree.add(child_pid)
                identities[child_pid] = process.start_time
                changed = True

    def alive(candidates):
        current = _process_snapshot(proc_root)
        if current is None:
            raise RuntimeError('无法读取进程表，停止升级以避免误杀其他进程。')
        return sorted(target for target in candidates.intersection(current)
                      if current[target].state != 'Z' and
                      (identities.get(target) is None or
                       current[target].start_time == identities.get(target)))

    def send_if_same(target, sig):
        current = _process_snapshot(proc_root)
        info = current.get(target) if current is not None else None
        if info is None or info.state == 'Z' or (identities.get(target) is not None and
                            info.start_time != identities[target]):
            return
        kill(target, sig)

    try:
        send_if_same(pid, signal.SIGINT)
    except ProcessLookupError:
        return 'launch 进程已退出。'
    except PermissionError as exc:
        raise RuntimeError(f'无法向 ROS2 launch PID {pid} 发送停止信号：{exc}') from exc

    deadline = monotonic() + grace_s
    remaining = alive(tree)
    while remaining and monotonic() < deadline:
        sleep(0.1)
        remaining = alive(tree)
    if not remaining:
        return f'已向 ROS2 launch PID {pid} 发送 SIGINT，进程树已退出。'

    for target in remaining:
        try:
            send_if_same(target, signal.SIGTERM)
        except (ProcessLookupError, PermissionError):
            pass
    deadline = monotonic() + terminate_grace_s
    remaining = alive(tree)
    while remaining and monotonic() < deadline:
        sleep(0.1)
        remaining = alive(tree)
    if not remaining:
        return f'ROS2 launch PID {pid} 未响应 SIGINT；已向其进程树发送 SIGTERM并退出。'

    for target in remaining:
        try:
            send_if_same(target, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass
    deadline = monotonic() + 0.5
    remaining = alive(tree)
    while remaining and monotonic() < deadline:
        sleep(0.05)
        remaining = alive(tree)
    if remaining:
        raise RuntimeError('停止信号已发送，但以下进程仍存在或无法确认：' + ', '.join(map(str, remaining)))
    return f'ROS2 launch PID {pid} 未响应温和停止；已向其剩余进程树发送 SIGKILL。'


def interlock_notice(state, translate=None):
    """Name the locked GUI actions and explain how to unlock them."""
    defaults = {'enable_all':'启用所有电机', 'disable_all':'禁用所有电机',
                'go_home':'回零', 'set_zero':'设置零点', 'test_single':'单电机测试',
                'test_all':'测试全部电机', 'start_can':'启动CAN接口',
                'stop_can':'禁用CAN接口', 'check_status':'检查电机状态'}
    tr = translate or defaults.__getitem__
    locked = '、'.join('「' + tr(key) + '」' for key in
                      ('enable_all','disable_all','go_home','set_zero','test_single','test_all'))
    can = '、'.join('「CAN → ' + tr(key) + '」' for key in ('start_can','stop_can'))
    context = state.reason.split('。', 1)[0]
    return (context + '。\n已锁定：' + locked + '，以及' + can + '。'
            '请先关闭真机 OpenArmX ROS2 控制栈，再使用上述已锁定功能。')


def _fake_flag(arguments):
    values = re.findall(r'(?<![\w])use_fake_hardware\s*(?::=|:)\s*(true|false|1|0)(?![\w])',
                        ' '.join(arguments), re.I)
    if any(value.lower() in ('false', '0') for value in values):
        return False
    return True if values else None


def _is_openarmx_hardware_plugin(plugin: str) -> bool:
    low = plugin.strip().lower()
    return low.startswith('openarmx_hardware/') or 'openarmx' in low


def _description_inspection(text):
    """Inspect ros2_control XML and return (kind, can_channels).

    kind is one of:
      - 'openarmx_hardware': at least one OpenArmX real hardware plugin present
      - 'other_hardware': real hardware plugins present, none belong to OpenArmX
      - 'fake': all plugins are mock/fake GenericSystem
      - None: XML unparseable or no ros2_control hardware plugins found
    """
    try:
        root = ET.fromstring(text)
    except (ET.ParseError, TypeError):
        return None, None
    fake_plugins = {'fake_components/GenericSystem', 'mock_components/GenericSystem'}
    plugins = []
    openarmx_channels = set()
    openarmx_without_channel = False
    for control in root.iter('ros2_control'):
        hw = control.find('./hardware')
        if hw is None:
            continue
        plugin_el = hw.find('./plugin')
        if plugin_el is None or not plugin_el.text or not plugin_el.text.strip():
            continue
        plugin = plugin_el.text.strip()
        plugins.append(plugin)
        if _is_openarmx_hardware_plugin(plugin):
            found_iface = False
            for param in hw.findall('./param'):
                if param.attrib.get('name') == 'can_interface' and param.text and param.text.strip():
                    openarmx_channels.add(param.text.strip())
                    found_iface = True
            if not found_iface:
                openarmx_without_channel = True
    if not plugins:
        return None, None
    if all(p in fake_plugins for p in plugins):
        return 'fake', frozenset()
    if any(_is_openarmx_hardware_plugin(p) for p in plugins):
        if openarmx_channels and not openarmx_without_channel:
            return 'openarmx_hardware', frozenset(openarmx_channels)
        return 'openarmx_hardware', None
    return 'other_hardware', frozenset()


def _description_kind(text):
    """Compatibility wrapper returning legacy kind classification."""
    kind, _ = _description_inspection(text)
    if kind == 'openarmx_hardware':
        return 'hardware'
    return kind


def _parameter_inspection(arguments):
    """Return (kind, channels) extracted from CLI robot_description and --params-file."""
    entries = []

    def inspect(value, out):
        if isinstance(value, dict):
            for key, item in value.items():
                if key == 'robot_description' and isinstance(item, str):
                    out.append(_description_inspection(item))
                elif key == 'use_fake_hardware' and isinstance(item, bool):
                    out.append(('fake' if item else 'openarmx_hardware', None))
                else:
                    inspect(item, out)
        elif isinstance(value, list):
            for item in value:
                inspect(item, out)

    for position, token in enumerate(arguments):
        if token.startswith('robot_description:='):
            entries.append(_description_inspection(token.split(':=', 1)[1]))
        filename = None
        if token == '--params-file' and position + 1 < len(arguments):
            filename = arguments[position + 1]
        elif token.startswith('--params-file='):
            filename = token.split('=', 1)[1]
        if filename:
            try:
                path = Path(filename)
                st = path.stat()
                if st.st_size <= 4_000_000:
                    cache_key = (str(path.resolve()), st.st_mtime_ns, st.st_size)
                    with _params_cache_lock:
                        cached = _params_file_cache.get(cache_key)
                    if cached is None:
                        parsed_entries = []
                        inspect(yaml.safe_load(path.read_text(encoding='utf-8')), parsed_entries)
                        cached = tuple(parsed_entries)
                        with _params_cache_lock:
                            if len(_params_file_cache) >= 64:
                                _params_file_cache.clear()
                            _params_file_cache[cache_key] = cached
                    entries.extend(cached)
            except (OSError, ValueError, yaml.YAMLError):
                pass  # Caller decides conservatively based on OpenArmX ownership.

    openarmx_entries = [ch for k, ch in entries if k == 'openarmx_hardware']
    if openarmx_entries:
        if any(ch is None for ch in openarmx_entries):
            return 'openarmx_hardware', None
        merged = frozenset().union(*openarmx_entries)
        return 'openarmx_hardware', (merged if merged else None)
    kinds = {k for k, _ in entries if k is not None}
    if 'fake' in kinds:
        return 'fake', frozenset()
    if 'other_hardware' in kinds:
        return 'other_hardware', frozenset()
    return None, None


def _parameter_kind(arguments):
    kind, _ = _parameter_inspection(arguments)
    if kind == 'openarmx_hardware':
        return 'hardware'
    return kind


def _parse_kv_pairs_from_text(text: str) -> dict[str, str]:
    pairs: dict[str, str] = {}
    for key, val in re.findall(
        r"""['"](left_can_interface|right_can_interface|can_interface|"""
        r"""left_gripper_can_interface|right_gripper_can_interface|"""
        r"""left_gripper_transport|right_gripper_transport|"""
        r"""arm_selection|use_fake_hardware)['"]\s*:\s*['"]([^'"]*)['"]""",
        text,
    ):
        pairs[key] = val.strip()
    return pairs


def _extract_launch_channels(args) -> frozenset[str] | None:
    """Infer physical CAN interfaces used by an OpenArmX hardware launch."""
    kv: dict[str, str] = {}
    if 'launch' in args:
        pos = args.index('launch')
        targets = args[pos + 1:pos + 3]
        for token in targets:
            base = Path(token).name.lower()
            if any(base.startswith(p) for p in ('openarmx_manager_', 'openarmx_solo_gripper_', 'openarmx_gui_control_')):
                try:
                    p = Path(token)
                    if p.is_file() and p.stat().st_size <= 262_144:
                        kv.update(_parse_kv_pairs_from_text(p.read_text(encoding='utf-8', errors='replace')))
                except OSError:
                    pass
    joined = ' '.join(args)
    for key, val in re.findall(
        r'(?<![\w])(left_can_interface|right_can_interface|can_interface|'
        r'left_gripper_can_interface|right_gripper_can_interface|'
        r'left_gripper_transport|right_gripper_transport|'
        r'arm_selection)\s*:=\s*([^\s]+)',
        joined,
    ):
        kv[key] = val.strip()

    launch_slice = ' '.join(args[args.index('launch') + 1:args.index('launch') + 3]).lower() if 'launch' in args else ''
    channels = set()
    if kv.get('can_interface'):
        channels.add(kv['can_interface'])
        return frozenset(channels)

    if any(tok in launch_slice for tok in ('left_arm.launch.py', 'left_gripper.launch.py')):
        return frozenset({kv.get('can_interface') or kv.get('left_can_interface') or 'can1'})
    if any(tok in launch_slice for tok in ('right_arm.launch.py', 'right_gripper.launch.py')):
        return frozenset({kv.get('can_interface') or kv.get('right_can_interface') or 'can0'})

    arm_sel = kv.get('arm_selection', 'both').lower() or 'both'
    has_explicit_can = bool(kv.get('left_can_interface') or kv.get('right_can_interface'))
    is_known_bimanual = any(
        tok in launch_slice
        for tok in ('openarmx.control', 'openarmx.bimanual', 'openarmx.cartesian', 'bimanual.launch.py',
                    'openarmx_manager_', 'openarmx_gui_control_')
    )
    if has_explicit_can or is_known_bimanual:
        if arm_sel in ('both', 'left'):
            channels.add(kv.get('left_can_interface') or 'can1')
            if kv.get('left_gripper_transport') == 'standalone_can' and kv.get('left_gripper_can_interface'):
                channels.add(kv['left_gripper_can_interface'])
        if arm_sel in ('both', 'right'):
            channels.add(kv.get('right_can_interface') or 'can0')
            if kv.get('right_gripper_transport') == 'standalone_can' and kv.get('right_gripper_can_interface'):
                channels.add(kv['right_gripper_can_interface'])
        if channels:
            return frozenset(channels)
    return None


def _channels_overlap(target_channels, proc_channels) -> bool:
    if target_channels is None or proc_channels is None:
        return True
    return bool(target_channels & proc_channels)


_DEFAULT_LOCK_DIR = object()


def scan_control_processes(proc_root=Path('/proc'), *, channels=None, lock_dir=_DEFAULT_LOCK_DIR):
    """Block only on genuine OpenArmX CAN/hardware conflicts.

    1. Checks OS-level CAN ``flock`` ownership for target channels (or any held
       OpenArmX CAN lock when ``channels is None``).
    2. Scans live non-zombie processes in ``proc_root`` for OpenArmX hardware
       launches, ``ros2_control_node``/``controller_manager``, or component
       containers that load ``openarmx_hardware/*`` on overlapping CAN channels.
    """
    target_channels = _normalize_channels(channels)
    if lock_dir is _DEFAULT_LOCK_DIR:
        effective_lock_dir = Path('/tmp') if Path(proc_root) == Path('/proc') else None
    else:
        effective_lock_dir = lock_dir

    locked = _probe_locked_channels(target_channels, effective_lock_dir)
    if locked:
        joined = '、'.join(locked)
        return InterlockState(
            True,
            f'CAN 接口 {joined} 已被其他 OpenArmX 硬件进程独占占用。'
            '请先关闭占用该接口的控制栈或工具，再执行真机启动、运动、设零或 CAN 接口启停；'
            '检查电机状态和电机内部参数读写仍可使用。',
        )

    try:
        processes = _process_snapshot(proc_root)
    except RuntimeError as exc:
        return InterlockState(True, str(exc) + '；请关闭真机控制栈并恢复检测。')
    if processes is None:
        return InterlockState(True, '无法检查 ROS2 控制栈进程；请关闭真机控制栈并恢复检测。')

    for pid, process in processes.items():
        if process.state == 'Z':
            continue
        args = process.args
        ppid = process.ppid
        executables = [Path(a).name.lower() for a in args[:2]]
        manager = any(a in ('ros2_control_node', 'controller_manager') for a in executables)
        container = any(a.startswith('component_container') for a in executables)
        is_launch = _is_hardware_openarmx_launch(args)
        if not (manager or container or is_launch):
            continue

        if container:
            # Generic ROS2 component containers (cameras, Nav2, MoveIt, etc.)
            # never conflict with OpenArmX CAN unless they explicitly load an
            # openarmx_hardware plugin on an overlapping CAN interface.
            kind, proc_channels = _parameter_inspection(args)
            if kind != 'openarmx_hardware':
                continue
            if not _channels_overlap(target_channels, proc_channels):
                continue
            ch_note = ('（CAN: ' + ', '.join(sorted(proc_channels)) + '）') if proc_channels else ''
            return InterlockState(
                True,
                f'ROS2 组件容器 正在运行 OpenArmX 硬件插件（PID {pid}{ch_note}）。'
                '请先关闭真机 OpenArmX ROS2 控制栈，才能执行运动、设零或 CAN 接口启停；'
                '检查电机状态和电机内部参数读写仍可使用。',
            )

        if is_launch:
            flag = _fake_flag(args)
            if flag is True:
                continue
            launch_channels = _extract_launch_channels(args)
            if not _channels_overlap(target_channels, launch_channels):
                continue
            detail = '检测到真机配置' if flag is False else '未能确认仅使用 fake 硬件'
            ch_note = ('，CAN: ' + ', '.join(sorted(launch_channels))) if launch_channels else ''
            return InterlockState(
                True,
                f'OpenArmX ROS2 launch 正在运行（PID {pid}，{detail}{ch_note}）。'
                '请先关闭真机 OpenArmX ROS2 控制栈，才能执行运动、设零或 CAN 接口启停；'
                '检查电机状态和电机内部参数读写仍可使用。',
            )

        # manager: ros2_control_node / controller_manager
        kind, proc_channels = _parameter_inspection(args)
        flag = _fake_flag(args)
        if kind == 'fake' or kind == 'other_hardware':
            continue
        if kind == 'openarmx_hardware':
            if not _channels_overlap(target_channels, proc_channels):
                continue
            ch_note = ('，CAN: ' + ', '.join(sorted(proc_channels))) if proc_channels else ''
            return InterlockState(
                True,
                f'ROS2 controller_manager 正在运行（PID {pid}，检测到真机配置{ch_note}）。'
                '请先关闭真机 OpenArmX ROS2 控制栈，才能执行运动、设零或 CAN 接口启停；'
                '检查电机状态和电机内部参数读写仍可使用。',
            )
        if flag is True:
            continue

        # kind is None (params missing/unreadable or not passed on argv):
        # check ancestors first, and only block if this manager belongs to OpenArmX.
        ancestor_launch = None
        visited = {pid}
        cur_ppid = ppid
        while cur_ppid in processes and cur_ppid not in visited:
            visited.add(cur_ppid)
            ancestor_process = processes[cur_ppid]
            cur_ppid = ancestor_process.ppid
            if _is_openarmx_launch(ancestor_process.args):
                ancestor_launch = ancestor_process.args
                break
        if ancestor_launch is not None:
            if _fake_flag(ancestor_launch) is True or _is_non_hardware_openarmx_launch(ancestor_launch):
                continue
            ancestor_channels = _extract_launch_channels(ancestor_launch)
            if not _channels_overlap(target_channels, ancestor_channels):
                continue
        else:
            is_openarmx_mgr = any('openarmx' in a.lower() for a in args[1:])
            if not is_openarmx_mgr:
                # Unrelated ROS2 controller_manager (e.g. chassis / other robot)
                # without OpenArmX plugins or held OpenArmX CAN flock.
                continue

        detail = '检测到真机配置' if flag is False else '未能确认仅使用 fake 硬件'
        return InterlockState(
            True,
            f'ROS2 controller_manager 正在运行（PID {pid}，{detail}）。'
            '请先关闭真机 OpenArmX ROS2 控制栈，才能执行运动、设零或 CAN 接口启停；'
            '检查电机状态和电机内部参数读写仍可使用。',
        )

    return InterlockState(False, '未检测到冲突的真机 OpenArmX ROS2 控制栈；允许本软件操作目标 CAN。')


_lock = threading.Lock()
_state_cache: dict[tuple[str, ...] | None, tuple[float, InterlockState]] = {}


def control_interlock_state(max_age=0.0, *, channels=None, lock_dir=_DEFAULT_LOCK_DIR):
    norm = _normalize_channels(channels)
    cache_key = tuple(sorted(norm)) if norm is not None else None
    use_cache = lock_dir is _DEFAULT_LOCK_DIR
    with _lock:
        now = time.monotonic()
        if use_cache and max_age > 0 and cache_key in _state_cache:
            cached_at, cached_state = _state_cache[cache_key]
            if now - cached_at < max_age:
                return cached_state
        try:
            if lock_dir is _DEFAULT_LOCK_DIR:
                state = scan_control_processes(channels=norm)
            else:
                state = scan_control_processes(channels=norm, lock_dir=lock_dir)
        except Exception as exc:
            state = InterlockState(True, f'控制栈检测失败：{exc}；请关闭真机控制栈并恢复检测。')
        if use_cache:
            if len(_state_cache) >= 32:
                _state_cache.clear()
            _state_cache[cache_key] = (now, state)
        return state


def ensure_direct_can_available(max_age=0.0, *, channels=None):
    state = control_interlock_state(max_age, channels=channels)
    if state.blocked:
        raise DirectCANBlocked(state.reason)


class InterlockedBus:
    """GUI-only wrapper, checks ownership before TX even in existing workers."""
    def __init__(self, bus, channels=None):
        self._bus = bus
        self._channels = _normalize_channels(channels)
        if self._channels is None:
            raw_channel = getattr(bus, 'channel', None)
            if isinstance(raw_channel, str) and raw_channel.strip():
                self._channels = _normalize_channels((raw_channel,))
        self._blocked_reason = None

    def reset_interlock(self):
        # Only an explicitly started new GUI task may recover after a conflict.
        if self._channels is not None:
            ensure_direct_can_available(channels=self._channels)
        else:
            ensure_direct_can_available()
        self._blocked_reason = None

    def send(self, *args, **kwargs):
        # Bound scans during an existing motion to 100 ms. UI and worker
        # entry points also force a fresh scan before starting a transaction.
        if self._blocked_reason:
            raise DirectCANBlocked(self._blocked_reason)
        try:
            if self._channels is not None:
                ensure_direct_can_available(max_age=0.1, channels=self._channels)
            else:
                ensure_direct_can_available(max_age=0.1)
        except DirectCANBlocked as exc:
            self._blocked_reason = str(exc)
            raise
        return self._bus.send(*args, **kwargs)

    def __getattr__(self, name):
        return getattr(self._bus, name)

    def send_parameter_frame(self, message, *args, **kwargs):
        # Explicit exception for the internal-parameter editor. Never permit
        # motion, enable/disable, mode/zero writes through this path.
        from openarmx_arm_driver import is_allowed_parameter_frame
        if not is_allowed_parameter_frame(message):
            raise DirectCANBlocked('参数通道只允许 J1–J8 已支持的参数读写和 Flash 保存帧；运动、使能和设零仍受互锁保护。')
        return self._bus.send(message, *args, **kwargs)

    def send_status_frame(self, message, *args, **kwargs):
        # Only the SDK's read-only status request is exempt.
        from openarmx_arm_driver import is_readonly_status_request_frame
        if not is_readonly_status_request_frame(message):
            raise DirectCANBlocked('状态通道只允许 J1–J8 只读状态查询帧；运动、设零、参数写入和Flash帧不能通过此通道。')
        return self._bus.send(message, *args, **kwargs)


class MotorStatusBus:
    """Read-only status queries may run while ROS2 owns motion control."""
    def __init__(self, bus):
        self._guard = bus if isinstance(bus, InterlockedBus) else InterlockedBus(bus)

    def send(self, message, *args, **kwargs):
        return self._guard.send_status_frame(message, *args, **kwargs)

    def recv(self, timeout=None):
        from openarmx_arm_driver import is_status_feedback_frame
        deadline = None if timeout is None else time.monotonic() + timeout
        while True:
            remaining = None if deadline is None else max(0, deadline - time.monotonic())
            message = self._guard.recv(timeout=remaining)
            if message is None:
                return None
            if is_status_feedback_frame(message):
                return message
            if deadline is not None and time.monotonic() >= deadline:
                return None

    def __getattr__(self, name):
        return getattr(self._guard, name)


class MotorParameterBus:
    """Narrow parameter-only permission while a real ROS2 stack is running."""
    def __init__(self, bus):
        self._guard = bus if isinstance(bus, InterlockedBus) else InterlockedBus(bus)

    def send(self, message, *args, **kwargs):
        return self._guard.send_parameter_frame(message, *args, **kwargs)

    def __getattr__(self, name):
        return getattr(self._guard, name)
