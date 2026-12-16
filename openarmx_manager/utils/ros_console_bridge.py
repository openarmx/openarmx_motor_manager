"""Optional ROS console adapter. PySide6 UI never imports ROS or PyQt5."""
import json
import codecs
import os
from pathlib import Path
import re
import time
import weakref

from PySide6.QtCore import QObject, QProcess, Signal, QTimer


class ConsoleRegistry:
    """Resource-scoped cross-page ownership: block only genuine conflicts."""
    members = weakref.WeakSet()

    @staticmethod
    def _effective_domain(bridge):
        raw = str(getattr(bridge, 'domain', '') or '').strip()
        if raw:
            return raw
        return str(os.environ.get('ROS_DOMAIN_ID', '0') or '0').strip() or '0'

    @staticmethod
    def _effective_namespace(bridge):
        return str(getattr(bridge, 'namespace', '') or '').strip('/')

    @classmethod
    def conflict(cls, current, *, channels=None, use_fake_hardware=None):
        cur_domain = cls._effective_domain(current)
        cur_ns = cls._effective_namespace(current)
        cur_channels = frozenset(str(c).strip() for c in (channels or ()) if str(c or '').strip())
        for bridge in tuple(cls.members):
            if bridge is current:
                continue
            if not (bridge.busy or any(bridge.running.values())):
                continue
            other_domain = cls._effective_domain(bridge)
            other_ns = cls._effective_namespace(bridge)
            if other_domain == cur_domain and other_ns == cur_ns:
                ns_label = '/' + cur_ns if cur_ns else '/'
                return (f'另一机器人已在同一 ROS 域（DOMAIN_ID={cur_domain}）与命名空间（{ns_label}）'
                        '运行或启动控制栈；请修改命名空间或 ROS_DOMAIN_ID 后再并发启动。')
            other_fake = getattr(bridge, 'active_fake', None)
            if use_fake_hardware is False and other_fake is not True:
                other_channels = frozenset(
                    str(c).strip() for c in (getattr(bridge, 'active_channels', ()) or ()) if str(c or '').strip()
                )
                if cur_channels and other_channels:
                    overlap = sorted(cur_channels & other_channels)
                    if overlap:
                        return '另一机器人正在占用相同 CAN 接口（' + '、'.join(overlap) + '），禁止并发启动。'
                elif not other_channels:
                    return '另一机器人正在使用未明确通道的真机控制栈，禁止并发启动。'
        return ''


def validate_channels(right, left, pages=(), current=None):
    if not right or not left or right == left:
        raise ValueError('左右臂 CAN 必须非空且不同。')
    for page in pages:
        if page is not current and {right, left} & {page.right_channel, page.left_channel}:
            raise ValueError('CAN 已分配给机器人：' + page.robot_name)


def validate_namespace(namespace):
    namespace = str(namespace).strip('/')
    if namespace and any(not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', s) for s in namespace.split('/')):
        raise ValueError('命名空间各段必须以字母或下划线开头，只能包含字母、数字、下划线。')
    return namespace


class RosConsoleBridge(QObject):
    received = Signal(object)
    line = Signal(str, str)
    changed = Signal()

    def __init__(self, robot_id, parent=None):
        super().__init__(parent)
        self.robot_id = robot_id
        self.namespace = ''
        self.domain = ''
        self.active_channels = ()
        self.active_fake = None
        self.running = {'control': False, 'ctc': False, 'moveit': False, 'bridge': False, 'ik': False}
        self.stopping = {'control': False, 'ctc': False, 'moveit': False, 'bridge': False, 'ik': False}
        self.busy = False
        self.ready = False
        self.available = False
        self.nodes = []
        self.graph_at = 0.
        self.snapshot = {}
        self.schema = []
        self.runtime_schema = []
        self.pipeline_schema = {}
        self.ik_presets = {}
        self.response_presets = {}
        self.settings = {}
        self._buffer = ''
        self._errors = ''
        self._shutdown_requested = False
        self._close_requested_at = 0.0
        self._stdout_decoder = codecs.getincrementaldecoder('utf-8')(errors='replace')
        self._stderr_decoder = codecs.getincrementaldecoder('utf-8')(errors='replace')
        self._owned_pids = {}
        self.process = QProcess(self)
        self.process.setProcessChannelMode(QProcess.ProcessChannelMode.SeparateChannels)
        self.process.readyReadStandardOutput.connect(self._read)
        self.process.readyReadStandardError.connect(self._stderr)
        self.process.finished.connect(self._finished)
        self.process.errorOccurred.connect(self._error)
        self.connection_timer = QTimer(self)
        self.connection_timer.setSingleShot(True)
        self.connection_timer.setInterval(20000)
        self.connection_timer.timeout.connect(self._connection_timeout)
        ConsoleRegistry.members.add(self)

    @property
    def active(self):
        return self.process.state() != QProcess.ProcessState.NotRunning

    def connect_ros(self, setup_file, workspace_file, namespace='', domain=''):
        if self.active:
            return
        self.reconcile_unknown()
        if any(self.running.values()):
            raise RuntimeError('原 ROS 子进程状态未知，请先核实并停止原控制栈，再重新连接。')
        setup_file = Path(setup_file).expanduser()
        workspace_file = Path(workspace_file).expanduser()
        if not setup_file.is_file() or not workspace_file.is_file():
            raise ValueError('ROS / 工作区 setup.bash 不存在，请检查环境设置。')
        namespace = validate_namespace(namespace)
        if str(domain).strip() and (not str(domain).isdigit() or not 0 <= int(domain) <= 232):
            raise ValueError('ROS_DOMAIN_ID 需要 0–232 的整数或留空继承环境。')
        self.namespace = namespace
        self.domain = str(domain).strip()
        helper = Path(__file__).resolve().parents[1] / 'scripts' / 'ros_console_backend.py'
        command = 'source "$1" && source "$2" && exec /usr/bin/python3 -u "$3" "$4"'
        env = self.process.processEnvironment()
        # systemEnvironment is necessary: default processEnvironment may be empty.
        from PySide6.QtCore import QProcessEnvironment
        env = QProcessEnvironment.systemEnvironment()
        if str(domain).strip():
            env.insert('ROS_DOMAIN_ID', str(domain))
        # QCoreApplication needs no display backend. Preserve desktop display
        # settings so RViz children can open a real window.
        self.process.setProcessEnvironment(env)
        self.ready = False
        self._shutdown_requested = False
        self._close_requested_at = 0.0
        self.stopping = {k: False for k in self.stopping}
        self._buffer = self._errors = ''
        self._stdout_decoder.reset()
        self._stderr_decoder.reset()
        self.process.start('/bin/bash', ['-c', command, 'openarmx-console',
                           str(setup_file), str(workspace_file), str(helper), namespace])
        self.connection_timer.start()
        self.line.emit('正在连接 ROS 后台（只读发现，不使能电机）', 'INFO')

    def _connection_timeout(self):
        if self.active and not self.ready and not any(self.running.values()):
            self.line.emit('ROS 后台连接超时，请检查环境设置和依赖。', 'ERROR')
            self.process.terminate()

    def send(self, action, **values):
        if not self.ready:
            raise RuntimeError('ROS 后台未就绪；请先连接 ROS 环境。')
        self.process.write((json.dumps(dict(action=action, **values), ensure_ascii=False) + '\n').encode())

    def start(self, kind, values, *, channels=None, use_fake_hardware=None):
        if kind == 'control':
            if use_fake_hardware is None and isinstance(values, dict) and 'use_fake_hardware' in values:
                use_fake_hardware = bool(values['use_fake_hardware'])
            if channels is None and isinstance(values, dict):
                from openarmx_manager.utils.modular_launch_builder import target_can_channels
                channels = target_can_channels(values)
        reason = ConsoleRegistry.conflict(self, channels=channels, use_fake_hardware=use_fake_hardware)
        if reason:
            raise RuntimeError(reason)
        if self.busy:
            raise RuntimeError('启动/停止任务正在执行。')
        if kind == 'control':
            self.active_fake = use_fake_hardware
            self.active_channels = tuple(channels or ())
        self.busy = True
        try:
            self.send('start_' + kind, values=values)
        except Exception:
            self.busy = False
            if kind == 'control':
                self.active_fake = None
                self.active_channels = ()
            raise
        self.changed.emit()

    def _stderr(self):
        message = self._stderr_decoder.decode(bytes(self.process.readAllStandardError())).strip()
        if message:
            self._errors = (self._errors + '\n' + message)[-5000:]
            self.line.emit(message, 'WARNING')

    def _read(self):
        self._buffer += self._stdout_decoder.decode(bytes(self.process.readAllStandardOutput()))
        while '\n' in self._buffer:
            row, self._buffer = self._buffer.split('\n', 1)
            try:
                data = json.loads(row)
            except ValueError:
                if row.strip():
                    self.line.emit(row, 'INFO')
                continue
            if not isinstance(data, dict):
                continue
            kind = data.get('event')
            if kind == 'ready':
                self.connection_timer.stop()
                self.ready = self.available = True
                self.schema = data['fields']
                self.runtime_schema = data['runtime_fields']
                self.pipeline_schema = data.get('pipeline_fields', {})
                self.ik_presets = data.get('ik_presets', {})
                self.response_presets = data.get('response_presets', {})
                self.changed.emit()
            elif kind == 'graph':
                self.nodes = data['nodes']
                self.graph_at = time.monotonic()
            elif kind == 'snapshot':
                self.snapshot = data
            elif kind == 'process':
                self.running[data['kind']] = data['running']
                self.stopping[data['kind']] = bool(data.get('stopping', False)) and bool(data['running'])
                if data['kind'] == 'control' and not data['running'] and not data.get('busy', False):
                    self.active_fake = None
                    self.active_channels = ()
                if data.get('pid') and data['running']:
                    self._owned_pids[data['kind']] = (data['pid'], self._pid_identity(data['pid']))
                self.busy = data.get('busy', False)
                self.changed.emit()
            elif kind == 'error':
                self.busy = False
                if not self.running.get('control'):
                    self.active_fake = None
                    self.active_channels = ()
                self.line.emit(data.get('reason', 'ROS 操作失败'), 'ERROR')
                self.changed.emit()
            elif kind == 'log':
                self.line.emit(data['line'], 'INFO')
            self.received.emit(data)

    def _error(self, error):
        if error == QProcess.ProcessError.FailedToStart:
            self.busy = False
            self.line.emit('无法启动 ROS 后台：' + self.process.errorString(), 'ERROR')
            self.changed.emit()

    def _finished(self, code, status):
        self.connection_timer.stop()
        had_launches = any(self.running.values())
        self.ready = False
        self.busy = False
        self.stopping = {k: False for k in self.stopping}
        self._shutdown_requested = False
        self._close_requested_at = 0.0
        self.nodes = []
        self.graph_at = 0.
        self.snapshot = {}
        self.line.emit('ROS 后台已退出，退出码 ' + str(code) +
                       ('；原控制进程状态未知，直接运动继续由全局互锁检测。' if had_launches else '') +
                       (('\n' + self._errors) if code else ''), 'ERROR' if code else 'INFO')
        # Do not silently mark owned launches stopped after losing contact.
        self.changed.emit()

    @staticmethod
    def _pid_identity(pid):
        try:
            parts = Path('/proc', str(pid), 'stat').read_text().rsplit(')', 1)[1].split()
            return parts[19] if parts[0] != 'Z' else None
        except (OSError, ValueError, IndexError):
            return None

    def reconcile_unknown(self):
        if self.active:
            return
        for key, (pid, identity) in self._owned_pids.items():
            if identity is not None and self._pid_identity(pid) != identity:
                self.running[key] = False

    def close_idle(self):
        self.reconcile_unknown()
        if any(self.running.values()) or self.busy:
            return False
        if not self.active:
            return True
        if self.ready:
            if not self._shutdown_requested:
                self._shutdown_requested = True
                self._close_requested_at = time.monotonic()
                self.send('shutdown')
            else:
                elapsed = time.monotonic() - self._close_requested_at
                if elapsed > 8.0:
                    self.process.kill()
                elif elapsed > 5.0:
                    self.process.terminate()
        else:
            if not self._shutdown_requested:
                self._shutdown_requested = True
                self._close_requested_at = time.monotonic()
                self.process.terminate()
            elif time.monotonic() - self._close_requested_at > 3.0:
                self.process.kill()
        return not self.active
