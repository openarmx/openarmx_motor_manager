"""VR receiver / IK pages sharing the isolated ROS helper, without charts."""
import copy
import time
import uuid
import re
import subprocess
import sysconfig
from pathlib import Path
from PySide6.QtCore import QUrl
from PySide6.QtGui import QDesktopServices
from PySide6.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QLabel,
    QPushButton, QTabWidget, QDialog, QDialogButtonBox, QMessageBox, QSizePolicy,
    QFrame, QComboBox, QToolButton)
from openarmx_manager.ui.RosConsolePanel import CatalogForm, LinkedChoices, scroll, equal
from openarmx_manager.ui.console_style import apply_pointing_hand_cursors
from openarmx_manager.ui.i18n import translate_widget_tree


DEFAULT_FAST_RESPONSE_OVERRIDES = {}


class VrPipelinePanel(QWidget):
    def __init__(self, console, kind, parent=None):
        super().__init__(parent)
        self.console, self.kind = console, kind
        self.bridge = console.bridge
        self.fields, self.settings = [], {}
        self.runtime = None
        self.pending = None
        self.applied_wait = None
        self._running_backend = None
        self._running_response_mode = None
        self._active_response_mode = 'precision'
        self._network_cache = (0.0, [])
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        body = QWidget()
        root = QVBoxLayout(body)
        root.setContentsMargins(0, 0, 4, 0)
        header = QHBoxLayout()
        title = QLabel('VR 接收' if kind == 'bridge' else '通用 IK')
        title.setObjectName('pageTitle')
        title.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Fixed)
        header.addWidget(title)
        header.addStretch()
        self.guide_button = None
        if self.kind == 'ik':
            self.guide_button = QToolButton()
            self.guide_button.setText('?')
            self.guide_button.setObjectName('ikHelpButton')
            self.guide_button.setToolTip('打开 IK 算法说明')
            self.guide_button.setAccessibleName('IK算法说明')
            self.guide_button.clicked.connect(self.open_ik_guide)
            header.addWidget(self.guide_button)
        root.addLayout(header)
        subtitle = QLabel('Pico UDP → ROS 姿态与按键 · 自动联动映射至 250 Hz 实时笛卡尔控制器与夹爪' if kind == 'bridge' else '独立于输入源，可接收 VR 或控制面板目标并输出关节参考')
        subtitle.setObjectName('pageSubtitle')
        subtitle.setWordWrap(True)
        subtitle.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Minimum)
        root.addWidget(subtitle)
        self.status = QLabel('请在控制栈页面连接 ROS 环境。')
        self.status.setObjectName('stateCard')
        self.status.setWordWrap(True)
        self.status.setMinimumHeight(42)
        self.status.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Minimum)
        root.addWidget(self.status)
        if self.kind == 'ik':
            # Keep the algorithm choice on the page where users start VR IK.
            # The hidden combo remains the single source of truth for startup
            # values and lets the existing LinkedChoices styling match the
            # control-stack page.
            self.ik_backend = QComboBox()
            self.ik_backend.addItem('RT 笛卡尔映射(零外部IK)', 'vr_cartesian_rt_mapper')
            self.ik_backend_choices = LinkedChoices(self.ik_backend)
            mode_card = QFrame()
            mode_card.setObjectName('rosOptionsCard')
            self.ik_mode_card = mode_card
            mode_layout = QHBoxLayout(mode_card)
            mode_layout.setContentsMargins(16, 10, 16, 10)
            mode_layout.setSpacing(12)
            mode_label = QLabel('IK 算法')
            mode_label.setObjectName('compactFieldLabel')
            mode_layout.addWidget(mode_label)
            mode_layout.addWidget(self.ik_backend_choices, 1)
            root.addWidget(mode_card)
            self.ik_response_mode = QComboBox()
            self.ik_response_mode.addItem('精准模式', 'precision')
            self.ik_response_mode.addItem('快速模式', 'fast')
            self.ik_response_choices = LinkedChoices(self.ik_response_mode)
            response_card = QFrame()
            response_card.setObjectName('rosOptionsCard')
            self.ik_response_card = response_card
            response_layout = QHBoxLayout(response_card)
            response_layout.setContentsMargins(16, 10, 16, 10)
            response_layout.setSpacing(12)
            response_label = QLabel('响应模式')
            response_label.setObjectName('compactFieldLabel')
            self.ik_response_label = response_label
            response_layout.addWidget(response_label)
            response_layout.addWidget(self.ik_response_choices, 1)
            root.addWidget(response_card)
            policy_card = QFrame()
            policy_card.setObjectName('rosOptionsCard')
            self.qp_policy_card = policy_card
            policy_layout = QHBoxLayout(policy_card)
            policy_layout.setContentsMargins(16, 8, 16, 8)
            policy_layout.setSpacing(12)
            policy_label = QLabel('未收敛处理策略')
            policy_label.setObjectName('compactFieldLabel')
            self.qp_policy_label = policy_label
            policy_layout.addWidget(policy_label)
            self.qp_policy = QComboBox()
            self.qp_policy.setObjectName('nonconvergedPolicy')
            self.qp_policy.addItem('best_effort（尽力而为）', 'best_effort')
            self.qp_policy.addItem('hold_last（保持最后目标）', 'hold_last')
            self.qp_policy.addItem('strict（严格停止）', 'strict')
            self.qp_policy.setToolTip(
                '对 DLS、QP、FD 生效。best_effort 接受有限结果，hold_last 保留此前目标，strict 未收敛时立即停止。')
            policy_layout.addWidget(self.qp_policy, 1)
            root.addWidget(policy_card)
            self.algorithm_hint = QLabel()
            self.algorithm_hint.setObjectName('deviceMuted')
            self.algorithm_hint.setWordWrap(True)
            self.algorithm_hint.setContentsMargins(16, 0, 16, 2)
            root.addWidget(self.algorithm_hint)
            self.ik_backend.currentIndexChanged.connect(self._ik_backend_changed)
            self.ik_response_mode.currentIndexChanged.connect(self._ik_response_mode_changed)
            self.qp_policy.currentIndexChanged.connect(self._qp_policy_changed)
            self.sync_backend('vr_cartesian_rt_mapper', load_settings=False)
        bar = QHBoxLayout()
        self.toggle_button = QPushButton('启动接收器' if kind == 'bridge' else '启动 IK')
        self.toggle_button.setObjectName('primaryButton')
        # Preserve the old attributes for callers while exposing one
        # stateful action in the UI.
        self.start_button = self.toggle_button
        self.stop_button = self.toggle_button
        self.configure_button = QPushButton('⚙ 启动参数')
        bar.addWidget(self.toggle_button, 2)
        bar.addWidget(self.configure_button, 0)
        bar.addStretch()
        root.addLayout(bar)
        self.summary = QLabel('尚未取得参数目录。')
        self.summary.setWordWrap(True)
        self.summary.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Minimum)
        root.addWidget(self.summary)
        # Keep all flexible vertical space below the action area.
        root.addStretch(1)
        outer.addWidget(scroll(body))
        # Runtime parameter services remain implemented for diagnostics and
        # compatibility, but the normal user workflow is startup-configure →
        # start.  Keep the backing widget hidden so this page stays concise.
        self.tabs = QTabWidget(self)
        self.tabs.setVisible(False)
        live = QWidget()
        self.live_layout = QVBoxLayout(live)
        from PySide6.QtCore import Qt
        self.live_layout.setAlignment(Qt.AlignmentFlag.AlignTop)
        actions = QHBoxLayout()
        self.read_button = QPushButton('读取实际参数')
        self.apply_button = QPushButton('应用修改并读回')
        self.apply_button.setVisible(kind == 'ik')
        actions.addWidget(self.read_button)
        actions.addWidget(self.apply_button)
        actions.addStretch()
        self.live_layout.addLayout(actions)
        hint = QLabel('接收器运行参数只读；修改启动配置后重启生效。' if kind == 'bridge' else
            '先读取实际值；黄色表示未应用修改。算法及输出格式一起原子应用。')
        hint.setWordWrap(True)
        self.live_layout.addWidget(hint)
        self.tabs.addTab(live, '运行参数')
        self.toggle_button.clicked.connect(self.toggle)
        self.configure_button.clicked.connect(self.configure)
        self.read_button.clicked.connect(self.read)
        self.apply_button.clicked.connect(self.apply)
        self.bridge.received.connect(self.on_backend_event)
        self.bridge.changed.connect(self.refresh)
        console.timer.timeout.connect(self._on_timer_refresh)
        apply_pointing_hand_cursors(self)
        self.refresh()

    def _on_timer_refresh(self):
        if not self.isVisible() and not self.bridge.running.get(self.kind):
            return
        self.refresh()

    def showEvent(self, event):
        super().showEvent(event)
        self.refresh()

    def open_ik_guide(self):
        """Open the VR teleoperation / controller reference documentation."""
        repo_root = Path(__file__).resolve().parents[2]
        candidates = (
            repo_root.parent / 'openarmx_teleop_vr' / 'REFERENCE_CN.md',
            repo_root / 'REFERENCE_CN.md',
            repo_root / 'README_CN.md',
            repo_root / 'README.md',
        )
        guide = next((path for path in candidates if path.is_file()), None)
        if guide is None:
            QMessageBox.information(
                self,
                'VR 与控制说明',
                '未找到参考文档，请确认 openarmx_teleop_vr/REFERENCE_CN.md 或 openarmx_manager/README_CN.md 存在。',
            )
            return
        if not QDesktopServices.openUrl(QUrl.fromLocalFile(str(guide))):
            QMessageBox.information(self, 'VR 与控制说明', f'文档位置：{guide}')

    def target(self):
        prefix = '/' + (self.console.namespace.strip('/') + '/' if self.console.namespace.strip('/') else '')
        if self.kind == 'bridge':
            return prefix + 'openarmx_teleop_bridge_vr_node'
        return prefix + 'vr_cartesian_rt_mapper'

    def _backend_label(self, backend, english=False):
        labels = {
            'vr_cartesian_rt_mapper': 'RT Cartesian Mapper (no external IK)' if english else 'RT 笛卡尔映射（零外部 IK）',
        }
        return labels.get(backend, backend)

    def _detected_backend(self):
        """Infer the active mapper from the discovered node when possible."""
        prefix = '/' + (self.console.namespace.strip('/') + '/' if self.console.namespace.strip('/') else '')
        if (prefix + 'vr_cartesian_rt_mapper') in self.bridge.nodes:
            return 'vr_cartesian_rt_mapper'
        return None

    def _supports_response_mode(self, backend=None):
        return False

    def _response_mode_setting_key(self, backend=None):
        return None

    def _response_mode(self, backend=None):
        return 'precision'

    def _sync_response_mode_selector(self, backend=None):
        if self.kind != 'ik' or not hasattr(self, 'ik_response_mode'):
            return 'precision'
        backend = backend or self.settings.get('ik_backend', 'vr_cartesian_rt_mapper')
        mode = self._response_mode(backend)
        index = self.ik_response_mode.findData(mode)
        self.ik_response_mode.blockSignals(True)
        self.ik_response_mode.setCurrentIndex(index if index >= 0 else 0)
        self.ik_response_mode.blockSignals(False)
        self.ik_response_choices.sync()
        self._active_response_mode = mode
        return mode

    def _backend_settings_key(self, backend=None, response_mode=None):
        if self.kind == 'bridge':
            return 'pipeline_bridge'
        return 'pipeline_ik_vr_mapper'

    def _preset_defaults(self, backend, fields, response_mode):
        return {f['name']: copy.deepcopy(f['default']) for f in fields}

    def _load_backend_settings(self, backend):
        backend = 'vr_cartesian_rt_mapper'
        fields = self.bridge.pipeline_schema.get('vr_mapper', [])
        mode = self._sync_response_mode_selector(backend)
        defaults_map = self._preset_defaults(backend, fields, mode)
        stored = self.console.settings.get(self._backend_settings_key(backend, mode), {})
        self.fields = fields
        self.settings = {k: copy.deepcopy(stored.get(k, v)) for k, v in defaults_map.items()}
        self.settings['ik_backend'] = backend
        if self.kind == 'ik':
            self._sync_qp_policy_editor()

    def _policy_spec(self, backend=None):
        return ('vr_mapper', 'pipeline_ik_vr_mapper', '')

    def _qp_policy_value(self):
        return 'best_effort'

    def sync_backend(self, backend, *, load_settings=True):
        """Sync the hidden combo and visible LinkedChoices highlight together."""
        if self.kind != 'ik' or not hasattr(self, 'ik_backend'):
            return
        index = self.ik_backend.findData(backend)
        self.ik_backend.blockSignals(True)
        self.ik_backend.setCurrentIndex(index if index >= 0 else 0)
        self.ik_backend.blockSignals(False)
        self.ik_backend_choices.sync()
        effective = self.ik_backend.currentData() or 'vr_cartesian_rt_mapper'
        if load_settings:
            self._load_backend_settings(effective)
        else:
            self.settings['ik_backend'] = effective
            self._sync_response_mode_selector(effective)
            self._sync_qp_policy_editor()

    def _sync_qp_policy_editor(self):
        if not hasattr(self, 'qp_policy'):
            return
        self.qp_policy.setEnabled(False)
        self.qp_policy_label.setToolTip('RT 笛卡尔映射由实时笛卡尔控制器原生求解，不使用外部 IK 未收敛策略。')

    def _qp_policy_changed(self, *_):
        if self.kind != 'ik' or not hasattr(self, 'qp_policy'):
            return
        self.refresh()

    def configure(self):
        if self.kind == 'ik':
            backend = self.ik_backend.currentData() or 'vr_cartesian_rt_mapper'
            if not self.fields or self.settings.get('ik_backend') != backend:
                self._load_backend_settings(backend)
        if not self.fields:
            self.console.warn('请先连接 ROS 环境以读取启动参数目录。')
            return
        dialog = QDialog(self)
        dialog.setWindowTitle('VR 接收启动参数' if self.kind == 'bridge' else 'VR 笛卡尔映射启动参数')
        dialog.resize(790, 720)
        layout = QVBoxLayout(dialog)
        form_kind = 'vr_mapper' if self.kind == 'ik' else self.kind
        form = CatalogForm(self.fields, self.settings, kind=form_kind)
        form.edited()
        layout.addWidget(scroll(form), 1)
        note = QLabel('确定只保存下次启动配置；当前运行参数不变。')
        layout.addWidget(note)
        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel)
        buttons.accepted.connect(dialog.accept)
        buttons.rejected.connect(dialog.reject)
        layout.addWidget(buttons)
        if dialog.exec() == QDialog.DialogCode.Accepted:
            try:
                self.settings = form.values()
                if self.kind == 'ik':
                    self.settings['ik_backend'] = self.ik_backend.currentData() or 'vr_cartesian_rt_mapper'
                self.console.settings[self._backend_settings_key()] = {
                    key: value for key, value in self.settings.items()
                    if key != 'ik_backend'}
                self._sync_qp_policy_editor()
                self.console.save_preferences()
                self.refresh()
            except Exception as error:
                self.console.warn(error)

    def _persist_current_slot(self, backend, response_mode):
        slot_key = self._backend_settings_key(backend, response_mode)
        current = {key: copy.deepcopy(value) for key, value in self.settings.items()
                   if key != 'ik_backend'}
        if self.fields:
            self.console.settings[slot_key] = current
        elif current:
            merged = dict(self.console.settings.get(slot_key, {}))
            merged.update(current)
            self.console.settings[slot_key] = merged

    def _ik_backend_changed(self, *_):
        if self.kind != 'ik':
            return
        previous = self.settings.get('ik_backend', 'vr_cartesian_rt_mapper')
        self._persist_current_slot(previous, self._active_response_mode)
        self._load_backend_settings(self.ik_backend.currentData() or 'vr_cartesian_rt_mapper')
        self.console.settings['ik_backend'] = self.settings['ik_backend']
        index = self.console.ik_backend.findData(self.ik_backend.currentData())
        if index >= 0 and self.console.ik_backend.currentIndex() != index:
            self.console.ik_backend.setCurrentIndex(index)
        self.console.save_preferences()
        self.refresh()

    def _ik_response_mode_changed(self, *_):
        return

    def start(self):
        try:
            if self.kind == 'ik':
                selected_backend = self.ik_backend.currentData() or 'vr_cartesian_rt_mapper'
                if not self.fields or self.settings.get('ik_backend') != selected_backend:
                    self._load_backend_settings(selected_backend)
                self.settings['ik_backend'] = selected_backend
                self.console.settings['ik_backend'] = selected_backend
                self.console.save_preferences()
                plugins = self.bridge.snapshot.get('plugins', [])
                fake = bool(plugins) and all('GenericSystem' in p for p in plugins)
                if not fake:
                    answer = QMessageBox.question(self, '确认启动真机 VR 映射',
                        '即将启动 VR 实时笛卡尔映射节点并向笛卡尔控制器发布目标位姿。请确认机械臂及周围空间安全、当前输入源已经处于安全状态。',
                        QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No, QMessageBox.StandardButton.No)
                    if answer != QMessageBox.StandardButton.Yes:
                        return
                self._running_backend = selected_backend
                self._running_response_mode = self._response_mode(selected_backend)
            self.bridge._starting_kind = self.kind
            self.bridge.start(self.kind, dict(self.settings))
        except Exception as error:
            if self.kind == 'ik':
                self._running_backend = None
                self._running_response_mode = None
            if not self.bridge.busy:
                self.bridge._starting_kind = None
            self.console.warn(error)

    def toggle(self):
        if self.bridge.running.get(self.kind, False):
            self.stop()
        else:
            self.start()

    def stop(self):
        message = '停止接收器会先停止本软件启动的 IK。确认停止？' if self.kind == 'bridge' else '确认停止本软件启动的 IK？'
        title = '停止 VR 接收器' if self.kind == 'bridge' else '停止 IK'
        if QMessageBox.question(self, title, message,
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No) == QMessageBox.StandardButton.Yes:
            self.console.invoke('stop_' + self.kind)

    def read(self):
        self.submit('read_pipeline')

    def apply(self):
        try:
            changes = self.runtime.dirty() if self.runtime else {}
            if not changes:
                return
            if 'algorithm_mode' in changes or 'output_format' in changes:
                changes.update({key:self.runtime.value(key) for key in ('algorithm_mode','output_format')})
            self.submit('set_pipeline', values=changes)
        except Exception as error:
            self.console.warn(error)

    def submit(self, action, **payload):
        try:
            self.pending = uuid.uuid4().hex
            self.bridge.send(action, kind=self.kind, request=self.pending, **payload)
        except Exception as error:
            self.pending = None
            self.console.warn(error)
        self.refresh()

    def _active_ipv4_addresses(self):
        """Return active global IPv4 addresses grouped by interface type."""
        now = time.monotonic()
        if self._network_cache[0] > 0 and now - self._network_cache[0] < 15:
            return self._network_cache[1]
        addresses = []
        try:
            result = subprocess.run(
                ['ip', '-4', '-o', 'addr', 'show', 'up', 'scope', 'global'],
                capture_output=True, text=True, timeout=.5, check=False)
            for line in result.stdout.splitlines():
                match = re.match(r'\d+:\s+([^ ]+)\s+inet\s+([0-9.]+)/', line)
                if not match:
                    continue
                interface, address = match.groups()
                if interface.startswith(('wl', 'wlan')):
                    kind = '无线'
                elif interface.startswith(('en', 'eth')):
                    kind = '有线'
                else:
                    continue
                addresses.append((kind, interface, address))
        except (OSError, subprocess.SubprocessError):
            addresses = []
        self._network_cache = (now, addresses)
        return addresses

    def _bridge_startup_summary(self, *, allow_probe: bool = True):
        values = self.settings
        if not values:
            return '连接 ROS 后获取当前安装版本的参数目录。'
        listen = str(values.get('listen_address', '0.0.0.0'))
        port = values.get('listen_port', '—')
        stamp = values.get('stamp_mode', '—')
        if listen in ('0.0.0.0', '::', ''):
            listen_text = '监听全部网卡'
            grouped = self._active_ipv4_addresses() if allow_probe else self._network_cache[1]
            wired = ', '.join(address for kind, _iface, address in grouped if kind == '有线')
            wireless = ', '.join(address for kind, _iface, address in grouped if kind == '无线')
            parts = []
            if wired:
                parts.append('当前有线：' + wired)
            if wireless:
                parts.append('当前无线：' + wireless)
            if not parts:
                parts.append('未检测到活动网络地址')
            listen_text += ' · ' + ' · '.join(parts)
        else:
            listen_text = '监听地址：' + listen
        return f'下次启动：{listen_text} · UDP端口：{port} · 时间戳：{stamp}'

    def on_backend_event(self, event):
        if event.get('event') == 'ready':
            if self.kind == 'ik':
                backend = self.console.settings.get('ik_backend', self.ik_backend.currentData() or 'vr_cartesian_rt_mapper')
                self.sync_backend(backend, load_settings=True)
                self.console.settings['ik_backend'] = self.ik_backend.currentData()
            else:
                self.fields = self.bridge.pipeline_schema.get(self.kind, [])
                stored = self.console.settings.get('pipeline_' + self.kind, {})
                self.settings = {f['name']:stored.get(f['name'],f['default']) for f in self.fields}
            if self.runtime:
                self.live_layout.removeWidget(self.live_scroll)
                self.live_scroll.deleteLater()
            runtime_kind = 'vr_mapper' if self.kind == 'ik' else self.kind
            self.runtime = CatalogForm(self.fields, live=True, kind=runtime_kind)
            if self.kind == 'bridge':
                self.runtime.setEnabled(False)
            self.runtime.changed.connect(self.refresh)
            self.live_scroll = scroll(self.runtime)
            self.live_layout.addWidget(self.live_scroll, 1)
        elif event.get('event') == 'pipeline_parameters' and event.get('request') == self.pending:
            self.pending = None
            if event.get('success'):
                values = dict(self.runtime.baseline) if event.get('action') == 'set' else {}
                values.update(event.get('values', {}))
                self.runtime.assign(values)
                self.console.page.log('VR 参数已读取并校验。', 'SUCCESS')
                if self.kind == 'ik' and event.get('action') == 'set':
                    self.applied_wait = (time.monotonic()+5, dict(values))
            else:
                self.console.warn(event.get('reason','VR 参数操作未确认成功。'))
        elif event.get('event') == 'error':
            self.pending = None
        self.refresh()

    def refresh(self):
        b = self.bridge
        if not b.busy:
            b._starting_kind = None
        fresh = b.ready and time.monotonic()-b.graph_at < 2
        online = fresh and self.target() in b.nodes
        if not b.ready:
            self.pending = None
            if self.runtime and self.runtime.baseline:
                self.runtime.assign({})
        running = bool(b.running.get(self.kind, False))
        if self.kind == 'ik' and not running:
            self._running_backend = None
            self._running_response_mode = None
        active_backend = None
        if self.kind == 'ik':
            selected_backend = self.settings.get('ik_backend', 'vr_cartesian_rt_mapper')
            supports_response = self._supports_response_mode(selected_backend)
            is_vr_mapper = (selected_backend == 'vr_cartesian_rt_mapper')
            self.ik_backend_choices.setVisible(True)
            self.ik_response_card.setVisible(supports_response)
            if hasattr(self, 'qp_policy_card'):
                self.qp_policy_card.setVisible(not is_vr_mapper)
            self.configure_button.setVisible(True)
            self.read_button.setVisible(True)
            self.apply_button.setVisible(True)
            self._refresh_algorithm_hint()
            self._sync_qp_policy_editor()
            active_backend = (
                (self._running_backend or selected_backend)
                if running else self._detected_backend())
            locked = b.busy or b.running.get('ik', False)
            self.ik_backend.setEnabled(not locked)
            self.ik_backend_choices.sync()
            active_index = self.ik_backend.findData(active_backend) if active_backend else -1
            self.ik_backend_choices.set_active_selection(bool(active_backend), active_index=active_index)
            mode_running = bool(active_backend)
            if self.ik_mode_card.property('running') is not mode_running:
                self.ik_mode_card.setProperty('running', mode_running)
                self.ik_mode_card.style().unpolish(self.ik_mode_card)
                self.ik_mode_card.style().polish(self.ik_mode_card)
            self._sync_response_mode_selector(selected_backend)
            self.ik_response_mode.setEnabled(supports_response and not locked)
            self.ik_response_choices.sync()
            active_resp = (self._running_response_mode or self._response_mode(active_backend)
                           if (running and self._supports_response_mode(active_backend)) else None)
            active_resp_idx = self.ik_response_mode.findData(active_resp) if active_resp else -1
            self.ik_response_choices.set_active_selection(bool(active_resp), active_index=active_resp_idx)
            resp_running = bool(active_resp)
            if self.ik_response_card.property('running') is not resp_running:
                self.ik_response_card.setProperty('running', resp_running)
                self.ik_response_card.style().unpolish(self.ik_response_card)
                self.ik_response_card.style().polish(self.ik_response_card)
        stopping = getattr(b, 'stopping', {}).get(self.kind, False)
        starting = (b.busy and not running and not stopping
                    and getattr(b, '_starting_kind', None) in (None, self.kind))
        self.toggle_button.setEnabled(
            (b.ready and running and not stopping) or (fresh and not running and not b.busy and bool(self.fields)))
        toggle_text = (
            ('正在停止接收器…' if self.kind == 'bridge' else '正在停止 IK…') if stopping else
            (('停止接收器' if self.kind == 'bridge' else '停止 IK') if running else
             (('正在启动接收器…' if self.kind == 'bridge' else '正在启动 IK…') if starting else
              ('启动接收器' if self.kind == 'bridge' else '启动 IK'))))
        if self.toggle_button.text() != toggle_text:
            self.toggle_button.setText(toggle_text)
        toggle_obj = 'dangerButton' if running else 'primaryButton'
        if self.toggle_button.objectName() != toggle_obj:
            self.toggle_button.setObjectName(toggle_obj)
            self.toggle_button.style().unpolish(self.toggle_button)
            self.toggle_button.style().polish(self.toggle_button)
        toggle_css = 'color:#b33b43;border-color:#e4b6b6;' if running else ''
        if self.toggle_button.styleSheet() != toggle_css:
            self.toggle_button.setStyleSheet(toggle_css)
        self.configure_button.setEnabled(bool(self.fields) and not b.busy and not running)
        self.read_button.setEnabled(online and self.pending is None and not b.busy)
        dirty = False
        try:
            dirty = bool(self.runtime and self.runtime.dirty())
        except (ValueError,TypeError):
            pass
        self.apply_button.setEnabled(online and dirty and self.pending is None and not b.busy)
        owner = '本软件启动' if running else '外部节点'
        if online:
            text = owner + ' · 在线'
        elif running:
            text = owner + (' · 节点发现中' if fresh else ' · 正在启动')
        else:
            text = '节点未在线' if fresh else '请连接 ROS 环境，等待新鲜发现信息'
        snapshot_fresh = time.monotonic()-self.console.snapshot_at < 3.5
        details = b.snapshot.get('pipeline',{}) if snapshot_fresh else {}
        if self.kind == 'bridge' and online:
            for side,label in (('left','左手'),('right','右手')):
                sample = details.get(side+'_pose')
                text += ' · '+label+ (f" {sample['hz']:.1f} Hz / {sample['age']*1000:.0f} ms" if sample and sample.get('age',99)<2 else ' 暂无新鲜输入')
        config = details.get('active_configuration','')
        if self.kind == 'ik' and active_backend:
            english = getattr(self.console.page, 'current_language', 'zh_CN') == 'en_US'
            text += (' · Running solver: ' + self._backend_label(active_backend, True) if english else
                     ' · 当前运行算法：' + self._backend_label(active_backend))
        if self.kind == 'ik' and config and (online or active_backend):
            english = getattr(self.console.page, 'current_language', 'zh_CN') == 'en_US'
            text += (' · Active configuration: ' if english else ' · 活动配置：') + config
        if self.kind == 'ik':
            status_running = bool(active_backend)
            if self.status.property('running') is not status_running:
                self.status.setProperty('running', status_running)
                self.status.style().unpolish(self.status)
                self.status.style().polish(self.status)
        if self.status.text() != text:
            self.status.setText(text)
        if self.applied_wait:
            deadline, written = self.applied_wait
            keys = ('algorithm_mode','control_rate','base_link','left_tcp_link','right_tcp_link','output_format')
            parts = config.split('|')
            actual = dict(zip(keys,parts)) if len(parts)==6 and online else {}
            match = bool(actual)
            for key in keys:
                if key in written:
                    try:
                        match = match and (equal(float(actual.get(key,-1)),written[key]) if key=='control_rate' else actual.get(key)==str(written[key]))
                    except ValueError:
                        match = False
            if match or time.monotonic()>deadline:
                self.console.page.log('IK 活动算法、频率及坐标框已确认；其余参数按服务契约应用。' if match else
                    'IK 参数已读回，但活动配置尚未匹配，请检查日志。', 'SUCCESS' if match else 'WARNING')
                self.applied_wait = None
        if self.kind == 'bridge':
            summary_text = self._bridge_startup_summary(allow_probe=self.isVisible())
        else:
            keys = ('control_rate', 'base_frame', 'position_scale_xyz',
                    'grip_threshold', 'gripper_enable')
            backend = self.settings.get('ik_backend', 'vr_cartesian_rt_mapper')
            backend_text = 'RT 笛卡尔映射(零外部IK)'
            detail_parts = [k + ' = ' + str(self.settings[k]) for k in keys if k in self.settings]
            detail = ' · '.join(detail_parts)
            if active_backend:
                active_text = self._backend_label(active_backend, getattr(self.console.page, 'current_language', 'zh_CN') == 'en_US')
                summary_text = (('当前运行：IK = ' if getattr(self.console.page, 'current_language', 'zh_CN') != 'en_US' else
                                 'Running: IK = ') + active_text + (' · ' + detail if detail else ''))
            else:
                summary_text = ('下次启动：IK = ' + backend_text + (' · ' + detail if detail else '')
                                if self.settings else '连接 ROS 后获取当前安装版本的参数目录。')
        if self.summary.text() != summary_text:
            self.summary.setText(summary_text)
        page = getattr(self.console, 'page', None)
        if page is not None and page.current_language == 'en_US':
            for dynamic_widget in (self.status, self.toggle_button, self.summary):
                translate_widget_tree(dynamic_widget, page.current_language, page.translations)

    def _refresh_algorithm_hint(self):
        """Explain the RT Cartesian VR mapper in one sentence."""
        if not hasattr(self, 'algorithm_hint'):
            return
        self.algorithm_hint.setText(
            '轻量化 VR 前端映射：仅做 Grip 锚点映射与 Trigger 夹爪转发，直接输出基座系 ~/target_pose 至 250 Hz 实时笛卡尔控制器（支持与 Cartesian RT / 统一控制栈任意顺序启动）。')
