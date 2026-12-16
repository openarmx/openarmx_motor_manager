from openarmx_manager.paths import (
    resolve_workspace_path,
    to_workspace_relative_path,
    workspace_setup_path,
)
"""ROS pages for a robot workspace; dependencies and I/O are optional."""
import json
import math
from pathlib import Path
import shlex
import time
import uuid

from PySide6.QtCore import Qt, QTimer, Signal, QSize, QRectF, QEvent
from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QFormLayout, QGridLayout, QLabel, QApplication,
    QPushButton, QComboBox, QLineEdit, QCheckBox, QSpinBox, QDoubleSpinBox,
    QDialog, QDialogButtonBox, QScrollArea, QTabWidget, QPlainTextEdit, QSizePolicy,
    QMessageBox, QFileDialog, QButtonGroup, QFrame, QToolButton)
import yaml

from openarmx_manager.utils.ros_console_bridge import RosConsoleBridge, ConsoleRegistry, validate_namespace
from openarmx_manager.utils.ros_control_interlock import control_interlock_state
from openarmx_manager.utils.modular_launch_builder import (
    build_modular_launch_spec,
    control_v2_override_arguments,
    estimate_side_bus_load,
    normalize_modular_config,
    target_can_channels,
)
from openarmx_manager.ui.console_style import apply_pointing_hand_cursors, flash_button_text
from openarmx_manager.ui.i18n import translate_widget_tree


def scroll(widget):
    area = QScrollArea()
    area.setWidgetResizable(True)
    area.setFrameShape(QScrollArea.Shape.NoFrame)
    area.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
    area.setWidget(widget)
    return area


def equal(a, b):
    if isinstance(a, (float, int)) and not isinstance(a, bool):
        return isinstance(b, (float, int)) and math.isclose(a, b, rel_tol=1e-8, abs_tol=1e-10)
    if isinstance(a, list):
        return isinstance(b, list) and len(a) == len(b) and all(equal(x, y) for x, y in zip(a, b))
    return type(a) is type(b) and a == b


class CompactGridLayout(QGridLayout):
    """Two-column launch layout with the row visibility API used by forms."""
    def __init__(self, parent=None):
        super().__init__(parent)
        self._row_visibility = {}

    def setRowVisible(self, widget, visible):
        visible = bool(visible)
        self._row_visibility[widget] = visible
        widget.setVisible(visible)
        # A label is placed immediately before a field in the same grid row.
        index = self.indexOf(widget)
        if index >= 0:
            row, column, _row_span, _column_span = self.getItemPosition(index)
            for i in range(self.count()):
                item = self.itemAt(i)
                if item is None or item.widget() is None:
                    continue
                r, _c, _rs, _cs = self.getItemPosition(i)
                if r == row:
                    item.widget().setVisible(visible)

    def isRowVisible(self, widget):
        return self._row_visibility.get(widget, widget.isVisible())

    def setWidgetVisible(self, widget, visible):
        """Toggle one control without hiding other controls in its grid row."""
        visible = bool(visible)
        self._row_visibility[widget] = visible
        widget.setVisible(visible)


class SwitchCheckBox(QCheckBox):
    """Compact iPhone-style switch that keeps QCheckBox's public API."""

    TRACK_WIDTH = 42
    TRACK_HEIGHT = 24
    THUMB_DIAMETER = 20

    def __init__(self, text='', parent=None):
        super().__init__(text, parent)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.setMinimumHeight(30)
        self.toggled.connect(self.update)

    def sizeHint(self):
        text_width = self.fontMetrics().horizontalAdvance(self.text())
        return QSize(self.TRACK_WIDTH + 12 + text_width, max(self.TRACK_HEIGHT + 4, self.fontMetrics().height() + 8))

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)

        track_y = (self.height() - self.TRACK_HEIGHT) / 2
        track = QRectF(0, track_y, self.TRACK_WIDTH, self.TRACK_HEIGHT)
        if not self.isEnabled():
            track_color = QColor('#aab7df' if self.isChecked() else '#e5e9f1')
            text_color = QColor('#9ba5b4')
        else:
            track_color = QColor('#4561cf' if self.isChecked() else '#cbd5e5')
            text_color = QColor('#20334e')

        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(track_color)
        painter.drawRoundedRect(track, self.TRACK_HEIGHT / 2, self.TRACK_HEIGHT / 2)

        thumb_x = (self.TRACK_WIDTH - self.THUMB_DIAMETER - 2
                   if self.isChecked() else 2)
        thumb = QRectF(thumb_x, track_y + 2, self.THUMB_DIAMETER, self.THUMB_DIAMETER)
        painter.setBrush(QColor('#ffffff' if self.isEnabled() else '#f7f8fb'))
        painter.drawEllipse(thumb)

        if self.hasFocus():
            painter.setBrush(Qt.BrushStyle.NoBrush)
            painter.setPen(QPen(QColor('#263f9c'), 2))
            painter.drawRoundedRect(track.adjusted(-2, -2, 2, 2), self.TRACK_HEIGHT / 2, self.TRACK_HEIGHT / 2)

        painter.setPen(text_color)
        text_rect = QRectF(self.TRACK_WIDTH + 12, 0, max(0, self.width() - self.TRACK_WIDTH - 12), self.height())
        painter.drawText(text_rect, int(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter), self.text())


class CatalogForm(QWidget):
    changed = Signal()

    def __init__(self, fields, values=None, live=False, parent=None, kind=None):
        super().__init__(parent)
        self.fields = {f['name']: f for f in fields}
        self.editors, self.labels = {}, {}
        self.group_titles, self.group_keys = {}, {}
        self.baseline = {}
        self.kind = kind
        self.live = live
        self.loading = True
        self.context = {}
        self.form = QFormLayout(self)
        self.form.setFormAlignment(Qt.AlignmentFlag.AlignTop)
        self.form.setVerticalSpacing(12)
        self.form.setRowWrapPolicy(QFormLayout.RowWrapPolicy.WrapLongRows)
        self.form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow)
        group = None
        for key, spec in self.fields.items():
            if group != spec['group']:
                group = spec['group']
                title = QLabel(group)
                title.setObjectName('sectionTitle')
                self.form.addRow(title)
                self.group_titles[group] = title
                self.group_keys[group] = []
            self.group_keys[group].append(key)
            value = (values or {}).get(key, spec['default'])
            choices = spec.get('choices', [])
            if choices:
                editor = QComboBox()
                for choice in choices:
                    text = ('仿真 Fake' if choice else '真机 CAN') if key == 'use_fake_hardware' else str(choice)
                    editor.addItem(text, choice)
                editor.currentIndexChanged.connect(self.edited)
            elif isinstance(spec['default'], bool):
                editor = QCheckBox('开启')
                editor.toggled.connect(self.edited)
            elif isinstance(spec['default'], int):
                editor = QSpinBox()
                editor.setRange(int(spec.get('minimum') if spec.get('minimum') is not None else -1000000),
                                int(spec.get('maximum') if spec.get('maximum') is not None else 1000000))
                editor.valueChanged.connect(self.edited)
            elif isinstance(spec['default'], float):
                editor = QDoubleSpinBox()
                editor.setDecimals(6)
                editor.setRange(spec.get('minimum') if spec.get('minimum') is not None else -1e9,
                                spec.get('maximum') if spec.get('maximum') is not None else 1e9)
                editor.valueChanged.connect(self.edited)
            else:
                editor = QLineEdit()
                editor.textChanged.connect(self.edited)
            editor.setToolTip(key + '\n' + spec.get('hint', ''))
            label = QLabel(spec['label'])
            label.setWordWrap(True)
            self.form.addRow(label, editor)
            self.editors[key], self.labels[key] = editor, label
            self.set_value(key, value)
            if live:
                editor.setEnabled(False)
        self.loading = False

    def value(self, key):
        editor, spec = self.editors[key], self.fields[key]
        if isinstance(editor, QComboBox):
            return editor.currentData()
        if isinstance(editor, QCheckBox):
            return editor.isChecked()
        if isinstance(editor, (QSpinBox, QDoubleSpinBox)):
            return editor.value()
        text = editor.text()
        return json.loads(text) if isinstance(spec['default'], list) else text

    def values(self):
        return {key: self.value(key) for key in self.editors}

    def set_value(self, key, value):
        editor = self.editors[key]
        if isinstance(editor, QComboBox):
            index = editor.findData(value)
            if index >= 0:
                editor.setCurrentIndex(index)
            elif editor.count() > 0:
                editor.setCurrentIndex(0)
        elif isinstance(editor, QCheckBox):
            editor.setChecked(bool(value))
        elif isinstance(editor, (QSpinBox, QDoubleSpinBox)):
            editor.setValue(value)
        else:
            editor.setText(json.dumps(value) if isinstance(value, list) else '' if value is None else str(value))

    def assign(self, values):
        self.loading = True
        self.context = dict(values)
        if self.live:
            self.baseline = dict(values)
        for key in self.editors:
            if key in values:
                self.set_value(key, values[key])
            if self.live:
                self.editors[key].setEnabled(key in values)
        self.loading = False
        self.edited()

    def dirty(self):
        return {key: self.value(key) for key in self.baseline if key in self.editors and
                self.editors[key].isVisibleTo(self) and not equal(self.value(key), self.baseline[key])}

    def edited(self, *_):
        if self.loading:
            return
        values = dict(self.context)
        try:
            values.update(self.values())
        except (ValueError, TypeError):
            # Leave partially edited array text in place; submission reports errors.
            pass
        mode = values.get('control_mode', 'mit')
        for key, editor in self.editors.items():
            applicable = True
            if key in ('enable_forward_effort', 'feedforward_scale', 'left_feedforward_scale',
                       'right_feedforward_scale', 'rnea_enable', 'gravity') or key.startswith(('kp_joint', 'kd_joint', 'feedforward_effort_', 'feedforward_slew_')):
                applicable = str(mode).lower() == 'mit'
            if key in ('speed_kout', 'speed_acceleration', 'forward_controller_name'):
                applicable = str(mode).lower() == 'speed'
            if key == 'speed_limit':
                applicable = mode in ('speed', 'csp')
            if key == 'csp_speed_limit':
                applicable = str(mode).lower() == 'csp'
            if key == 'trajectory_retime_enable':
                applicable = mode == 'mit' and values.get('execution') == 'trajectory'
            if key == 'fake_sensor_commands':
                applicable = values.get('use_fake_hardware', True)
            if self.live:
                if key == 'speed_kout':
                    applicable = mode == 'speed' and values.get('velocity_law') == 'reference_plus_position_error'
                if key in ('acceleration_limit_enable', 'max_acceleration'):
                    applicable = mode == 'mit'
                gates = {'max_velocity': 'velocity_limit_enable', 'max_acceleration': 'acceleration_limit_enable',
                         'feedforward_effort_limit': 'feedforward_effort_limit_enable',
                         'feedforward_slew_rate': 'feedforward_slew_rate_enable'}
                if key in gates:
                    applicable = applicable and values.get(gates[key], True)
                if key in ('feedforward_scale', 'gravity') or key.startswith(('feedforward_effort_', 'feedforward_slew_')):
                    applicable = applicable and values.get('rnea_enable', True)
            if self.kind:
                from openarmx_manager.utils.console_parameter_rules import relevant
                applicable = relevant(self.kind, key, values)
            self.form.setRowVisible(editor, applicable)
            if self.live:
                try:
                    dirty = key in self.baseline and not equal(self.value(key), self.baseline[key])
                except (ValueError, TypeError):
                    dirty = True
                editor_css = 'background:#fff0bf;color:#59430c;' if dirty else ''
                if editor.styleSheet() != editor_css:
                    editor.setStyleSheet(editor_css)
        for group, title in self.group_titles.items():
            self.form.setRowVisible(title, any(self.form.isRowVisible(self.editors[key]) for key in self.group_keys[group]))
        self.changed.emit()
        page = getattr(self, 'page', None)
        if page is not None and page.current_language == 'en_US':
            translate_widget_tree(self, page.current_language, page.translations)


class LinkedChoices(QWidget):
    """Visible exclusive buttons sharing the existing launch selection model."""
    def __init__(self, combo, parent=None, tooltips=None):
        super().__init__(parent)
        self.combo = combo
        combo.setParent(self)
        combo.hide()
        self.group = QButtonGroup(self)
        self.buttons = []
        self._max_columns = None
        self._grid = QGridLayout(self)
        self._grid.setContentsMargins(0, 0, 0, 0)
        self._grid.setHorizontalSpacing(6)
        self._grid.setVerticalSpacing(6)
        for index in range(combo.count()):
            button = QPushButton(combo.itemText(index))
            button.setCheckable(True)
            button.setObjectName('launchChoice')
            button.setMinimumWidth(0)
            button.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
            button.setCursor(Qt.CursorShape.PointingHandCursor)
            if tooltips and index < len(tooltips) and tooltips[index]:
                button.setToolTip(tooltips[index])
            self.group.addButton(button, index)
            self.buttons.append(button)
        self.set_max_columns(len(self.buttons) or 1)
        self.group.idClicked.connect(combo.setCurrentIndex)
        combo.currentIndexChanged.connect(self.sync)
        self.sync()

    def set_max_columns(self, max_columns: int):
        cols = max(1, min(int(max_columns), len(self.buttons) or 1))
        if self._max_columns == cols:
            return
        self._max_columns = cols
        while self._grid.count():
            self._grid.takeAt(0)
        for index, button in enumerate(self.buttons):
            self._grid.addWidget(button, index // cols, index % cols)
        for col in range(max(len(self.buttons), 4)):
            self._grid.setColumnStretch(col, 1 if col < cols else 0)

    def sync(self, *_):
        # The hidden model widget is our child: use its explicit disabled flag,
        # not the effective flag inherited from this group during a stack run.
        self.setEnabled(not self.combo.testAttribute(Qt.WidgetAttribute.WA_ForceDisabled))
        for index, button in enumerate(self.buttons):
            button.setChecked(index == self.combo.currentIndex())
            button.setEnabled(self.combo.model().item(index).isEnabled())

    def set_active_selection(self, active, active_index=None):
        """Visually mark the selection that is actually running."""
        active = bool(active)
        target = self.combo.currentIndex() if active_index is None else active_index
        for index, button in enumerate(self.buttons):
            desired = bool(active and index == target)
            if button.property('activeSelection') is not desired:
                button.setProperty('activeSelection', desired)
                button.style().unpolish(button)
                button.style().polish(button)


class RosConsolePanel(QWidget):
    changed = Signal()

    def __init__(self, page, parent=None):
        super().__init__(parent)
        self.page = page
        self.bridge = RosConsoleBridge(page.robot_id, self)
        self.bridge.line.connect(self.on_bridge_line)
        self.bridge.received.connect(self.on_backend_event)
        self.bridge.changed.connect(self.refresh)
        self.settings = {}
        self.fields = []
        self.runtime = None
        self.pending = None
        self.runtime_target = None
        self.snapshot_at = 0.
        self._running_launch_values = None
        self._was_running_control = False
        self.connection_error = ''
        self.ros_setup = '/opt/ros/humble/setup.bash'
        self.workspace_setup = to_workspace_relative_path(str(workspace_setup_path()))
        self.namespace = ''
        self.domain = ''
        self._config_key = page.right_channel + ':' + page.left_channel
        stored = getattr(page.config_manager, 'config', {}).get('ros_consoles', {}).get(self._config_key, {})
        for key in ('ros_setup', 'workspace_setup', 'namespace', 'domain'):
            if key in stored:
                setattr(self, key, stored[key])
        if self.workspace_setup and not resolve_workspace_path(self.workspace_setup).is_file():
            self.workspace_setup = to_workspace_relative_path(str(workspace_setup_path()))
        else:
            self.workspace_setup = to_workspace_relative_path(self.workspace_setup)
        self.settings.update(stored.get('settings', {}))
        if self.settings.get('description_package') == 'openarmx_description':
            self.settings['description_package'] = 'openarmx_integrated_description'
        if self.settings.get('execution') == 'cartesian':
            self.settings['execution'] = 'forward'
        self.widgets = {}
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        header_row = QHBoxLayout()
        header_row.setContentsMargins(0, 0, 0, 0)
        header_row.setSpacing(12)
        title = QLabel('ROS 控制栈')
        title.setObjectName('pageTitle')
        header_row.addWidget(title)
        header_row.addStretch(1)
        self.ui_tier = QComboBox()
        self.ui_tier.addItem('初级模式', 'basic')
        self.ui_tier.addItem('高级模式', 'advanced')
        self.ui_tier_choices = LinkedChoices(
            self.ui_tier,
            tooltips=(
                '初级模式：仅选择运行环境与控制模式（默认双臂 · 四合一 · QP 求解 · 快速模式）',
                '高级模式：展开全部控制器功能、求解算法、响应速度与模块化高级配置',
            ),
        )
        self.ui_tier_choices.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)
        for btn in self.ui_tier_choices.buttons:
            btn.setMinimumWidth(86)
        header_row.addWidget(self.ui_tier_choices)
        layout.addLayout(header_row)
        top_widget = QWidget()
        top = QHBoxLayout(top_widget)
        top.setContentsMargins(0, 0, 0, 0)
        self.connect_button = QPushButton('连接 ROS 环境（只读）')
        self.connect_button.setToolTip('自动连接 ROS 后台以发现控制栈、控制器和参数服务；连接本身不启动控制栈或发送运动指令。')
        self.connect_button.clicked.connect(self.connect_ros)
        self.environment_button = QPushButton('⚙ ROS 环境')
        self.environment_button.clicked.connect(self.environment_dialog)
        top.addWidget(self.connect_button)
        top.addWidget(self.environment_button)
        top.addStretch()
        # ROS discovery is started automatically. Keep these controls as
        # hidden compatibility hooks for older callers, but remove them from
        # the user-facing control-stack workflow.
        self.top_environment_controls = top_widget
        top_widget.hide()
        layout.addWidget(top_widget)
        self.state_label = QLabel('ROS 未连接')
        self.state_label.setObjectName('stateCard')
        self.state_label.setWordWrap(True)
        self.state_label.setMinimumHeight(42)
        self.state_label.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Minimum)
        layout.addWidget(self.state_label)
        self.tabs = QTabWidget()
        layout.addWidget(self.tabs, 1)
        startup = QWidget()
        startlayout = QVBoxLayout(startup)
        startlayout.setContentsMargins(10, 12, 10, 12)
        startlayout.setSpacing(12)
        self.device = QComboBox()
        self.device.addItem('仿真 (Fake)', True)
        self.device.addItem('真机 (CAN)', False)
        self.arm = QComboBox()
        for key, label in [('both', '双臂'), ('left', '左臂'), ('right', '右臂')]:
            self.arm.addItem(label, key)
        self.mode = QComboBox()
        self.mode.addItem('MIT', 'mit')
        self.mode.addItem('CSP', 'csp')
        self.mode.addItem('速度 (Speed)', 'speed')
        self.execution = QComboBox()
        self.execution.addItem('四合一', 'unified')
        self.execution.addItem('轨迹控制', 'trajectory')
        self.execution.addItem('关节实时', 'forward')
        self.execution.addItem('笛卡尔实时', 'cartesian_rt')
        self.cartesian_solver = QComboBox()
        self.cartesian_solver.addItem('QP', 'qp')
        self.cartesian_solver.addItem('DLS', 'dls')
        self.cartesian_solver.addItem('FD', 'fd')
        self.cartesian_response_mode = QComboBox()
        self.cartesian_response_mode.addItem('精准模式', 'precision')
        self.cartesian_response_mode.addItem('快速模式', 'fast')
        self.cartesian_response_mode.setCurrentIndex(1)
        self.cartesian_nonconverged_policy = QComboBox()
        self.cartesian_nonconverged_policy.addItem('尽力而为 (best_effort · 默认)', 'best_effort')
        self.cartesian_nonconverged_policy.addItem('保留最后 (hold_last)', 'hold_last')
        self.cartesian_nonconverged_policy.addItem('严格执行 (strict)', 'strict')
        self.cartesian_nonconverged_policy.setToolTip(
            '对 DLS、QP、FD 均生效：best_effort 接受有限近似解；hold_last 拒绝当前超限/未收敛解并保留上一次目标；strict 未收敛或触限耦合时立即停止并保持当前位置。'
        )
        self.ctc_validation_mode = QComboBox()
        self.ctc_validation_mode.addItem('严格校验 (strict · 默认)', 'strict')
        self.ctc_validation_mode.addItem('尽量执行 (best_effort)', 'best_effort')
        self.ctc_validation_mode.setToolTip(
            'CTC 笛卡尔轨迹预检策略：strict 在整段轨迹任一航点超限或奇异时拒收整段；best_effort 尽量执行前置可达段，在不可达点停止并报错。'
        )
        self.ik_backend = QComboBox()
        self.ik_backend.addItem('RT 笛卡尔映射(零外部IK)', 'vr_cartesian_rt_mapper')

        def _make_field_block(label_text, widget):
            box = QWidget()
            box.setMinimumWidth(0)
            box.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
            v = QVBoxLayout(box)
            v.setContentsMargins(0, 0, 0, 0)
            v.setSpacing(5)
            lbl = QLabel(label_text)
            lbl.setObjectName('compactFieldLabel')
            v.addWidget(lbl)
            v.addWidget(widget)
            return box, lbl

        options = QFrame()
        options.setObjectName('rosOptionsCard')
        self.options_card = options
        form = CompactGridLayout(options)
        form.setContentsMargins(16, 14, 16, 14)
        form.setHorizontalSpacing(16)
        form.setVerticalSpacing(12)

        self.device_choices = LinkedChoices(self.device, tooltips=('无实体硬件，安全仿真调试', f'连接真实 CAN 接口（右臂 {self.page.right_channel} / 左臂 {self.page.left_channel}）'))
        self.arm_choices = LinkedChoices(self.arm)
        self.mode_choices = LinkedChoices(self.mode, tooltips=('MIT 力控 / 柔顺阻抗模式', 'CSP 同步位置 / 高刚度模式', '速度环实时控制模式（支持四合一、关节实时、笛卡尔实时）'))
        self.execution_choices = LinkedChoices(
            self.execution,
            tooltips=(
                '四合一（Unified）：关节实时 + 轨迹(MoveIt) + 250Hz 笛卡尔实时 + 内置 CTC 笛卡尔轨迹自动切换',
                '轨迹控制（Trajectory）：关节轨迹(MoveIt) + 就绪后自动联动拉起 CTC 笛卡尔轨迹服务',
                '关节实时（Forward）：高频关节位置 / 速度 / MIT 实时流控制',
                '笛卡尔实时（Cartesian RT）：250 Hz 末端 Pose / Twist / Wrench 实时控制',
            ),
        )
        self.cartesian_solver_choices = LinkedChoices(
            self.cartesian_solver,
            tooltips=('QP · 二次规划（默认推荐）', 'DLS · 阻尼最小二乘', 'FD · 前向动力学 / 导纳'),
        )
        self.cartesian_response_choices = LinkedChoices(
            self.cartesian_response_mode,
            tooltips=('精准模式（默认）：更平稳抑抖，适合精细定位与常规作业', '快速模式：更低延迟与更高跟随速度，适合敏捷遥操作'),
        )
        self.ik_backend_choices = LinkedChoices(self.ik_backend)
        self.ik_backend_choices.setVisible(False)
        self.linked_choices = [
            self.device_choices,
            self.arm_choices,
            self.mode_choices,
            self.execution_choices,
            self.cartesian_solver_choices,
            self.cartesian_response_choices,
            self.ik_backend_choices,
            self.ui_tier_choices,
        ]

        self._block_env, self._lbl_env = _make_field_block('运行环境', self.device_choices)
        self._block_arm, self._lbl_arm = _make_field_block('启用手臂', self.arm_choices)
        self._block_mode, self._lbl_mode = _make_field_block('控制模式', self.mode_choices)
        self._block_exec, self._lbl_exec = _make_field_block('控制器功能', self.execution_choices)
        self._block_solver, self._lbl_solver = _make_field_block('笛卡尔求解算法', self.cartesian_solver_choices)
        self._block_speed, self._lbl_speed = _make_field_block('默认响应速度', self.cartesian_response_choices)
        self._block_solver.setVisible(False)
        self._block_speed.setVisible(False)
        self._launch_layout_mode = None

        self.exec_hint_label = QLabel()
        self.exec_hint_label.setObjectName('deviceMuted')
        self.exec_hint_label.setWordWrap(True)

        self.start_form = form
        self.rnea = SwitchCheckBox('内部 RNEA 重力补偿')
        self.rnea.setChecked(self.settings.get('enable_forward_effort', True))
        self.rnea.setToolTip('仅用于 MIT 手臂的内部模型扭矩前馈；适用于四合一 / 轨迹 / 关节实时 / 笛卡尔实时。')
        self.launch_rviz = SwitchCheckBox('启动 RViz2')
        self.launch_rviz.setChecked(bool(self.settings.get('launch_rviz', True)))
        self.launch_rviz.setToolTip('启动控制栈时同时打开 RViz2。')
        self.switch_row = QWidget()
        self._switch_grid = QGridLayout(self.switch_row)
        self._switch_grid.setContentsMargins(0, 2, 0, 0)
        self._switch_grid.setHorizontalSpacing(16)
        self._switch_grid.setVerticalSpacing(6)
        self._switch_grid.addWidget(self.launch_rviz, 0, 0)
        self._switch_grid.addWidget(self.rnea, 0, 1)
        self._switch_grid.setColumnStretch(2, 1)
        self.rnea.toggled.connect(self.selection_changed)
        startlayout.addWidget(options)
        # Put the primary action directly below the compact launch options.
        self.action_bar_widget = QWidget()
        actions = QHBoxLayout(self.action_bar_widget)
        actions.setContentsMargins(0, 0, 0, 0)
        actions.setSpacing(10)
        self.start_button = QPushButton('启动控制栈')
        self.start_button.setObjectName('primaryButton')
        self.start_button.setMinimumHeight(40)
        self.stop_button = self.start_button
        self.gear = QPushButton('⚙ 关联参数')
        self.gear.setMinimumHeight(40)
        self.command_button = QPushButton('查看启动配置')
        actions.addWidget(self.start_button, 1)
        actions.addWidget(self.gear, 0)
        startlayout.addWidget(self.action_bar_widget)

        # Collapsible advanced section: Cartesian/CTC policies, per-side end-effector,
        # heterogeneous mode, 250 Hz bus divider, solo gripper bench test, and mount slot.
        self.modular_card = QFrame()
        self.modular_card.setObjectName('rosOptionsCard')
        mod_outer = QVBoxLayout(self.modular_card)
        mod_outer.setContentsMargins(10, 6, 10, 10)
        mod_outer.setSpacing(8)
        self.modular_toggle = QToolButton()
        self.modular_toggle.setText('高级设置（策略、末端配置与 250Hz 分频）')
        self.modular_toggle.setCheckable(True)
        self.modular_toggle.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        self.modular_toggle.setArrowType(Qt.ArrowType.RightArrow)
        self.modular_toggle.setObjectName('sectionToggle')
        self.modular_toggle.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        mod_outer.addWidget(self.modular_toggle)

        self.modular_body = QWidget()
        mod_vbox = QVBoxLayout(self.modular_body)
        mod_vbox.setContentsMargins(4, 4, 4, 0)
        mod_vbox.setSpacing(10)

        # Policy row (CTC validation + Cartesian non-converged policy)
        self._policy_grid = QGridLayout()
        self._policy_grid.setContentsMargins(0, 0, 0, 0)
        self._policy_grid.setHorizontalSpacing(12)
        self._policy_grid.setVerticalSpacing(8)
        self._block_ctc_val, self._lbl_ctc_val = _make_field_block('CTC 轨迹校验模式', self.ctc_validation_mode)
        self._block_nonconv, self._lbl_nonconv = _make_field_block('笛卡尔未收敛策略', self.cartesian_nonconverged_policy)
        self._policy_grid.addWidget(self._block_ctc_val, 0, 0)
        self._policy_grid.addWidget(self._block_nonconv, 0, 1)
        self._policy_grid.setColumnStretch(0, 1)
        self._policy_grid.setColumnStretch(1, 1)
        mod_vbox.addLayout(self._policy_grid)

        mod_cfg = normalize_modular_config(self.settings.get('modular_config'))
        self.mod_topology = QComboBox()
        self.mod_topology.addItem('常规控制栈 · 跟随上方启用手臂 (openarmx.control_v2.launch.py)', 'control_v2')
        self.mod_topology.addItem('仅单左夹爪台架调试 · 不启手臂 (left_gripper.launch.py)', 'solo_left_gripper')
        self.mod_topology.addItem('仅单右夹爪台架调试 · 不启手臂 (right_gripper.launch.py)', 'solo_right_gripper')
        self.mod_topology.setCurrentIndex(max(0, self.mod_topology.findData(mod_cfg['topology'])))

        self.mod_left_mode = QComboBox()
        self.mod_right_mode = QComboBox()
        for combo, key in ((self.mod_left_mode, 'left_control_mode'), (self.mod_right_mode, 'right_control_mode')):
            combo.addItem('跟随全局模式', '')
            for m in ('mit', 'csp', 'speed'):
                combo.addItem(m.upper(), m)
            combo.setCurrentIndex(max(0, combo.findData(mod_cfg[key])))

        self.mod_left_ee = QComboBox()
        self.mod_right_ee = QComboBox()
        for combo, key in ((self.mod_left_ee, 'left_ee_type'), (self.mod_right_ee, 'right_ee_type')):
            combo.addItem('8 号原装夹爪 (openarmx_hand)', 'openarmx_hand')
            combo.addItem('无内置夹爪 · 裸法兰 (none)', 'none')
            mapped_ee = 'openarmx_hand' if mod_cfg[key] == 'openarmx_hand' else 'none'
            combo.setCurrentIndex(max(0, combo.findData(mapped_ee)))
            combo.setToolTip(
                '选择 8 号原装夹爪启用内置 GripperHardware (J8)；'
                '选择无内置夹爪则 J1–J7 独占 250 Hz。'
            )

        self.mod_left_gripper_mode = QComboBox()
        self.mod_right_gripper_mode = QComboBox()
        for combo, key in ((self.mod_left_gripper_mode, 'left_gripper_control_mode'),
                           (self.mod_right_gripper_mode, 'right_gripper_control_mode')):
            combo.addItem('MIT（默认）', 'mit')
            combo.addItem('CSP', 'csp')
            combo.setCurrentIndex(max(0, combo.findData(mod_cfg[key])))
            combo.setToolTip('J8 夹爪驱动模式，默认严格保持 MIT。')

        self.mod_left_transport = QComboBox()
        self.mod_right_transport = QComboBox()
        for combo, key in ((self.mod_left_transport, 'left_gripper_transport'),
                           (self.mod_right_transport, 'right_gripper_transport')):
            combo.addItem('同臂 CAN 时分 (shared_can)', 'shared_can')
            combo.addItem('独立 CAN (standalone_can)', 'standalone_can')
            combo.setCurrentIndex(max(0, combo.findData(mod_cfg[key])))

        self.mod_left_gripper_can = QLineEdit(mod_cfg['left_gripper_can_interface'])
        self.mod_left_gripper_can.setPlaceholderText(f'同左臂 ({self.page.left_channel})')
        self.mod_left_gripper_can.setToolTip('仅在左侧选择 standalone_can 或单左夹爪台架时生效；留空则沿用左臂 CAN 接口。')
        self.mod_right_gripper_can = QLineEdit(mod_cfg['right_gripper_can_interface'])
        self.mod_right_gripper_can.setPlaceholderText(f'同右臂 ({self.page.right_channel})')
        self.mod_right_gripper_can.setToolTip('仅在右侧选择 standalone_can 或单右夹爪台架时生效；留空则沿用右臂 CAN 接口。')

        self.mod_left_divider = QSpinBox()
        self.mod_right_divider = QSpinBox()
        for spin, key in ((self.mod_left_divider, 'left_gripper_bus_divider'),
                          (self.mod_right_divider, 'right_gripper_bus_divider')):
            spin.setRange(1, 50)
            spin.setPrefix('1/')
            spin.setValue(int(mod_cfg[key]))
            spin.setToolTip('第 2 层末端在 250 Hz 主拍上的分频比（默认 1/5 = 50 Hz）。')

        self.mod_lower_body_slot = QComboBox()
        self.mod_lower_body_slot.addItem('固定底座 / 标准双臂躯干 (openarmx_body)', 'none')
        self.mod_lower_body_slot.addItem('预留双足下肢法兰 pelvis_upper_mount (humanoid_stub)', 'humanoid_stub')
        self.mod_lower_body_slot.setCurrentIndex(max(0, self.mod_lower_body_slot.findData(mod_cfg['lower_body_slot'])))

        topo_block, self.mod_topo_label = _make_field_block('调试场景', self.mod_topology)
        mod_vbox.addWidget(topo_block)

        def _make_side_card(title_text, mode_cb, ee_cb, gmode_cb, trans_cb, div_spin):
            card = QFrame()
            card.setObjectName('hostCanItem')
            card.setMinimumWidth(0)
            card.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
            fl = QFormLayout(card)
            fl.setContentsMargins(12, 10, 12, 10)
            fl.setHorizontalSpacing(10)
            fl.setVerticalSpacing(7)
            fl.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow)
            hdr = QLabel(f'<b>{title_text}</b>')
            fl.addRow(hdr)
            fl.addRow('单臂模式', mode_cb)
            fl.addRow('末端执行器', ee_cb)
            fl.addRow('夹爪模式', gmode_cb)
            bus_row = QWidget()
            bl = QHBoxLayout(bus_row)
            bl.setContentsMargins(0, 0, 0, 0)
            bl.setSpacing(6)
            bl.addWidget(trans_cb, 1)
            bl.addWidget(div_spin, 0)
            fl.addRow('总线与分频', bus_row)
            return card

        self._mod_left_card = _make_side_card(
            '左侧 (Left)', self.mod_left_mode, self.mod_left_ee,
            self.mod_left_gripper_mode, self.mod_left_transport, self.mod_left_divider,
        )
        self._mod_right_card = _make_side_card(
            '右侧 (Right)', self.mod_right_mode, self.mod_right_ee,
            self.mod_right_gripper_mode, self.mod_right_transport, self.mod_right_divider,
        )
        self._mod_sides_grid = QGridLayout()
        self._mod_sides_grid.setContentsMargins(0, 0, 0, 0)
        self._mod_sides_grid.setHorizontalSpacing(10)
        self._mod_sides_grid.setVerticalSpacing(10)
        self._mod_sides_grid.addWidget(self._mod_left_card, 0, 0)
        self._mod_sides_grid.addWidget(self._mod_right_card, 0, 1)
        self._mod_sides_grid.setColumnStretch(0, 1)
        self._mod_sides_grid.setColumnStretch(1, 1)
        mod_vbox.addLayout(self._mod_sides_grid)

        self.mod_standalone_can_label = QLabel('独立末端 CAN')
        self.mod_standalone_can_label.setObjectName('compactFieldLabel')
        self.mod_left_can_prefix = QLabel('左夹爪:')
        self.mod_right_can_prefix = QLabel('右夹爪:')
        self.mod_standalone_can_row = QWidget()
        can_row_layout = QHBoxLayout(self.mod_standalone_can_row)
        can_row_layout.setContentsMargins(0, 0, 0, 0)
        can_row_layout.setSpacing(8)
        can_row_layout.addWidget(self.mod_left_can_prefix)
        can_row_layout.addWidget(self.mod_left_gripper_can, 1)
        can_row_layout.addWidget(self.mod_right_can_prefix)
        can_row_layout.addWidget(self.mod_right_gripper_can, 1)
        mod_vbox.addWidget(self.mod_standalone_can_label)
        mod_vbox.addWidget(self.mod_standalone_can_row)
        self.mod_standalone_can_label.setVisible(False)
        self.mod_standalone_can_row.setVisible(False)

        lower_block, self.mod_lower_label = _make_field_block('双足下肢对接槽位', self.mod_lower_body_slot)
        mod_vbox.addWidget(lower_block)

        self.mod_summary_label = QLabel()
        self.mod_summary_label.setWordWrap(True)
        self.mod_summary_label.setObjectName('commandInterfaceHelp')
        mod_vbox.addWidget(self.mod_summary_label)

        mod_outer.addWidget(self.modular_body)
        self.modular_body.hide()
        startlayout.addWidget(self.modular_card)

        self._modular_controls = (
            self.mod_topology,
            self.mod_left_mode, self.mod_right_mode,
            self.mod_left_ee, self.mod_right_ee,
            self.mod_left_gripper_mode, self.mod_right_gripper_mode,
            self.mod_left_transport, self.mod_right_transport,
            self.mod_left_divider, self.mod_right_divider,
            self.mod_lower_body_slot,
        )
        self._modular_can_controls = (
            self.mod_left_gripper_can, self.mod_right_gripper_can,
        )
        self.modular_toggle.toggled.connect(self._set_modular_expanded)
        for ctrl in self._modular_controls:
            if isinstance(ctrl, QComboBox):
                ctrl.currentIndexChanged.connect(self._on_modular_changed)
            elif isinstance(ctrl, QSpinBox):
                ctrl.valueChanged.connect(self._on_modular_changed)
        for edit in self._modular_can_controls:
            edit.textChanged.connect(self._on_modular_changed)
        self.command_help_toggle = QToolButton()
        self.command_help_toggle.setText('启动命令与接口说明')
        self.command_help_toggle.setCheckable(True)
        self.command_help_toggle.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        self.command_help_toggle.setArrowType(Qt.ArrowType.RightArrow)
        self.command_help_toggle.setObjectName('sectionToggle')
        self.command_help_card = QFrame()
        self.command_help_card.setObjectName('rosOptionsCard')
        help_layout = QVBoxLayout(self.command_help_card)
        help_layout.setContentsMargins(8, 5, 8, 10)
        help_layout.setSpacing(6)
        self.command_help_toggle.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        help_layout.addWidget(self.command_help_toggle)
        self.command_help_body = QWidget()
        body_layout = QVBoxLayout(self.command_help_body)
        body_layout.setContentsMargins(4, 2, 4, 0)
        body_layout.setSpacing(8)
        self.command_title = QLabel('启动命令（可复制）')
        self.command_title.setObjectName('cardTitle')
        body_layout.addWidget(self.command_title)
        command_row = QHBoxLayout()
        self.generated_command = QLineEdit()
        self.generated_command.setReadOnly(True)
        self.generated_command.setToolTip('根据当前启动选项生成，可复制到终端执行。')
        self.copy_command_button = QPushButton('复制命令')
        self.copy_command_button.clicked.connect(self.copy_generated_command)
        command_row.addWidget(self.generated_command, 1)
        command_row.addWidget(self.copy_command_button)
        body_layout.addLayout(command_row)
        self.command_interface_help = QLabel()
        self.command_interface_help.setWordWrap(True)
        self.command_interface_help.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.command_interface_help.setObjectName('commandInterfaceHelp')
        self.interface_title = QLabel('命令接收接口与数据说明')
        self.interface_title.setObjectName('cardTitle')
        body_layout.addWidget(self.interface_title)
        body_layout.addWidget(self.command_interface_help)
        help_layout.addWidget(self.command_help_body)
        self.command_help_body.hide()
        startlayout.addWidget(self.command_help_card)
        self.command_help_toggle.toggled.connect(self.set_command_help_expanded)
        self.backend_label = QLabel()
        self.backend_label.setWordWrap(True)
        self.backend_label.setVisible(False)
        startlayout.addWidget(self.backend_label)
        # Keep preview/import/export methods for compatibility, but remove
        # their secondary controls from the streamlined launch page.
        self.command_button.setVisible(False)
        self.preview_card = QFrame()
        self.preview_card.setObjectName('rosOptionsCard')
        preview_layout = QVBoxLayout(self.preview_card)
        preview_title = QLabel('下次启动配置 · 随上方选择联动更新')
        preview_title.setObjectName('cardTitle')
        preview_layout.addWidget(preview_title)
        self.preview_summary = QLabel()
        self.preview_summary.setWordWrap(True)
        preview_layout.addWidget(self.preview_summary)
        self.raw_toggle = QToolButton()
        self.raw_toggle.setText('查看 launch 参数文本（只读）')
        self.raw_toggle.setCheckable(True)
        preview_layout.addWidget(self.raw_toggle)
        self.preview_source = QPlainTextEdit()
        self.preview_source.setReadOnly(True)
        self.preview_source.setMinimumHeight(150)
        self.preview_source.setMaximumHeight(220)
        self.preview_source.hide()
        self.raw_toggle.toggled.connect(self.preview_source.setVisible)
        preview_layout.addWidget(self.preview_source)
        startlayout.addWidget(self.preview_card)
        self.preview_card.hide()
        self.actual_label = QLabel('实际状态：未知；选择框仅表示下次启动配置。')
        self.actual_label.setWordWrap(True)
        self.actual_label.setVisible(False)
        startlayout.addWidget(self.actual_label)
        startlayout.addStretch()
        self._startup_scroll = scroll(startup)
        self._startup_scroll.viewport().installEventFilter(self)
        self.tabs.addTab(self._startup_scroll, '启动配置')
        self._reflow_launch_layout(860)
        # Startup is the only visible control-stack page; retain the tabbed
        # container for compatibility but remove its redundant tab strip.
        self.tabs.tabBar().setVisible(False)
        live = QWidget()
        self.live_layout = QVBoxLayout(live)
        self.live_layout.setContentsMargins(10, 12, 10, 12)
        self.live_layout.setSpacing(10)
        bar = QHBoxLayout()
        self.target = QComboBox()
        self.target.setEditable(False)
        self.target.setPlaceholderText('未连接 ROS，连接后自动发现控制器')
        self.target.setToolTip('选择要读取或修改参数的手臂控制器；此处不是自由输入框。')
        self.target.currentIndexChanged.connect(self.target_changed)
        self.read_button = QPushButton('读取实际参数')
        self.apply_button = QPushButton('应用修改并读回')
        self.export_runtime_button = QPushButton('导出实际参数')
        self.export_runtime_button.clicked.connect(self.export_runtime)
        self.read_button.clicked.connect(self.read_runtime)
        self.apply_button.clicked.connect(self.apply_runtime)
        bar.addWidget(QLabel('目标控制器'))
        bar.addWidget(self.target, 1)
        self.live_layout.addLayout(bar)
        buttons = QHBoxLayout()
        buttons.addWidget(self.read_button)
        buttons.addWidget(self.apply_button)
        buttons.addWidget(self.export_runtime_button)
        buttons.addStretch()
        self.live_layout.addLayout(buttons)
        self.runtime_empty = QLabel()
        self.runtime_empty.setObjectName('stateCard')
        self.runtime_empty.setWordWrap(True)
        self.live_layout.addWidget(self.runtime_empty)
        hint = QLabel('逐臂读取和提交，只修改当前选中控制器。黄色为未应用修改；缺失参数不可写。\nCSP/JTC不支持 FPC 热写；MIT full 自带增益可覆盖控制器默认值；ROS 参数不会写入电机 Flash。')
        hint.setWordWrap(True)
        self.live_layout.addWidget(hint)
        self.live_context_label = QLabel('尚未读取实际控制器模式和速度控制律。')
        self.live_context_label.setWordWrap(True)
        self.live_layout.addWidget(self.live_context_label)
        self.live_layout.addStretch(1)
        # Runtime parameter controls are retained for programmatic acceptance
        # paths, but hidden from this launch-focused page.
        live.setParent(self)
        live.setVisible(False)
        for combo, key in ((self.ui_tier, 'ros_ui_tier'),
                           (self.device, 'use_fake_hardware'), (self.arm, 'arm_selection'),
                           (self.mode, 'control_mode'), (self.execution, 'execution'),
                           (self.cartesian_solver, 'cartesian_solver'),
                           (self.cartesian_response_mode, 'cartesian_response_mode'),
                           (self.cartesian_nonconverged_policy, 'cartesian_nonconverged_policy'),
                           (self.ctc_validation_mode, 'ctc_validation_mode'),
                           (self.ik_backend, 'ik_backend')):
            if key in self.settings:
                index = combo.findData(self.settings[key])
                if index >= 0:
                    combo.setCurrentIndex(index)
        for choices in self.linked_choices:
            choices.sync()
        for combo in (self.ui_tier, self.mode, self.execution, self.cartesian_solver, self.cartesian_response_mode,
                      self.cartesian_nonconverged_policy, self.ctc_validation_mode,
                      self.device, self.arm, self.ik_backend):
            combo.currentIndexChanged.connect(self.selection_changed)
        self.mode_choices.group.idClicked.connect(self._on_global_mode_clicked)
        self.launch_rviz.toggled.connect(self.selection_changed)
        self.start_button.clicked.connect(self.toggle_control)
        self.command_help_toggle.toggled.connect(self.update_command_help)
        self.gear.clicked.connect(self.configure)
        self.command_button.clicked.connect(self.show_command)
        self.timer = QTimer(self)
        self.timer.setInterval(1000)
        self.timer.timeout.connect(self._on_poll_timer)
        self.timer.start()
        self.moveit_widget = self.make_moveit()
        apply_pointing_hand_cursors(self)
        apply_pointing_hand_cursors(self.moveit_widget)
        self.selection_changed()
        self.refresh()
        # Wait until the owning robot page has finished constructing its UI.
        # A parented timer can be cancelled when that page is closed.
        self.auto_connect_timer = QTimer(self)
        self.auto_connect_timer.setSingleShot(True)
        self.auto_connect_timer.timeout.connect(self.auto_connect_ros)
        self.auto_connect_timer.start(0)

    def eventFilter(self, watched, event):
        if (hasattr(self, '_startup_scroll') and watched is self._startup_scroll.viewport()
                and event.type() == QEvent.Type.Resize):
            self._reflow_launch_layout(event.size().width())
        return super().eventFilter(watched, event)

    def _is_basic_tier(self) -> bool:
        return hasattr(self, 'ui_tier') and (self.ui_tier.currentData() or 'basic') == 'basic'

    def _reflow_launch_layout(self, width: int):
        """Adapt control-stack launch grid between wide 2-column and narrow vertical layout."""
        if not hasattr(self, 'start_form'):
            return
        if width >= 820:
            mode = 'wide'
        elif width >= 700:
            mode = 'medium'
        else:
            mode = 'narrow'
        is_basic = self._is_basic_tier()
        layout_key = (mode, is_basic)
        if self._launch_layout_mode == layout_key:
            return
        self._launch_layout_mode = layout_key
        grid = self.start_form
        while grid.count():
            grid.takeAt(0)

        if is_basic:
            if mode in ('wide', 'medium'):
                grid.addWidget(self._block_env, 0, 0)
                grid.addWidget(self._block_mode, 0, 1)
                grid.addWidget(self.exec_hint_label, 1, 0, 1, 2)
                grid.addWidget(self.switch_row, 2, 0, 1, 2)
                grid.setColumnStretch(0, 2)
                grid.setColumnStretch(1, 3)
            else:
                grid.addWidget(self._block_env, 0, 0, 1, 2)
                grid.addWidget(self._block_mode, 1, 0, 1, 2)
                grid.addWidget(self.exec_hint_label, 2, 0, 1, 2)
                grid.addWidget(self.switch_row, 3, 0, 1, 2)
                grid.setColumnStretch(0, 1)
                grid.setColumnStretch(1, 0)
        elif mode == 'wide':
            # Wide: 2 columns — Env|Arm, Mode|Exec(1x4), Solver|Speed
            self.execution_choices.set_max_columns(4)
            grid.addWidget(self._block_env, 0, 0)
            grid.addWidget(self._block_arm, 0, 1)
            grid.addWidget(self._block_mode, 1, 0)
            grid.addWidget(self._block_exec, 1, 1)
            grid.addWidget(self._block_solver, 2, 0)
            grid.addWidget(self._block_speed, 2, 1)
            grid.addWidget(self.exec_hint_label, 3, 0, 1, 2)
            grid.addWidget(self.switch_row, 4, 0, 1, 2)
            grid.setColumnStretch(0, 1)
            grid.setColumnStretch(1, 1)
        elif mode == 'medium':
            # Medium: Env|Arm on 1 row, Mode + Exec full-width, Solver|Speed on 1 row
            self.execution_choices.set_max_columns(4)
            grid.addWidget(self._block_env, 0, 0)
            grid.addWidget(self._block_arm, 0, 1)
            grid.addWidget(self._block_mode, 1, 0, 1, 2)
            grid.addWidget(self._block_exec, 2, 0, 1, 2)
            grid.addWidget(self._block_solver, 3, 0)
            grid.addWidget(self._block_speed, 3, 1)
            grid.addWidget(self.exec_hint_label, 4, 0, 1, 2)
            grid.addWidget(self.switch_row, 5, 0, 1, 2)
            grid.setColumnStretch(0, 1)
            grid.setColumnStretch(1, 1)
        else:
            # Narrow: strict 1-column vertical order (Env -> Mode -> Arm -> Exec(2x2) -> Solver -> Speed)
            self.execution_choices.set_max_columns(2 if width < 520 else 4)
            grid.addWidget(self._block_env, 0, 0, 1, 2)
            grid.addWidget(self._block_mode, 1, 0, 1, 2)
            grid.addWidget(self._block_arm, 2, 0, 1, 2)
            grid.addWidget(self._block_exec, 3, 0, 1, 2)
            grid.addWidget(self._block_solver, 4, 0, 1, 2)
            grid.addWidget(self._block_speed, 5, 0, 1, 2)
            grid.addWidget(self.exec_hint_label, 6, 0, 1, 2)
            grid.addWidget(self.switch_row, 7, 0, 1, 2)
            grid.setColumnStretch(0, 1)
            grid.setColumnStretch(1, 0)

        # Reflow switches row for very narrow widths
        while self._switch_grid.count():
            self._switch_grid.takeAt(0)
        if width < 460:
            self._switch_grid.addWidget(self.launch_rviz, 0, 0)
            self._switch_grid.addWidget(self.rnea, 1, 0)
            self._switch_grid.setColumnStretch(0, 1)
            self._switch_grid.setColumnStretch(1, 0)
            self._switch_grid.setColumnStretch(2, 0)
        else:
            self._switch_grid.addWidget(self.launch_rviz, 0, 0)
            self._switch_grid.addWidget(self.rnea, 0, 1)
            self._switch_grid.setColumnStretch(0, 0)
            self._switch_grid.setColumnStretch(1, 0)
            self._switch_grid.setColumnStretch(2, 1)

        # Reflow collapsible advanced drawer (policy row & left/right modular cards)
        adv_two_col = width >= 660
        while self._policy_grid.count():
            self._policy_grid.takeAt(0)
        if adv_two_col:
            self._policy_grid.addWidget(self._block_ctc_val, 0, 0)
            self._policy_grid.addWidget(self._block_nonconv, 0, 1)
            self._policy_grid.setColumnStretch(0, 1)
            self._policy_grid.setColumnStretch(1, 1)
        else:
            self._policy_grid.addWidget(self._block_ctc_val, 0, 0)
            self._policy_grid.addWidget(self._block_nonconv, 1, 0)
            self._policy_grid.setColumnStretch(0, 1)
            self._policy_grid.setColumnStretch(1, 0)

        while self._mod_sides_grid.count():
            self._mod_sides_grid.takeAt(0)
        if width >= 720:
            self._mod_sides_grid.addWidget(self._mod_left_card, 0, 0)
            self._mod_sides_grid.addWidget(self._mod_right_card, 0, 1)
            self._mod_sides_grid.setColumnStretch(0, 1)
            self._mod_sides_grid.setColumnStretch(1, 1)
        else:
            self._mod_sides_grid.addWidget(self._mod_left_card, 0, 0)
            self._mod_sides_grid.addWidget(self._mod_right_card, 1, 0)
            self._mod_sides_grid.setColumnStretch(0, 1)
            self._mod_sides_grid.setColumnStretch(1, 0)

        grid.invalidate()
        grid.activate()
        self.options_card.updateGeometry()
        if hasattr(self, '_startup_scroll') and self._startup_scroll.widget() is not None:
            self._startup_scroll.widget().updateGeometry()

    def make_moveit(self):
        widget = QWidget()
        outer = QVBoxLayout(widget)
        outer.setContentsMargins(0, 0, 0, 0)
        body = QWidget()
        layout = QVBoxLayout(body)
        layout.setContentsMargins(0, 0, 4, 0)
        layout.setSpacing(10)
        title = QLabel('MoveIt · 连接当前机器人已有轨迹栈')
        title.setObjectName('pageTitle')
        layout.addWidget(title)
        self.moveit_state = QLabel('等待当前命名空间的双臂轨迹控制器。')
        self.moveit_state.setObjectName('stateCard')
        self.moveit_state.setWordWrap(True)
        self.moveit_state.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Minimum)
        layout.addWidget(self.moveit_state)
        form = QFormLayout()
        form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow)
        self.moveit_values = {}
        for key, text, value, maximum in [
            ('max_velocity', '规划最大速度 (rad/s)', 1., 1.5),
            ('max_acceleration', '规划最大加速度 (rad/s²)', 1., 2.),
            ('allowed_start_tolerance', '起点容差 (°)', math.degrees(.02), 5.)]:
            editor = QDoubleSpinBox()
            editor.setDecimals(4)
            editor.setRange(.0001, maximum)
            editor.setValue(value)
            self.moveit_values[key] = editor
            form.addRow(text, editor)
        layout.addLayout(form)
        actions = QHBoxLayout()
        self.moveit_toggle = QPushButton('启动 MoveIt')
        # Keep the old attributes as aliases for external callers and tests;
        # only one stateful button is shown to users.
        self.moveit_start = self.moveit_toggle
        self.moveit_stop = self.moveit_toggle
        self.moveit_toggle.setObjectName('primaryButton')
        self.moveit_toggle.setMinimumHeight(38)
        self.moveit_toggle.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.moveit_toggle.clicked.connect(self.toggle_moveit)
        actions.addWidget(self.moveit_toggle, 1)
        layout.addLayout(actions)
        layout.addStretch()
        outer.addWidget(scroll(body))
        return widget

    def environment_dialog(self):
        if self.bridge.active:
            QMessageBox.information(self, '环境已连接', '环境和命名空间在本次连接期间锁定；请先停止自有进程并断开后台。')
            return
        dialog = QDialog(self)
        dialog.setWindowTitle('ROS 环境 · ' + self.page.robot_name)
        dialog.resize(620, 300)
        layout = QVBoxLayout(dialog)
        form = QFormLayout()
        editors = {}
        for key, label in [('ros_setup', 'ROS setup.bash'), ('workspace_setup', '工作区 setup.bash'),
                           ('namespace', '命名空间'), ('domain', 'ROS_DOMAIN_ID（空：继承）')]:
            editor = QLineEdit(getattr(self, key))
            form.addRow(label, editor)
            editors[key] = editor
        layout.addLayout(form)
        note = QLabel('多机器人使用独立配置；只改 namespace 不保证 TF 隔离。本轮禁止多 ROS 栈并发。')
        note.setWordWrap(True)
        layout.addWidget(note)
        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel)
        buttons.accepted.connect(dialog.accept)
        buttons.rejected.connect(dialog.reject)
        layout.addWidget(buttons)
        if dialog.exec() == QDialog.DialogCode.Accepted:
            for key, editor in editors.items():
                value = editor.text().strip()
                if key == 'workspace_setup' and value:
                    value = to_workspace_relative_path(value)
                setattr(self, key, value)
            self.save_preferences()
            self.refresh()

    def _resolved_workspace_setup(self):
        return str(resolve_workspace_path(self.workspace_setup)) if self.workspace_setup else ''

    def save_preferences(self):
        config = getattr(self.page.config_manager, 'config', None)
        if isinstance(config, dict):
            config.setdefault('ros_consoles', {})[self._config_key] = dict(
                settings=dict(self.settings, **dict(self.values(), enable_forward_effort=self.rnea.isChecked())),
                ros_setup=self.ros_setup,
                workspace_setup=to_workspace_relative_path(self.workspace_setup),
                namespace=self.namespace,
                domain=self.domain)
            self.page.config_manager.save_config()

    def on_bridge_line(self, message, level):
        self.page.log('[ROS] ' + message, level)
        if level == 'ERROR' and not self.bridge.ready:
            self.connection_error = message
            self.refresh()

    def auto_connect_ros(self):
        self.auto_connect_timer.stop()
        if self.bridge.active or self.bridge.ready or self.bridge.busy or any(self.bridge.running.values()):
            return
        self.connection_error = ''
        try:
            self.bridge.connect_ros(self.ros_setup, self._resolved_workspace_setup(), self.namespace, self.domain)
        except Exception as error:
            # Startup failures belong in the status card/log, not a modal dialog.
            self.connection_error = '自动连接失败：' + str(error)
            self.page.log('[ROS] ' + self.connection_error, 'ERROR')
        self.refresh()

    def connect_ros(self):
        self.auto_connect_timer.stop()
        try:
            if self.bridge.active:
                if not self.bridge.close_idle():
                    raise RuntimeError('先停止自有 ROS / MoveIt 进程，再断开环境。')
            else:
                self.connection_error = ''
                self.bridge.connect_ros(self.ros_setup, self._resolved_workspace_setup(), self.namespace, self.domain)
        except Exception as error:
            self.connection_error = str(error)
            self.warn(error)
        self.refresh()

    def selection_changed(self, *_):
        mode = self.mode.currentData()
        is_basic = self._is_basic_tier()
        self.settings['ros_ui_tier'] = 'basic' if is_basic else 'advanced'
        # Remember the MIT choice even while another mode forces effective RNEA off.
        self.settings['enable_forward_effort'] = self.rnea.isChecked()
        self.execution.model().item(1).setEnabled(mode != 'speed')
        if mode == 'speed' and self.execution.currentData() == 'trajectory':
            self.execution.setCurrentIndex(self.execution.findData('forward'))
        self.settings['use_fake_hardware'] = self.device.currentData()
        self.settings['arm_selection'] = self.arm.currentData()
        self.settings['control_mode'] = mode
        self.settings['execution'] = self.execution.currentData()
        self.settings['cartesian_solver'] = self.cartesian_solver.currentData() or 'qp'
        self.settings['cartesian_response_mode'] = self.cartesian_response_mode.currentData() or 'fast'
        self.settings['cartesian_nonconverged_policy'] = self.cartesian_nonconverged_policy.currentData() or 'best_effort'
        self.settings['ctc_validation_mode'] = self.ctc_validation_mode.currentData() or 'strict'
        self.settings['ik_backend'] = self.ik_backend.currentData()
        self.settings['launch_rviz'] = self.launch_rviz.isChecked()
        eff_values = self.values()
        exec_mode = eff_values['execution']
        is_unified = (exec_mode == 'unified')
        is_cart_rt = (exec_mode == 'cartesian_rt')
        uses_cart_solver = is_unified or is_cart_rt
        if hasattr(self, '_block_arm'):
            self._block_arm.setVisible(not is_basic)
            self._block_exec.setVisible(not is_basic)
        if hasattr(self, '_block_solver'):
            self._block_solver.setVisible((not is_basic) and uses_cart_solver)
            self._block_speed.setVisible((not is_basic) and uses_cart_solver)
        if hasattr(self, 'gear'):
            self.gear.setVisible(not is_basic)
        if hasattr(self, 'modular_card'):
            self.modular_card.setVisible(not is_basic)
        if hasattr(self, '_startup_scroll'):
            self._reflow_launch_layout(self._startup_scroll.viewport().width() or 860)
        if hasattr(self, 'exec_hint_label'):
            if is_basic:
                hint_txt = '初级模式默认配置：双臂 · 四合一 · QP 求解 · 快速模式（切换至「高级模式」可自定义全部参数）。'
            elif mode == 'speed':
                hint_txt = '速度模式支持四合一、关节实时与笛卡尔实时（不支持纯轨迹动作）。'
            elif is_unified:
                hint_txt = '四合一：已内置 CTC 笛卡尔轨迹与 4 通道自动无缝切换，无需额外手动启动。'
            elif exec_mode == 'trajectory':
                hint_txt = '轨迹控制：包含 MoveIt 关节轨迹，控制栈就绪后自动联动拉起 CTC 笛卡尔轨迹服务。'
            elif exec_mode == 'forward':
                hint_txt = '关节实时：高频关节位置 / 速度 / MIT 实时控制通道。'
            else:
                hint_txt = '笛卡尔实时：250 Hz 末端位姿 / 速度 / 导纳实时跟踪通道。'
            self.exec_hint_label.setText(hint_txt)
            if getattr(self.page, 'current_language', 'zh_CN') == 'en_US':
                translate_widget_tree(self.exec_hint_label, 'en_US', self.page.translations)
        solver_upper = str(eff_values['cartesian_solver']).upper()
        resp_label = '快速模式' if eff_values['cartesian_response_mode'] == 'fast' else '精准模式'
        policy_label = {'best_effort': '尽力而为', 'hold_last': '保留最后', 'strict': '严格执行'}.get(
            eff_values['cartesian_nonconverged_policy'], '尽力而为'
        )
        if is_unified:
            backend = f'原版四插件预加载 + C++ Mux 自动切换（笛卡尔核 {solver_upper} · {resp_label} · {policy_label}）'
        elif is_cart_rt:
            backend = f'OpenArmXCartesianController (250 Hz RT · 求解核 {solver_upper} · {resp_label} · {policy_label})'
        elif exec_mode == 'forward':
            backend = 'ForwardCommandController'
        elif mode == 'mit':
            backend = 'Forward + MIT Trajectory Adapter'
        else:
            backend = 'JointTrajectoryController（JTC）'
        self.ik_backend_choices.setVisible(False)
        self.start_form.setWidgetVisible(self.rnea, (not is_basic) and (mode == 'mit'))
        compensation = ('MIT 内部 RNEA：' + ('开启' if eff_values['enable_forward_effort'] else '关闭') +
                        '（下次启动；Unified / Forward / Trajectory / Cartesian RT 均适用）。' if mode == 'mit' else
                        mode.upper() + ' 只下发' + ('位置' if mode == 'csp' else '速度') +
                        '参考，不启用 MIT 内部 RNEA 扭矩补偿。')
        rt_hint = ('\n四通道常驻在线：关节实时 · 关节轨迹(MoveIt) · 笛卡尔实时(Pose/视觉伺服Twist/导纳Wrench) · 笛卡尔轨迹'
                   if is_unified else
                   ('\n默认开放二开接口：~/target_pose · ~/target_twist(视觉伺服) · ~/target_wrench(导纳)'
                    if is_cart_rt else ''))
        self.backend_label.setText('执行后端：' + backend + rt_hint + '\n' +
                                   compensation + '\nJ8 普通夹爪保持 MIT（可选独立切换 CSP）。')
        self._sync_modular_mode_labels()
        self._update_modular_summary()
        self.update_command_help()
        self.refresh()

    def _on_global_mode_clicked(self, *_):
        """When the user explicitly picks a top-level control mode, sync per-side overrides back to follow global."""
        if not hasattr(self, 'mod_left_mode'):
            return
        changed = False
        for combo in (self.mod_left_mode, self.mod_right_mode):
            if combo.currentIndex() != 0:
                combo.blockSignals(True)
                combo.setCurrentIndex(0)
                combo.blockSignals(False)
                changed = True
        if changed:
            self.settings['modular_config'] = self.modular_config()
            self._sync_modular_mode_labels()
            self._update_modular_summary()
            self.update_command_help()
            self.refresh()

    def _sync_modular_mode_labels(self):
        """Reflect the active top-level control mode in the 'Follow global mode' dropdown item."""
        if not hasattr(self, 'mod_left_mode'):
            return
        global_mode = str(self.mode.currentData() or 'mit').upper()
        english = getattr(self.page, 'current_language', 'zh_CN') == 'en_US'
        label = (f'Follow global mode ({global_mode})'
                 if english else f'跟随全局模式（当前 {global_mode}）')
        for combo in (self.mod_left_mode, self.mod_right_mode):
            if combo.count() > 0 and combo.itemText(0) != label:
                combo.setItemText(0, label)

    def modular_config(self):
        arm_sel = self.arm.currentData() or 'both'
        return normalize_modular_config({
            'topology': self.mod_topology.currentData(),
            'enable_left_arm': arm_sel in ('both', 'left'),
            'enable_right_arm': arm_sel in ('both', 'right'),
            'left_control_mode': self.mod_left_mode.currentData(),
            'right_control_mode': self.mod_right_mode.currentData(),
            'left_ee_type': self.mod_left_ee.currentData(),
            'right_ee_type': self.mod_right_ee.currentData(),
            'left_gripper_control_mode': self.mod_left_gripper_mode.currentData(),
            'right_gripper_control_mode': self.mod_right_gripper_mode.currentData(),
            'left_gripper_transport': self.mod_left_transport.currentData(),
            'right_gripper_transport': self.mod_right_transport.currentData(),
            'left_gripper_can_interface': self.mod_left_gripper_can.text().strip(),
            'right_gripper_can_interface': self.mod_right_gripper_can.text().strip(),
            'left_gripper_bus_divider': self.mod_left_divider.value(),
            'right_gripper_bus_divider': self.mod_right_divider.value(),
            'gripper_controller_mode': 'action' if self.execution.currentData() == 'trajectory' else 'topic',
            'lower_body_slot': self.mod_lower_body_slot.currentData(),
        })

    def _set_modular_expanded(self, expanded):
        self.modular_body.setVisible(bool(expanded))
        self.modular_toggle.setArrowType(Qt.ArrowType.DownArrow if expanded else Qt.ArrowType.RightArrow)
        self._update_modular_summary()

    def _on_modular_changed(self, *_):
        self.settings.pop('use_modular_stack', None)
        self.settings['modular_config'] = self.modular_config()
        self._update_modular_summary()
        self.update_command_help()
        self.refresh()

    def _sync_modular_control_states(self, unlocked: bool):
        if not hasattr(self, 'mod_topology'):
            return
        topo = self.mod_topology.currentData()
        arm_sel = self.arm.currentData() or 'both'
        is_control_v2 = (topo == 'control_v2')
        left_arm_on = is_control_v2 and arm_sel in ('both', 'left')
        right_arm_on = is_control_v2 and arm_sel in ('both', 'right')
        left_has_ee = (self.mod_left_ee.currentData() == 'openarmx_hand')
        right_has_ee = (self.mod_right_ee.currentData() == 'openarmx_hand')
        left_gripper_on = (topo == 'solo_left_gripper') or (left_arm_on and left_has_ee)
        right_gripper_on = (topo == 'solo_right_gripper') or (right_arm_on and right_has_ee)

        self.mod_topology.setEnabled(unlocked)
        self.mod_lower_body_slot.setEnabled(unlocked and is_control_v2)

        self.mod_left_mode.setEnabled(unlocked and left_arm_on)
        self.mod_left_ee.setEnabled(unlocked and left_arm_on)
        self.mod_left_gripper_mode.setEnabled(unlocked and left_gripper_on)
        self.mod_left_transport.setEnabled(unlocked and left_arm_on and left_has_ee)
        self.mod_left_divider.setEnabled(unlocked and left_gripper_on)

        self.mod_right_mode.setEnabled(unlocked and right_arm_on)
        self.mod_right_ee.setEnabled(unlocked and right_arm_on)
        self.mod_right_gripper_mode.setEnabled(unlocked and right_gripper_on)
        self.mod_right_transport.setEnabled(unlocked and right_arm_on and right_has_ee)
        self.mod_right_divider.setEnabled(unlocked and right_gripper_on)

        left_can_needed = (topo == 'solo_left_gripper') or (
            left_gripper_on and self.mod_left_transport.currentData() == 'standalone_can'
        )
        right_can_needed = (topo == 'solo_right_gripper') or (
            right_gripper_on and self.mod_right_transport.currentData() == 'standalone_can'
        )
        show_can_row = left_can_needed or right_can_needed
        self.mod_standalone_can_label.setVisible(show_can_row)
        self.mod_standalone_can_row.setVisible(show_can_row)
        self.mod_left_gripper_can.setEnabled(unlocked and left_can_needed)
        self.mod_right_gripper_can.setEnabled(unlocked and right_can_needed)

    def _update_modular_summary(self):
        if not hasattr(self, 'mod_summary_label'):
            return
        english = getattr(self.page, 'current_language', 'zh_CN') == 'en_US'
        cfg = self.modular_config()
        rate = int(self.settings.get('update_rate', 250) or 250)
        can_fd = bool(self.settings.get('can_fd', False))
        topo = cfg['topology']
        global_mode = str(self.mode.currentData() or 'mit').upper()
        exec_code = str(self.execution.currentData() or 'unified')
        is_fake = bool(self.device.currentData())
        env_txt = (('Sim Fake' if is_fake else 'Real CAN')
                   if english else ('仿真 Fake' if is_fake else '真机 CAN'))
        exec_txt = ({
            'unified': 'Unified', 'trajectory': 'Trajectory',
            'forward': 'Joint RT', 'cartesian_rt': 'Cartesian RT',
        } if english else {
            'unified': '四合一', 'trajectory': '轨迹控制',
            'forward': '关节实时', 'cartesian_rt': '笛卡尔实时',
        }).get(exec_code, exec_code)

        en_left = False if topo in ('solo_left_gripper', 'solo_right_gripper') else cfg['enable_left_arm']
        en_right = False if topo in ('solo_left_gripper', 'solo_right_gripper') else cfg['enable_right_arm']
        left_arm_mode = (cfg['left_control_mode'] or global_mode).upper()
        right_arm_mode = (cfg['right_control_mode'] or global_mode).upper()
        left_ee = ('openarmx_hand' if topo == 'solo_left_gripper'
                   else ('none' if topo == 'solo_right_gripper' or not en_left else cfg['left_ee_type']))
        right_ee = ('openarmx_hand' if topo == 'solo_right_gripper'
                    else ('none' if topo == 'solo_left_gripper' or not en_right else cfg['right_ee_type']))
        left_load = estimate_side_bus_load(
            en_left, left_ee, cfg['left_gripper_transport'], cfg['left_gripper_bus_divider'],
            update_rate_hz=rate, can_fd=can_fd,
        )
        right_load = estimate_side_bus_load(
            en_right, right_ee, cfg['right_gripper_transport'], cfg['right_gripper_bus_divider'],
            update_rate_hz=rate, can_fd=can_fd,
        )
        if topo in ('solo_left_gripper', 'solo_right_gripper'):
            spec = build_modular_launch_spec(self.values())
            target_info = f'{spec.mode_label} → {spec.launch_filename} · {env_txt}'
        elif english:
            target_info = f'Standard modular control stack → openarmx.control_v2.launch.py · {env_txt} · {exec_txt}'
        else:
            target_info = f'标准分体式主控制栈 → openarmx.control_v2.launch.py · {env_txt} · {exec_txt}'
        if cfg['lower_body_slot'] == 'humanoid_stub':
            slot_note = (
                ' · Lower-body slot: pelvis_upper_mount reserved'
                if english else ' · 下肢槽位：已预留 pelvis_upper_mount（外部双足进程通过 ROS Topic/TF 对接）'
            )
        else:
            slot_note = ''
        left_gmode = ('Gripper ★CSP' if cfg['left_gripper_control_mode'] == 'csp' else 'Gripper MIT') if english else (
            '夹爪 ★CSP' if cfg['left_gripper_control_mode'] == 'csp' else '夹爪 MIT'
        )
        right_gmode = ('Gripper ★CSP' if cfg['right_gripper_control_mode'] == 'csp' else 'Gripper MIT') if english else (
            '夹爪 ★CSP' if cfg['right_gripper_control_mode'] == 'csp' else '夹爪 MIT'
        )

        def _fmt_side(label, arm_can, arm_on, arm_mode, ee_type, transport, custom_can, load, gmode):
            if not arm_on and ee_type != 'openarmx_hand':
                return f'{label} disabled' if english else f'{label} 未启用'
            if not arm_on and ee_type == 'openarmx_hand':
                eff_can = custom_can or arm_can
                if english:
                    return f'{label} ({eff_can}) J8 only {load["ee_hz"]:.1f} Hz [{gmode}] · Peak {load["peak_load_pct"]:.1f}%'
                return f'{label} ({eff_can}) 仅 J8 {load["ee_hz"]:.1f} Hz [{gmode}] · 峰值 {load["peak_load_pct"]:.1f}%'
            if ee_type == 'openarmx_hand':
                if transport == 'standalone_can':
                    eff_gcan = custom_can or arm_can
                    if english:
                        return (
                            f'{label} ({arm_can}) J1–J7 {rate}Hz [{arm_mode}] (Peak {load["peak_load_pct"]:.1f}%) '
                            f'+ J8 {load["ee_hz"]:.1f} Hz [{gmode}@{eff_gcan}]'
                        )
                    return (
                        f'{label} ({arm_can}) J1–J7 {rate}Hz [{arm_mode}] (峰值 {load["peak_load_pct"]:.1f}%) '
                        f'+ J8 {load["ee_hz"]:.1f} Hz [{gmode}@{eff_gcan}]'
                    )
                if english:
                    return f'{label} ({arm_can}) J1–J7 {rate}Hz [{arm_mode}] + J8 {load["ee_hz"]:.1f} Hz [{gmode}] · Peak {load["peak_load_pct"]:.1f}%'
                return f'{label} ({arm_can}) J1–J7 {rate}Hz [{arm_mode}] + J8 {load["ee_hz"]:.1f} Hz [{gmode}] · 峰值 {load["peak_load_pct"]:.1f}%'
            if english:
                return f'{label} ({arm_can}) J1–J7 dedicated {rate}Hz [{arm_mode}] (no J8) · Peak {load["peak_load_pct"]:.1f}%'
            return f'{label} ({arm_can}) J1–J7 独占 {rate}Hz [{arm_mode}]（无内置 J8）· 峰值 {load["peak_load_pct"]:.1f}%'

        left_txt = _fmt_side(
            'Left' if english else '左线', self.page.left_channel, en_left, left_arm_mode, left_ee,
            cfg['left_gripper_transport'], cfg['left_gripper_can_interface'], left_load, left_gmode,
        )
        right_txt = _fmt_side(
            'Right' if english else '右线', self.page.right_channel, en_right, right_arm_mode, right_ee,
            cfg['right_gripper_transport'], cfg['right_gripper_can_interface'], right_load, right_gmode,
        )
        prefix = 'Target entry: ' if english else '目标入口：'
        text = f'{prefix}{target_info}\n{left_txt} | {right_txt}{slot_note}'
        if self.mod_summary_label.text() != text:
            self.mod_summary_label.setText(text)

    def values(self):
        settings = {k:v for k,v in self.settings.items() if not k.startswith('pipeline_') and k != 'use_modular_stack'}
        mode = self.mode.currentData()
        if self._is_basic_tier():
            base = dict(settings, use_fake_hardware=self.device.currentData(),
                        arm_selection='both', control_mode=mode,
                        execution='unified',
                        cartesian_solver='qp',
                        cartesian_response_mode='fast',
                        cartesian_nonconverged_policy='best_effort',
                        ctc_validation_mode='strict',
                        left_can_interface=self.page.left_channel,
                        right_can_interface=self.page.right_channel, namespace=validate_namespace(self.namespace),
                        enable_forward_effort=(mode == 'mit'),
                        launch_rviz=self.launch_rviz.isChecked(),
                        modular_config=normalize_modular_config({
                            'topology': 'control_v2',
                            'enable_left_arm': True,
                            'enable_right_arm': True,
                        }))
            return base
        base = dict(settings, use_fake_hardware=self.device.currentData(),
                    arm_selection=self.arm.currentData(), control_mode=mode,
                    execution=self.execution.currentData(),
                    cartesian_solver=(self.cartesian_solver.currentData() or 'qp'),
                    cartesian_response_mode=(self.cartesian_response_mode.currentData() or 'fast'),
                    cartesian_nonconverged_policy=(self.cartesian_nonconverged_policy.currentData() or 'best_effort'),
                    ctc_validation_mode=(self.ctc_validation_mode.currentData() or 'strict'),
                    left_can_interface=self.page.left_channel,
                    right_can_interface=self.page.right_channel, namespace=validate_namespace(self.namespace),
                    enable_forward_effort=mode == 'mit' and self.rnea.isChecked(),
                    launch_rviz=self.launch_rviz.isChecked())
        if hasattr(self, 'mod_topology'):
            base['modular_config'] = self.modular_config()
        return base

    def configure(self):
        if not self.fields:
            self.warn('请先连接 ROS 环境读取 launch 参数目录。')
            return
        dialog = QDialog(self)
        dialog.setWindowTitle('下次启动关联参数 · ' + self.page.robot_name)
        # Give the parameter catalog enough horizontal room for translated
        # labels and a little vertical room for the explanatory footer.
        dialog.resize(820, 720)
        dialog.setMinimumSize(700, 520)
        layout = QVBoxLayout(dialog)
        fields = [f for f in self.fields if f['name'] not in ('use_fake_hardware','arm_selection','control_mode','execution',
                    'cartesian_solver','cartesian_response_mode','cartesian_nonconverged_policy','ctc_validation_mode',
                    'left_can_interface','right_can_interface','namespace','enable_forward_effort')]
        form = CatalogForm(fields, self.values())
        form.context = self.values()
        form.edited()
        layout.addWidget(scroll(form), 1)
        note = QLabel('确定只保存下次启动配置，不热切模式。控制频率使用 controller_manager update_rate。')
        note.setWordWrap(True)
        layout.addWidget(note)
        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel)
        buttons.accepted.connect(dialog.accept)
        buttons.rejected.connect(dialog.reject)
        layout.addWidget(buttons)
        if dialog.exec() == QDialog.DialogCode.Accepted:
            try:
                self.settings.update(form.values())
                self.save_preferences()
                self.page.log('已保存下次启动配置；当前运行参数没有改变。', 'INFO')
            except Exception as error:
                self.warn(error)

    def start_control(self):
        try:
            values = self.values()
            target_channels = target_can_channels(values)
            reason = ConsoleRegistry.conflict(
                self.bridge,
                channels=target_channels,
                use_fake_hardware=values['use_fake_hardware'],
            )
            if reason:
                raise RuntimeError(reason)
            if self.page.worker is not None and self.page.worker.isRunning() or self.page.parameter_dialog is not None:
                raise RuntimeError('请先结束电机任务并关闭参数窗口。')
            if not values['use_fake_hardware']:
                state = control_interlock_state(channels=target_channels)
                if state.blocked:
                    raise RuntimeError(state.reason)
                mod_cfg = normalize_modular_config(values.get('modular_config'))
                verify_arm = ('left' if mod_cfg['topology'] == 'solo_left_gripper'
                              else 'right' if mod_cfg['topology'] == 'solo_right_gripper'
                              else values['arm_selection'])
                if mod_cfg['topology'] == 'solo_left_gripper':
                    ee_types = {'left': 'solo_gripper', 'right': 'none'}
                elif mod_cfg['topology'] == 'solo_right_gripper':
                    ee_types = {'left': 'none', 'right': 'solo_gripper'}
                else:
                    ee_types = {'left': mod_cfg['left_ee_type'], 'right': mod_cfg['right_ee_type']}
                try:
                    self.page.verify_ros_start(verify_arm, channels=target_channels, ee_types=ee_types)
                except Exception:
                    self.page.refresh_connections()
                    raise
                answer = QMessageBox.question(self, '确认安全后启动真机',
                    self.page.robot_name + '：即将使能真机，模式 ' + values['control_mode'].upper() +
                    '，执行 ' + values['execution'] + '。\n请确认姿态、支撑和周围空间安全，当前输入源已经处于安全状态。',
                    QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No, QMessageBox.StandardButton.No)
                if answer != QMessageBox.StandardButton.Yes:
                    return
                try:
                    self.page.verify_ros_start(verify_arm, channels=target_channels, ee_types=ee_types)
                except Exception:
                    self.page.refresh_connections()
                    raise
                # Release only idle direct CAN sockets, never Robot.shutdown (which may disable motors).
                self.page.release_idle_can()
            self._running_launch_values = dict(values)
            self.bridge._starting_kind = 'control'
            self.bridge.start(
                'control',
                values,
                channels=target_channels,
                use_fake_hardware=values['use_fake_hardware'],
            )
            self.save_preferences()
        except Exception as error:
            self._running_launch_values = None
            if not self.bridge.busy:
                self.bridge._starting_kind = None
            self.warn(error)

    def toggle_control(self):
        """Start or stop this page's owned control stack."""
        if self.bridge.running.get('control'):
            self.stop_control()
        else:
            self.start_control()

    def stop_control(self):
        answer = QMessageBox.question(self, '确认机械臂处于安全位置',
            '先停止本机器人自有 IK、MoveIt、CTC 和输入节点，再停止控制栈，可能失去电机保持力。确认姿态安全并停止？',
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No, QMessageBox.StandardButton.No)
        if answer == QMessageBox.StandardButton.Yes:
            self.invoke('stop_control')

    def start_moveit(self):
        try:
            values = {k: e.value() for k, e in self.moveit_values.items()}
            values['allowed_start_tolerance'] = math.radians(values['allowed_start_tolerance'])
            self.bridge._starting_kind = 'moveit'
            self.bridge.start('moveit', values)
        except Exception as error:
            if not self.bridge.busy:
                self.bridge._starting_kind = None
            self.warn(error)

    def stop_moveit(self):
        answer = QMessageBox.question(self, '停止 MoveIt', '确认停止本软件启动的 MoveIt / RViz？正在执行的规划任务会中断。',
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No, QMessageBox.StandardButton.No)
        if answer == QMessageBox.StandardButton.Yes:
            self.invoke('stop_moveit')

    def toggle_moveit(self):
        if self.bridge.running.get('moveit'):
            self.stop_moveit()
        else:
            self.start_moveit()

    def export_runtime(self):
        if not self.runtime or self.runtime_target != self.target.currentText():
            self.warn('请先读取当前控制器参数。')
            return
        path, _ = QFileDialog.getSaveFileName(self, '导出已读回实际参数', 'openarmx_runtime.yaml', 'YAML (*.yaml)')
        if path:
            Path(path).write_text(yaml.safe_dump({self.runtime_target: {'ros__parameters': self.runtime.baseline}},
                allow_unicode=True, sort_keys=False), encoding='utf-8')

    def show_command(self):
        self.preview_card.setVisible(self.preview_card.isHidden())
        self.update_preview()

    def update_preview(self):
        cmd_btn_text = '收起配置预览' if not self.preview_card.isHidden() else '查看启动配置'
        if self.command_button.text() != cmd_btn_text:
            self.command_button.setText(cmd_btn_text)
        if self.preview_card.isHidden():
            return
        try:
            values = self.values()
            compensation = ('开启' if values['enable_forward_effort'] else '关闭') if values['control_mode'] == 'mit' else '不适用'
            summary = (
                f'{self.device.currentText()}  ·  {self.arm.currentText()}  ·  {self.mode.currentText()}  ·  {self.execution.currentText()}\n'
                f'内部 RNEA：{compensation}  ·  左臂 {self.page.left_channel} / 右臂 {self.page.right_channel}\n'
                f'命名空间：/{self.namespace.strip("/")}；仅修改下次启动配置，不切换当前控制模式。')
            if self.preview_summary.text() != summary:
                self.preview_summary.setText(summary)
            source = 'ros2 launch openarmx_bringup openarmx.control_v2.launch.py\n' + yaml.safe_dump(values, allow_unicode=True, sort_keys=False)
            if self.preview_source.toPlainText() != source:
                self.preview_source.setPlainText(source)
        except Exception as error:
            self.preview_summary.setText('配置尚未完成：' + str(error))
            self.preview_source.clear()

    def set_command_help_expanded(self, expanded):
        self.command_help_body.setVisible(bool(expanded))
        self.command_help_toggle.setArrowType(Qt.ArrowType.DownArrow if expanded else Qt.ArrowType.RightArrow)
        self.update_command_help()

    def generated_launch_command(self):
        """Return a paste-ready equivalent of the visible launch selection."""
        values = self.values()
        mod_cfg = normalize_modular_config(values.get('modular_config'))
        if mod_cfg['topology'] in ('solo_left_gripper', 'solo_right_gripper'):
            spec = build_modular_launch_spec(values)
            launch = ['ros2', 'launch', 'openarmx_bringup', spec.launch_filename]
            command = ' '.join(shlex.quote(part) for part in launch)
            command += ' ' + ' '.join(f'{key}:={shlex.quote(str(value))}' for key, value in spec.arguments.items())
            setup = f'source {shlex.quote(self.ros_setup)} && source {shlex.quote(self._resolved_workspace_setup())} && '
            return setup + command
        launch = ['ros2', 'launch', 'openarmx_bringup', 'openarmx.control_v2.launch.py']
        args = [
            ('use_fake_hardware', str(bool(values['use_fake_hardware'])).lower()),
            ('arm_selection', values['arm_selection']),
            ('control_mode', values['control_mode']),
            ('execution', values['execution']),
            ('hand', 'true'),
            ('gripper_control_mode', 'mit'),
            ('left_can_interface', values['left_can_interface']),
            ('right_can_interface', values['right_can_interface']),
            ('update_rate', str(self.settings.get('update_rate', 250))),
            ('launch_rviz', str(bool(values['launch_rviz'])).lower()),
        ]
        if values['execution'] in ('unified', 'cartesian_rt'):
            args.append(('cartesian_solver', str(values.get('cartesian_solver') or 'qp')))
            args.append(('cartesian_response_mode', str(values.get('cartesian_response_mode') or 'precision')))
            args.append(('cartesian_nonconverged_policy', str(values.get('cartesian_nonconverged_policy') or 'best_effort')))
        if values['execution'] in ('unified', 'trajectory'):
            args.append(('cartesian_validation_mode', str(values.get('ctc_validation_mode') or 'strict')))
        if values['control_mode'] == 'mit' or mod_cfg['left_control_mode'] == 'mit' or mod_cfg['right_control_mode'] == 'mit':
            args.append(('enable_forward_effort', str(bool(values.get('enable_forward_effort', True))).lower()))
        for key, val in control_v2_override_arguments(mod_cfg).items():
            args.append((key, val))
        if self.namespace.strip('/'):
            args.append(('namespace', self.namespace.strip('/')))
        command = ' '.join(shlex.quote(part) for part in launch)
        command += ' ' + ' '.join(f'{key}:={shlex.quote(str(value))}' for key, value in args)
        setup = f'source {shlex.quote(self.ros_setup)} && source {shlex.quote(self._resolved_workspace_setup())} && '
        return setup + command

    def command_interface_description(self):
        english = getattr(self.page, 'current_language', 'zh_CN') == 'en_US'
        values = self.values()
        mode = str(values.get('control_mode') or 'mit')
        execution = str(values.get('execution') or 'unified')
        selection = str(values.get('arm_selection') or 'both')
        namespace = self.namespace.strip('/')
        prefix = '/' + (namespace + '/' if namespace else '')
        sides = ('left', 'right') if selection == 'both' else (selection,)
        side_names = ', '.join('left arm' if side == 'left' else 'right arm' for side in sides) if english else \
            '、'.join('左臂' if side == 'left' else '右臂' for side in sides)
        if execution in ('unified', 'cartesian_rt'):
            solver_name = str(values.get('cartesian_solver') or 'qp').upper()
            resp_mode = str(values.get('cartesian_response_mode') or 'fast')
            resp_txt = ('Fast' if resp_mode == 'fast' else 'Precision') if english else ('快速模式' if resp_mode == 'fast' else '精准模式')
            if execution == 'unified':
                backend = (f'Original 4 Plugins + C++ Auto-Switch Mux ({solver_name} · {resp_txt})' if english else
                           f'原版四插件预加载 + C++ 自动切换 Mux（{solver_name} · {resp_txt}）')
                usage = ('All 4 original controllers stay preloaded (Joint RT, MoveIt/Joint Trajectory, Cartesian RT Pose/Twist/Wrench, Cartesian Trajectory); C++ Mux switches automatically on input (~6-12 ms) with non-preemptive lock.' if english else
                         '四套原版控制器一次性预加载就位（关节实时 / MoveIt 关节轨迹 / 笛卡尔实时 Pose·Twist·Wrench / 笛卡尔轨迹），C++ Mux 收到哪路输入自动切换哪路（~6-12 ms），忙时严格防抢占。')
            else:
                backend = (f'OpenArmXCartesianController (250 Hz RT · {solver_name} · {resp_txt})' if english else
                           f'OpenArmXCartesianController（250 Hz 实时笛卡尔 · {solver_name} · {resp_txt}）')
                usage = ('For real-time 250 Hz Cartesian pose/visual-servoing/admittance control; VR connects via lightweight vr_cartesian_rt_mapper.' if english else
                         '用于 250 Hz 实时笛卡尔位姿控制、视觉伺服与导纳交互；VR 经轻量化 vr_cartesian_rt_mapper 接入。')
            interfaces = []
            for side in sides:
                controller = f'{prefix}{side}_cartesian_controller'
                if execution == 'unified':
                    fpc_ctrl = f'{prefix}{side}_forward_position_controller'
                    jtc_ctrl = f'{prefix}{side}_joint_trajectory_controller'
                    interfaces.extend([
                        f'Topic: {fpc_ctrl}/joint_reference & {fpc_ctrl}/commands (Joint RT)' if english else
                        f'Topic：{fpc_ctrl}/joint_reference · /commands · /mit_full_commands（关节实时）',
                        f'Action: {jtc_ctrl}/follow_joint_trajectory (MoveIt / Joint Trajectory)' if english else
                        f'Action：{jtc_ctrl}/follow_joint_trajectory（MoveIt / 关节轨迹）',
                        f'Action: {jtc_ctrl}/follow_cartesian_trajectory (Cartesian Trajectory)' if english else
                        f'Action：{jtc_ctrl}/follow_cartesian_trajectory（笛卡尔轨迹）',
                    ])
                interfaces.extend([
                    f'Topic: {controller}/target_pose · geometry_msgs/msg/PoseStamped (base frame, primary)' if english else
                    f'Topic：{controller}/target_pose · geometry_msgs/msg/PoseStamped（基座系目标位姿，主入口）',
                    f'Topic: {controller}/target_twist · geometry_msgs/msg/TwistStamped (base/tip frame, visual servoing)' if english else
                    f'Topic：{controller}/target_twist · geometry_msgs/msg/TwistStamped（基座/工具系速度，视觉伺服）',
                    f'Topic: {controller}/target_wrench · geometry_msgs/msg/WrenchStamped (additive admittance / optional MIT J^T F)' if english else
                    f'Topic：{controller}/target_wrench · geometry_msgs/msg/WrenchStamped（外力导纳叠加，默认开启导纳/关闭力矩前馈）',
                ])
            details = '\n'.join(interfaces)
            if english:
                return (f'Selection: {side_names} · {mode.upper()} · Cartesian RT ({solver_name}) · {backend}\n'
                        f'Use: {usage}\nDefault-open Cartesian interfaces:\n{details}')
            return (f'当前组合：{side_names} · {mode.upper()} · 250Hz 笛卡尔实时（{solver_name}）· {backend}\n'
                    f'用途：{usage}\n默认开放笛卡尔接口：\n{details}')
        if execution == 'trajectory':
            if mode == 'mit':
                backend = 'MIT trajectory adapter + OpenArmX FPC' if english else 'MIT 轨迹适配器 + OpenArmX FPC'
                usage = ('For MoveIt planned trajectories and multi-point trajectory clients.' if english else
                         '用于 MoveIt 规划轨迹，也可由轨迹客户端提交多点运动。')
            else:
                backend = 'ROS 2 JointTrajectoryController (JTC)' if english else 'ROS 2 JointTrajectoryController（JTC）'
                usage = ('For MoveIt planning, trajectory execution, and FollowJointTrajectory clients.' if english else
                         '用于 MoveIt 规划、轨迹执行和其他 FollowJointTrajectory 客户端。')
            interfaces = []
            for side in sides:
                controller = f'{prefix}{side}_joint_trajectory_controller'
                interfaces.extend([
                    f'Topic: {controller}/joint_trajectory · trajectory_msgs/msg/JointTrajectory (positions required; velocities/accelerations optional)' if english else
                    f'Topic：{controller}/joint_trajectory · trajectory_msgs/msg/JointTrajectory（positions 必填；velocities/accelerations 可选）',
                    f'Action: {controller}/follow_joint_trajectory · control_msgs/action/FollowJointTrajectory' if english else
                    f'Action：{controller}/follow_joint_trajectory · control_msgs/action/FollowJointTrajectory',
                ])
            details = '\n'.join(interfaces)
        elif mode == 'mit':
            backend = 'OpenArmX FPC (MIT)' if english else 'OpenArmX FPC（MIT）'
            usage = ('For VR, exoskeleton, joint sliders, and other real-time teleoperation/jog inputs.' if english else
                     '用于 VR、外骨骼、关节滑条和其他实时遥操作/点动输入。')
            interfaces = []
            for side in sides:
                controller = f'{prefix}{side}_forward_position_controller'
                interfaces.extend([
                    f'Topic: {controller}/commands · std_msgs/msg/Float64MultiArray[7]: q (position); legacy format may contain 8 values' if english else
                    f'Topic：{controller}/commands · std_msgs/msg/Float64MultiArray[7]：q（位置）；旧兼容格式可为 8 项',
                    f'Topic: {controller}/joint_reference · openarmx_interfaces/msg/JointReference7: q/dq/ddq' if english else
                    f'Topic：{controller}/joint_reference · openarmx_interfaces/msg/JointReference7：q/dq/ddq',
                    f'Topic: {controller}/mit_full_commands · openarmx_interfaces/msg/MitFullCommand7: q/dq/kp/kd/effort (external effort bypasses internal RNEA)' if english else
                    f'Topic：{controller}/mit_full_commands · openarmx_interfaces/msg/MitFullCommand7：q/dq/kp/kd/effort（外部 effort 旁路内部 RNEA）',
                ])
            details = '\n'.join(interfaces)
        elif mode == 'csp':
            backend = 'OpenArmX FPC (CSP)' if english else 'OpenArmX FPC（CSP）'
            usage = ('For real-time joint position control, teleoperation, and jogging; JointReference7 uses q only.' if english else
                     '用于实时关节位置控制、遥操作和点动；JointReference7 只读取 q。')
            interfaces = []
            for side in sides:
                controller = f'{prefix}{side}_forward_position_controller'
                interfaces.extend([
                    f'Topic: {controller}/commands · std_msgs/msg/Float64MultiArray[7]: q (position)' if english else
                    f'Topic：{controller}/commands · std_msgs/msg/Float64MultiArray[7]：q（位置）',
                    f'Topic: {controller}/joint_reference · openarmx_interfaces/msg/JointReference7: q only; dq/ddq ignored' if english else
                    f'Topic：{controller}/joint_reference · openarmx_interfaces/msg/JointReference7：只使用 q；忽略 dq/ddq',
                ])
            details = '\n'.join(interfaces)
        else:
            backend = 'OpenArmX FPC (Speed)' if english else 'OpenArmX FPC（Speed）'
            usage = ('For real-time joint velocity control and velocity teleoperation; Speed does not support Trajectory.' if english else
                     '用于实时关节速度控制和速度遥操作；Trajectory 不支持 Speed 模式。')
            interfaces = []
            for side in sides:
                controller = f'{prefix}{side}_forward_position_controller'
                interfaces.extend([
                    f'Topic: {controller}/commands · std_msgs/msg/Float64MultiArray[7]: dq (velocity)' if english else
                    f'Topic：{controller}/commands · std_msgs/msg/Float64MultiArray[7]：dq（速度）',
                    f'Topic: {controller}/joint_reference · openarmx_interfaces/msg/JointReference7: uses dq; velocity law is configurable' if english else
                    f'Topic：{controller}/joint_reference · openarmx_interfaces/msg/JointReference7：使用 dq；按配置速度律处理',
                ])
            details = '\n'.join(interfaces)
        if english:
            return (f'Selection: {side_names} · {mode.upper()} · {"Trajectory" if execution == "trajectory" else "Forward"} · {backend}\n'
                    f'Use: {usage}\nInterfaces (joint arrays are ordered J1–J7; units rad / rad·s⁻¹ / rad·s⁻²):\n{details}')
        return (f'当前组合：{side_names} · {mode.upper()} · {"Trajectory" if execution == "trajectory" else "Forward"} · {backend}\n'
                f'用途：{usage}\n接收接口（每个关节数组按 J1–J7 顺序，单位 rad / rad·s⁻¹ / rad·s⁻²）：\n{details}')

    def update_command_help(self, *_):
        if not hasattr(self, 'generated_command'):
            return
        try:
            cmd = self.generated_launch_command()
            if self.generated_command.text() != cmd:
                self.generated_command.setText(cmd)
            desc = self.command_interface_description()
            if self.command_interface_help.text() != desc:
                self.command_interface_help.setText(desc)
        except Exception as error:
            if self.generated_command.text():
                self.generated_command.clear()
            err_text = '配置尚未完成：' + str(error)
            if self.command_interface_help.text() != err_text:
                self.command_interface_help.setText(err_text)

    def retranslate_ui(self):
        """Refresh dynamic command help after the application language changes."""
        language = getattr(self.page, 'current_language', 'zh_CN')
        english = language == 'en_US'
        if hasattr(self, 'modular_toggle'):
            self.modular_toggle.setText(
                'Advanced settings (policies, end-effector & 250 Hz divider)'
                if english else '高级设置（策略、末端配置与 250Hz 分频）'
            )
        self.command_help_toggle.setText('Command and interface details' if english else '启动命令与接口说明')
        self.copy_command_button.setProperty('_flash_orig_text', None)
        self.copy_command_button.setText('Copy command' if english else '复制命令')
        self.command_title.setText('Launch command (copyable)' if english else '启动命令（可复制）')
        self.interface_title.setText('Command interfaces and data' if english else '命令接收接口与数据说明')
        self.generated_command.setToolTip(
            'Generated from the selected launch options; copy it to a terminal.' if english else
            '根据当前启动选项生成，可复制到终端执行。')
        self.update_command_help()
        if hasattr(self, 'moveit_widget'):
            translate_widget_tree(self.moveit_widget, language, self.page.translations)
        translate_widget_tree(self, language, self.page.translations)
        self._sync_modular_mode_labels()
        self._update_modular_summary()

    def copy_generated_command(self):
        command = self.generated_command.text().strip()
        if not command:
            return
        QApplication.clipboard().setText(command)
        english = getattr(self.page, 'current_language', 'zh_CN') == 'en_US'
        flash_button_text(self.copy_command_button, '✓ Copied' if english else '✓ 已复制', 900)
        self.page.log('启动命令已复制到剪贴板。', 'SUCCESS')

    def export_settings(self):
        path, _ = QFileDialog.getSaveFileName(self, '导出启动配置', 'openarmx_launch.yaml', 'YAML (*.yaml)')
        if path:
            try:
                Path(path).write_text(yaml.safe_dump(self.values(), allow_unicode=True, sort_keys=False))
            except Exception as error:
                self.warn(error)

    def import_settings(self):
        if not self.fields:
            self.warn('请先连接 ROS 读取当前支持的参数目录。')
            return
        path, _ = QFileDialog.getOpenFileName(self, '导入启动配置', '', 'YAML (*.yaml)')
        if path:
            try:
                values = yaml.safe_load(Path(path).read_text())
                # Local launch choices (including RViz) are valid even when
                # the connected controller's parameter catalog does not list
                # them as ROS parameters.
                local_keys = {'use_fake_hardware', 'arm_selection', 'control_mode', 'ik_backend',
                              'execution', 'cartesian_solver', 'cartesian_response_mode',
                              'cartesian_nonconverged_policy', 'ctc_validation_mode',
                              'left_can_interface', 'right_can_interface',
                              'namespace', 'enable_forward_effort', 'launch_rviz', 'modular_config'}
                allowed_keys = {f['name'] for f in self.fields} | local_keys
                if not isinstance(values, dict) or any(k not in allowed_keys for k in values):
                    raise ValueError('配置必须为当前 launch 参数字典。')
                if 'enable_forward_effort' in values and not isinstance(values['enable_forward_effort'], bool):
                    raise ValueError('enable_forward_effort 必须为 YAML 布尔值 true / false')
                if 'launch_rviz' in values and not isinstance(values['launch_rviz'], bool):
                    raise ValueError('launch_rviz 必须为 YAML 布尔值 true / false')
                # Validate selection values before mutating UI or stored settings.
                for combo, key in ((self.mode,'control_mode'), (self.execution,'execution'),
                                   (self.cartesian_solver,'cartesian_solver'),
                                   (self.cartesian_response_mode,'cartesian_response_mode'),
                                   (self.cartesian_nonconverged_policy,'cartesian_nonconverged_policy'),
                                   (self.ctc_validation_mode,'ctc_validation_mode'),
                                   (self.ik_backend,'ik_backend'),
                                   (self.device,'use_fake_hardware'), (self.arm,'arm_selection')):
                    if key in values:
                        index = combo.findData(values[key])
                        if index < 0:
                            raise ValueError(key + ' 无效')
                self.settings.update(values)
                if 'enable_forward_effort' in values:
                    self.rnea.setChecked(bool(values['enable_forward_effort']))
                if 'launch_rviz' in values:
                    self.launch_rviz.setChecked(bool(values['launch_rviz']))
                for combo, key in ((self.mode,'control_mode'), (self.execution,'execution'),
                                   (self.cartesian_solver,'cartesian_solver'),
                                   (self.cartesian_response_mode,'cartesian_response_mode'),
                                   (self.cartesian_nonconverged_policy,'cartesian_nonconverged_policy'),
                                   (self.ctc_validation_mode,'ctc_validation_mode'),
                                   (self.ik_backend,'ik_backend'),
                                   (self.device,'use_fake_hardware'), (self.arm,'arm_selection')):
                    if key in values:
                        index = combo.findData(values[key])
                        combo.setCurrentIndex(index)
                if 'ik_backend' in values and getattr(self.page, 'ik_panel', None) is not None:
                    self.page.ik_panel.sync_backend(values['ik_backend'], load_settings=True)
                self.save_preferences()
                self.page.log('已导入下次启动配置，CAN 和环境仍使用当前机器人绑定。', 'INFO')
            except Exception as error:
                self.warn(error)

    def target_changed(self, *_):
        self.runtime_target = None
        if self.runtime:
            self.runtime.assign({})
        self.pending = None

    def read_runtime(self):
        try:
            target = self.target.currentText()
            if not target:
                raise RuntimeError('未发现 Forward 控制器，JTC不支持此参数服务。')
            self.pending = uuid.uuid4().hex
            self.bridge.send('read', target=target, request=self.pending)
        except Exception as error:
            self.pending = None
            self.warn(error)
        self.refresh()

    def apply_runtime(self):
        try:
            if self.runtime_target != self.target.currentText():
                raise RuntimeError('请先读取当前控制器参数。')
            changes = self.runtime.dirty()
            if not changes:
                return
            self.pending = uuid.uuid4().hex
            self.bridge.send('set', target=self.runtime_target, values=changes, request=self.pending)
        except Exception as error:
            self.pending = None
            self.warn(error)
        self.refresh()

    def invoke(self, action):
        try:
            self.bridge.send(action)
        except Exception as error:
            self.warn(error)

    def warn(self, error):
        self.page.log(str(error), 'ERROR')
        QMessageBox.warning(self, '操作未完成', str(error))

    def on_backend_event(self, event):
        kind = event.get('event')
        if kind == 'ready':
            self.connection_error = ''
            self.runtime_target = None
            self.pending = None
            self.fields = self.bridge.schema
            for field in self.fields:
                self.settings.setdefault(field['name'], field['default'])
            self.rnea.setChecked(bool(self.settings.get('enable_forward_effort', True)))
            self.launch_rviz.setChecked(bool(self.settings.get('launch_rviz', True)))
            if self.runtime:
                self.live_layout.removeWidget(self.live_scroll)
                self.live_scroll.deleteLater()
            self.runtime = CatalogForm(self.bridge.runtime_schema, live=True)
            self.runtime.changed.connect(self.refresh)
            self.live_scroll = scroll(self.runtime)
            self.live_layout.insertWidget(self.live_layout.count() - 1, self.live_scroll, 1)
            for combo, key in ((self.mode,'control_mode'), (self.execution,'execution'),
                               (self.cartesian_solver,'cartesian_solver'),
                               (self.cartesian_response_mode,'cartesian_response_mode'),
                               (self.cartesian_nonconverged_policy,'cartesian_nonconverged_policy'),
                               (self.ik_backend,'ik_backend'),
                               (self.device,'use_fake_hardware'), (self.arm,'arm_selection')):
                index = combo.findData(self.settings.get(key))
                if index >= 0:
                    combo.setCurrentIndex(index)
            for choices in self.linked_choices:
                choices.sync()
        elif kind == 'parameters' and event.get('request') == self.pending:
            self.pending = None
            if event['success'] and event['target'] == self.target.currentText():
                # set response reads only changed values; merge with prior actuals.
                values = dict(self.runtime.baseline) if event.get('action') == 'set' else {}
                values.update(event['values'])
                self.runtime_target = event['target']
                self.runtime.assign(values)
                self.live_context_label.setText('实际控制器模式：' + str(values.get('control_mode', '未知')) +
                    '；速度控制律：' + str(values.get('velocity_law', '未知')) +
                    '。direct 直接使用速度参考，Kout不参与；reference_plus_position_error 使用速度参考 + Kout × 位置误差。')
                self.page.log('ROS 参数已读取并校验。', 'SUCCESS')
            else:
                self.warn(event.get('reason', '读写未确认成功，保留编辑值。'))
        elif kind == 'snapshot':
            self.snapshot_at = time.monotonic()
        elif kind == 'error':
            self.pending = None
        self.refresh()

    def _on_poll_timer(self):
        if not self.isVisible() and not (hasattr(self, 'moveit_widget') and self.moveit_widget.isVisible()):
            if not self.bridge.busy and not any(self.bridge.running.values()):
                return
        self.refresh()

    def refresh(self):
        if not hasattr(self, 'moveit_start'):
            return
        b = self.bridge
        if not b.ready:
            self.pending = None
        fresh = b.ready and time.monotonic() - b.graph_at < 3.5
        manager = '/' + '/'.join(x for x in (self.namespace.strip('/'), 'controller_manager') if x)
        online = fresh and manager in b.nodes
        owned = any(b.running.values())
        self.connect_button.setText('断开 ROS 环境' if b.active else '连接 ROS 环境（只读）')
        self.connect_button.setEnabled(not owned and not b.busy)
        self.environment_button.setEnabled(not b.active)
        state_text = (
            ('ROS已连接' if fresh else 'ROS发现信息陈旧' if b.ready else
             'ROS正在连接' if b.active and not self.connection_error else 'ROS未连接') +
            (' · 本软件拥有控制进程' if b.running['control'] else ' · 外部控制栈' if online else '') +
            (' · 启动/停止处理中' if b.busy else '') +
            (f' · {self.connection_error}' if self.connection_error and not b.ready else '')
        )
        if not b.busy:
            b._starting_kind = None
        if not b.running['control'] and not b.busy:
            self._running_launch_values = None
        if b.running['control']:
            values = self._running_launch_values or self.values()
            english = getattr(self.page, 'current_language', 'zh_CN') == 'en_US'
            if english:
                state_text += (f' · Running: {"Fake" if values["use_fake_hardware"] else "CAN"} / '
                               f'{values["arm_selection"]} / {values["control_mode"].upper()} / '
                               f'{values["execution"].title()}')
                if values['control_mode'] == 'mit':
                    state_text += ' / RNEA ' + ('on' if values['enable_forward_effort'] else 'off')
                state_text += ' / RViz2 ' + ('on' if values['launch_rviz'] else 'off')
            else:
                arm_label = {'both': '双臂', 'left': '左臂', 'right': '右臂'}.get(values['arm_selection'], values['arm_selection'])
                resp_cn = '快速' if values.get('cartesian_response_mode') == 'fast' else '精准'
                pol_cn = {'best_effort': '尽力而为', 'hold_last': '保留最后', 'strict': '严格执行'}.get(
                    values.get('cartesian_nonconverged_policy'), '尽力而为'
                )
                exec_text = (
                    f'四合一 Unified ({str(values.get("cartesian_solver") or "qp").upper()} · {resp_cn} · {pol_cn})'
                    if values['execution'] == 'unified'
                    else (
                        f'笛卡尔实时 Cartesian RT ({str(values.get("cartesian_solver") or "qp").upper()} · {resp_cn} · {pol_cn})'
                        if values['execution'] == 'cartesian_rt'
                        else ('实时 Forward' if values['execution'] == 'forward' else '轨迹 Trajectory')
                    )
                )
                state_text += (f' · 当前运行：{"仿真 Fake" if values["use_fake_hardware"] else "真机 CAN"} / '
                               f'{arm_label} / {values["control_mode"].upper()} / {exec_text}')
                if values['control_mode'] == 'mit':
                    state_text += ' / RNEA ' + ('开启' if values['enable_forward_effort'] else '关闭')
                state_text += ' / RViz2 ' + ('开启' if values['launch_rviz'] else '关闭')
        if self.state_label.text() != state_text:
            self.state_label.setText(state_text)
        running_control = bool(b.running['control'])
        if self._was_running_control and not running_control and not b.busy:
            # Refresh live kernel CAN status when transitioning out of a run (e.g. Fake -> Real).
            if hasattr(self.page, 'refresh_connections'):
                self.page.refresh_connections()
        self._was_running_control = running_control
        if self.state_label.property('running') is not running_control:
            self.state_label.setProperty('running', running_control)
            self.state_label.style().unpolish(self.state_label)
            self.state_label.style().polish(self.state_label)
        stopping_control = getattr(b, 'stopping', {}).get('control', False)
        starting_control = (b.busy and not running_control and not stopping_control
                            and getattr(b, '_starting_kind', None) in (None, 'control'))
        owned_control = bool(b.running['control'] or b.running['moveit'])
        cur_values = self.values()
        cur_channels = target_can_channels(cur_values)
        self.start_button.setEnabled(
            (b.ready and running_control and not stopping_control) or
            (fresh and not online and not owned_control and not b.busy and not ConsoleRegistry.conflict(
                b, channels=cur_channels, use_fake_hardware=cur_values['use_fake_hardware'])))
        start_text = (
            '正在停止控制栈…' if stopping_control else
            ('停止控制栈' if running_control else
             ('正在启动控制栈…' if starting_control else '启动控制栈')))
        if self.start_button.text() != start_text:
            self.start_button.setText(start_text)
        start_obj = 'dangerButton' if running_control else 'primaryButton'
        if self.start_button.objectName() != start_obj:
            self.start_button.setObjectName(start_obj)
            self.start_button.style().unpolish(self.start_button)
            self.start_button.style().polish(self.start_button)
        start_css = 'color:#b33b43;border-color:#e4b6b6;' if running_control else ''
        if self.start_button.styleSheet() != start_css:
            self.start_button.setStyleSheet(start_css)
        for widget in (self.ui_tier, self.device, self.arm, self.mode, self.execution, self.cartesian_solver,
                       self.cartesian_response_mode, self.cartesian_nonconverged_policy, self.ctc_validation_mode,
                       self.ik_backend, self.rnea, self.launch_rviz, self.gear):
            widget.setEnabled(not b.busy and not running_control)
        if not b.busy and not running_control:
            exec_mode = self.execution.currentData()
            self.ctc_validation_mode.setEnabled(exec_mode in ('unified', 'trajectory'))
            self.cartesian_nonconverged_policy.setEnabled(exec_mode in ('unified', 'cartesian_rt'))
        if hasattr(self, 'modular_toggle'):
            unlocked = not b.busy and not running_control
            self._sync_modular_control_states(unlocked)
            if self.modular_body.isVisible():
                self._update_modular_summary()
        for choices in self.linked_choices:
            choices.sync()
        active_values = (self._running_launch_values or self.values()) if running_control else None
        for choices, key in zip(self.linked_choices[:6],
                                ('use_fake_hardware', 'arm_selection', 'control_mode', 'execution',
                                 'cartesian_solver', 'cartesian_response_mode')):
            if active_values is not None:
                active_idx = choices.combo.findData(active_values.get(key))
                choices.set_active_selection(True, active_index=active_idx)
            else:
                choices.set_active_selection(False)
        if self.options_card.property('running') is not running_control:
            self.options_card.setProperty('running', running_control)
            self.options_card.style().unpolish(self.options_card)
            self.options_card.style().polish(self.options_card)
        if not self.preview_card.isHidden():
            self.update_preview()
        if self.command_help_body.isVisible():
            self.update_command_help()
        modes = b.snapshot.get('modes', {}) if time.monotonic() - self.snapshot_at < 3.5 else {}
        lines = []
        for side, data in modes.items():
            dt = data.get('dt', 0)
            lines.append(side + ' 控制器模式: ' + data['mode'] + ' · 控制周期频率 ' +
                         (f'{1 / dt:.1f} Hz' if dt > 0 else '未知') + '（FPC dt）')
        if not lines and fresh:
            active = [name for name, state in b.snapshot.get('controllers', {}).items() if state == 'active']
            if active:
                lines.append('活动控制器：' + ', '.join(active) + '；当前未取得 FPC 周期诊断。')
        self.actual_label.setText('实际状态：' + ('；'.join(lines) if lines else '尚无新鲜 FPC 运行反馈；不会使用启动选择框充当实测。'))
        prefix = '/' + (self.namespace.strip('/') + '/' if self.namespace.strip('/') else '')
        allowed = {prefix + s + '_' + c for s in ('left','right') for c in (
            'forward_position_controller', 'forward_velocity_controller',
            'mit_joint_trajectory_controller', 'mit_cartesian_trajectory_controller')}
        targets = sorted(n for n in b.nodes if n in allowed) if fresh else []
        current = self.target.currentText()
        if [self.target.itemText(i) for i in range(self.target.count())] != targets:
            blocked = self.target.blockSignals(True)
            try:
                self.target.clear()
                self.target.addItems(targets)
                self.target.setCurrentIndex(max(0, self.target.findText(current)))
            finally:
                self.target.blockSignals(blocked)
            if current != self.target.currentText():
                self.target_changed()
        self.read_button.setEnabled(bool(targets) and self.pending is None and not b.busy)
        self.target.setEnabled(bool(targets) and self.pending is None and not b.busy)
        self.target.setPlaceholderText('未连接 ROS，连接后自动发现控制器' if not b.ready else
            'ROS 发现信息已过期，等待刷新' if not fresh else '未发现可调试的 Forward 控制器')
        has_actual = bool(fresh and self.runtime and self.runtime_target == self.target.currentText() and self.runtime_target)
        self.runtime_empty.setVisible(not has_actual)
        self.runtime_empty.setText(
            '① 连接 ROS 环境 → ② 启动或发现控制栈 → ③ 选择目标控制器并读取实际参数。' if not b.ready else
            'ROS 发现信息已过期，暂时禁止参数操作；等待连接恢复。' if not fresh else
            '未发现可调试的 Forward 控制器。请启动控制栈；CSP + Trajectory 使用 JTC，此页不提供其热写参数。' if not targets else
            '请在上方选择目标控制器，再点击“读取实际参数”。此页仅修改选中手臂；不会写入电机 Flash。')
        self.live_context_label.setVisible(has_actual)
        if self.runtime:
            self.live_scroll.setVisible(has_actual)
            self.runtime.setEnabled(has_actual and self.pending is None and not b.busy)
        dirty = False
        if self.runtime and self.runtime_target:
            try:
                dirty = bool(self.runtime.dirty())
            except Exception:
                pass
        self.apply_button.setEnabled(fresh and dirty and self.pending is None and not b.busy and self.runtime_target == self.target.currentText())
        self.export_runtime_button.setEnabled(fresh and self.runtime_target == self.target.currentText() and self.runtime_target is not None)
        actions = b.snapshot.get('actions', []) if time.monotonic() - self.snapshot_at < 3.5 else []
        ready = online and all(any(a[0].startswith(prefix + s + '_') and a[0].endswith('/follow_joint_trajectory') for a in actions) for s in ('left', 'right'))
        running_moveit = bool(b.running['moveit'])
        stopping_moveit = getattr(b, 'stopping', {}).get('moveit', False)
        starting_moveit = (b.busy and not running_moveit and not stopping_moveit
                           and getattr(b, '_starting_kind', None) in (None, 'moveit'))
        for editor in self.moveit_values.values():
            editor.setEnabled(not running_moveit and not b.busy)
        self.moveit_toggle.setEnabled(
            (b.ready and running_moveit and not stopping_moveit) or (ready and not running_moveit and not b.busy))
        moveit_text = (
            '正在停止 MoveIt…' if stopping_moveit else
            ('停止 MoveIt' if running_moveit else
             ('正在启动 MoveIt…' if starting_moveit else '启动 MoveIt')))
        if self.moveit_toggle.text() != moveit_text:
            self.moveit_toggle.setText(moveit_text)
        moveit_obj = 'dangerButton' if running_moveit else 'primaryButton'
        if self.moveit_toggle.objectName() != moveit_obj:
            self.moveit_toggle.setObjectName(moveit_obj)
            self.moveit_toggle.style().unpolish(self.moveit_toggle)
            self.moveit_toggle.style().polish(self.moveit_toggle)
        moveit_css = 'color:#b33b43;border-color:#e4b6b6;' if running_moveit else ''
        if self.moveit_toggle.styleSheet() != moveit_css:
            self.moveit_toggle.setStyleSheet(moveit_css)
        if b.running['control'] and not ready:
            # The bridge intentionally keeps discovery state only; the
            # selected launch values remain authoritative in this panel while
            # its owned control stack is running.
            mode = str(self.mode.currentData() or '').upper()
            execution = str(self.execution.currentData() or '').lower()
            controller_kind = 'Trajectory/JTC' if execution == 'trajectory' else 'Forward/FPC'
            moveit_state_text = (
                f'当前控制栈为 {controller_kind}' + (f'（{mode}）' if mode else '') +
                '，不是轨迹控制器，无法启动 MoveIt。请在 ROS 控制栈页停止当前控制栈，选择 Trajectory · 轨迹动作后重新启动。')
            moveit_state_css = 'background:#fff4cc;color:#6a4b00;border:1px solid #e3c15b;padding:8px;border-radius:6px;'
        else:
            moveit_state_text = '轨迹 Action 已发现，启动前再次校验控制器/模型。' if ready else '等待当前命名空间双臂轨迹控制器。'
            moveit_state_css = ''
        if self.moveit_state.text() != moveit_state_text:
            self.moveit_state.setText(moveit_state_text)
        if self.moveit_state.styleSheet() != moveit_state_css:
            self.moveit_state.setStyleSheet(moveit_state_css)
        if getattr(self.page, 'current_language', 'zh_CN') == 'en_US':
            for dynamic_widget in (
                self.connect_button, self.state_label, self.start_button,
                self.actual_label, self.runtime_empty, self.backend_label,
                self.exec_hint_label, self.mod_summary_label,
                self.moveit_toggle, self.moveit_state,
            ):
                if dynamic_widget is not None:
                    translate_widget_tree(dynamic_widget, 'en_US', self.page.translations)
        self.changed.emit()
