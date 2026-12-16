"""Local page preferences; these dialogs never access CAN."""
from pathlib import Path
from openarmx_manager.homing.slow_home import HOME_SPEED_DEG_S
from openarmx_manager.ui.i18n import apply_current_language

from PySide6.QtCore import Qt, Signal, QSize
from PySide6.QtGui import QIcon
from PySide6.QtWidgets import (QComboBox, QDialog, QDialogButtonBox, QDoubleSpinBox,
                               QFormLayout, QGroupBox, QLabel, QPushButton, QToolButton, QVBoxLayout,
                               QScrollArea, QWidget, QSizePolicy, QTabWidget)


class SettingsGroupBox(QGroupBox):
    settings_requested = Signal()

    def __init__(self, title, tooltip):
        super().__init__(title)
        self.settings_button = QToolButton(self)
        icon = QIcon.fromTheme('preferences-system')
        if icon.isNull():
            icon = QIcon(str(Path(__file__).parent / 'texture' / 'settings.svg'))
        self.settings_button.setIcon(icon)
        self.settings_button.setIconSize(QSize(17, 17))
        self.settings_button.setFixedSize(24, 22)
        self.settings_button.setAutoRaise(True)
        self.settings_button.setToolTip(tooltip)
        self.settings_button.setAccessibleName(tooltip)
        self.settings_button.clicked.connect(self.settings_requested.emit)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.settings_button.move(self.width() - self.settings_button.width() - 8, 0)
        self.settings_button.raise_()


class ExplanationLabel(QLabel):
    """Keep enough height for wrapped text after width or font changes."""
    def resizeEvent(self, event):
        super().resizeEvent(event)
        needed = self.heightForWidth(self.width())
        if needed > 0 and self.minimumHeight() != needed:
            self.setMinimumHeight(needed)


class HomeSettingsDialog(QDialog):
    def __init__(self, settings, parent=None):
        super().__init__(parent)
        self.setWindowTitle('回零设置')
        self.resize(580, 620)
        self.setMinimumSize(500, 460)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 14, 16, 14)
        layout.setSpacing(10)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QScrollArea.Shape.NoFrame)
        content = QWidget()
        form = QFormLayout(content)
        form.setContentsMargins(2, 2, 8, 2)
        form.setVerticalSpacing(5)
        form.setHorizontalSpacing(14)
        self.mode = QComboBox()
        self.mode.addItem('CSP 位置模式（默认）', 'csp')
        self.mode.addItem('MIT 运控模式', 'mit')
        self.mode.setCurrentIndex(max(0, self.mode.findData(settings.get('home_mode', 'csp'))))
        form.addRow('回零模式', self.mode)
        mode_note = ExplanationLabel('CSP使用电机内部位置/速度环，MIT Kp/Kd不参与。切换前逐轴停止，校验模式及速度限制，以实测位置初始化目标。内部增益和限流保持当前值。')
        mode_note.setWordWrap(True)
        mode_note.setStyleSheet('color:#465565; padding:2px 0 8px 0;')
        form.addRow(mode_note)
        self.kp = QDoubleSpinBox()
        self.kp.setRange(1, 50)
        self.kp.setValue(settings['home_kp'])
        self.kd = QDoubleSpinBox()
        self.kd.setRange(0, 5)
        self.kd.setValue(settings['home_kd'])
        self.speed = QDoubleSpinBox()
        self.speed.setRange(0.5, HOME_SPEED_DEG_S)
        self.speed.setDecimals(1)
        self.speed.setSingleStep(0.5)
        self.speed.setSuffix(' °/s')
        self.speed.setValue(settings.get('home_speed_deg_s', HOME_SPEED_DEG_S))
        self.timeout = QDoubleSpinBox()
        self.timeout.setRange(1, 60)
        self.timeout.setSuffix(' s')
        self.timeout.setValue(settings['home_settle_timeout'])
        for title, field, explanation in (
            ('回零速度上限', self.speed, 'CSP/MIT均适用，范围0.5–10°/s，默认10°/s（原CSP默认5°/s的2倍）。各轴平滑加减速；CSP夹爪保留当前更低限速。加速度仍为5°/s²，短距离不一定达到设定速度。'),
            ('MIT 回零 Kp', self.kp, '仅MIT模式：位置增益，越大纠正位置偏差的力越强，刚度也越高。首秒从不超过10平滑升至设定值。'),
            ('MIT 回零 Kd', self.kd, '仅MIT模式：速度增益，抑制实际速度与参考速度之间的偏差，提供阻尼；过大可能放大速度反馈噪声。'),
            ('到位基础等待', self.timeout, '轨迹结束后保持零位并检查到位，不包含前面的运动时间；未到位轴仍持续收敛时自动延长。连续无进展达到此时间则停止，总等待上限为60秒与此值3倍中的较大值。'),
        ):
            field.setMinimumWidth(180)
            form.addRow(title, field)
            note = ExplanationLabel(explanation)
            note.setWordWrap(True)
            note.setMinimumHeight(42)
            note.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Minimum)
            note.setStyleSheet('color:#465565; padding:2px 0 8px 0;')
            form.addRow(note)
        self.mode.currentIndexChanged.connect(self._update_mode)
        self._update_mode()
        scroll.setWidget(content)
        layout.addWidget(scroll, 1)
        note = ExplanationLabel('到位要求：各轴距零≤1°且连续稳定0.5秒。CSP按所选速度临时设置运行限速并读回校验，不写Flash。回零完成或手动停止后，全部电机失能并核验。\n确定后用于下一次回零；不会立即启动运动或修改机械零点。')
        note.setWordWrap(True)
        note.setMinimumHeight(48)
        note.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Minimum)
        note.setStyleSheet('color:#334455; padding:4px 0;')
        layout.addWidget(note)
        self.buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel)
        self.buttons.button(QDialogButtonBox.StandardButton.Ok).setText('确定')
        self.buttons.button(QDialogButtonBox.StandardButton.Cancel).setText('取消')
        self.buttons.setMinimumHeight(38)
        self.buttons.accepted.connect(self.accept)
        self.buttons.rejected.connect(self.reject)
        layout.addWidget(self.buttons)
        apply_current_language(self)

    def _update_mode(self):
        use_mit = self.mode.currentData() == 'mit'
        self.kp.setEnabled(use_mit)
        self.kd.setEnabled(use_mit)

    def settings(self):
        return {'home_mode': self.mode.currentData(), 'home_kp': self.kp.value(), 'home_kd': self.kd.value(),
                'home_speed_deg_s': self.speed.value(),
                'home_settle_timeout': self.timeout.value()}


class MonitorSettingsPanel(QWidget):
    def __init__(self, position_unit, velocity_unit='deg', parent=None):
        super().__init__(parent)
        layout = QVBoxLayout(self)
        form = QFormLayout()
        self.position_unit = QComboBox()
        self.position_unit.addItem('度 (°)', 'deg')
        self.position_unit.addItem('弧度 (rad)', 'rad')
        self.position_unit.setCurrentIndex(max(0, self.position_unit.findData(position_unit)))
        self.velocity_unit = QComboBox()
        self.velocity_unit.addItem('度每秒 (°/s)', 'deg')
        self.velocity_unit.addItem('弧度每秒 (rad/s)', 'rad')
        self.velocity_unit.setCurrentIndex(max(0, self.velocity_unit.findData(velocity_unit)))
        form.addRow('位置单位', self.position_unit)
        form.addRow('速度单位', self.velocity_unit)
        layout.addLayout(form)
        note = ExplanationLabel('仅改变表格显示单位，已有读数在确定后立即转换；不改变控制指令。\n设置只作用于当前页面，不访问CAN。')
        note.setWordWrap(True)
        note.setMinimumHeight(48)
        note.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Minimum)
        note.setStyleSheet('color:#465565; padding-top:8px;')
        layout.addWidget(note)
        layout.addStretch()


class MonitorSettingsDialog(QDialog):
    def __init__(self, position_unit, velocity_unit='deg', parent=None):
        super().__init__(parent)
        self.setWindowTitle('电机监控设置')
        self.resize(480, 280)
        self.setMinimumSize(440, 250)
        layout = QVBoxLayout(self)
        panel = MonitorSettingsPanel(position_unit, velocity_unit, self)
        self.position_unit, self.velocity_unit = panel.position_unit, panel.velocity_unit
        layout.addWidget(panel)
        self.buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel)
        self.buttons.button(QDialogButtonBox.StandardButton.Ok).setText('确定')
        self.buttons.button(QDialogButtonBox.StandardButton.Cancel).setText('取消')
        self.buttons.setMinimumHeight(38)
        self.buttons.accepted.connect(self.accept)
        self.buttons.rejected.connect(self.reject)
        layout.addWidget(self.buttons)
        apply_current_language(self)


class MaintenanceSettingsDialog(HomeSettingsDialog):
    """One settings window for homing, monitor units, and motor parameters."""

    motor_parameters_requested = Signal()

    def __init__(self, settings, position_unit, velocity_unit='deg', parent=None,
                 parameter_editor=None):
        super().__init__(settings, parent)
        self.setWindowTitle('电机维护设置')
        self.resize(1360, 780)
        self.setMinimumSize(1120, 660)
        layout = self.layout()
        home_scroll = layout.takeAt(0).widget()
        home_note = layout.takeAt(0).widget()
        home_page = QWidget()
        home_layout = QVBoxLayout(home_page)
        home_layout.setContentsMargins(0, 0, 0, 0)
        home_layout.addWidget(home_scroll, 1)
        home_layout.addWidget(home_note)
        monitor_page = MonitorSettingsPanel(position_unit, velocity_unit)
        self.position_unit = monitor_page.position_unit
        self.velocity_unit = monitor_page.velocity_unit
        self.tabs = QTabWidget()
        self.tabs.addTab(home_page, '回零设置')
        self.tabs.addTab(monitor_page, '监控单位')
        parameter_page = QWidget()
        parameter_layout = QVBoxLayout(parameter_page)
        parameter_layout.setContentsMargins(14, 12, 14, 12)
        parameter_layout.setSpacing(8)
        parameter_title = QLabel('电机内部参数')
        parameter_title.setObjectName('pageTitle')
        parameter_layout.addWidget(parameter_title)
        parameter_note = ExplanationLabel(
            '在此直接读取和编辑 J1–J8 的电机参数。表格复用当前机器人 CAN 连接；'
            '写入前请停止运动并确认机械臂处于安全状态。'
        )
        parameter_note.setWordWrap(True)
        parameter_note.setStyleSheet('color:#465565; padding:0 0 4px 0;')
        parameter_layout.addWidget(parameter_note)
        self.parameter_editor = parameter_editor
        self.parameter_layout = parameter_layout
        self.parameter_placeholder = None
        if parameter_editor is not None:
            # QDialog is also a QWidget; turn the legacy editor into an
            # embedded page so it cannot open as a second top-level window.
            parameter_editor.setWindowFlags(Qt.WindowType.Widget)
            parameter_editor.setParent(parameter_page)
            parameter_editor.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
            parameter_layout.addWidget(parameter_editor, 1)
            parameter_editor.show()
        else:
            empty = QLabel('连接机器人后，电机参数表格会显示在这里。')
            empty.setObjectName('deviceMuted')
            empty.setWordWrap(True)
            parameter_layout.addWidget(empty, 1)
            self.parameter_placeholder = empty
        self.tabs.addTab(parameter_page, '电机参数')
        layout.insertWidget(0, self.tabs, 1)
        apply_current_language(self)

    def set_parameter_editor(self, editor):
        if editor is None or self.parameter_editor is not None:
            return False
        if self.parameter_placeholder is not None:
            self.parameter_layout.removeWidget(self.parameter_placeholder)
            self.parameter_placeholder.deleteLater()
            self.parameter_placeholder = None
        editor.setWindowFlags(Qt.WindowType.Widget)
        editor.setParent(self.tabs.widget(2))
        editor.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.parameter_layout.addWidget(editor, 1)
        editor.show()
        self.parameter_editor = editor
        return True

    def _request_motor_parameters(self):
        # Kept as a compatibility signal for older integrations. New UI uses
        # the embedded table and does not expose a separate editor button.
        self.motor_parameters_requested.emit()
        self.accept()
