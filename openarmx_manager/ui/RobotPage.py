#!/usr/bin/env python
# -*- coding: utf-8 -*-

# Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
#
# Copyright (c) 2026 Tianjin Oribot Intelligent Robot Co., Ltd.
# https://www.openarmx.com
#
# This work is licensed under the Creative Commons Attribution-NonCommercial-ShareAlike
# 4.0 International License (CC BY-NC-SA 4.0).
#
# To view a copy of this license, visit:
# http://creativecommons.org/licenses/by-nc-sa/4.0/
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND.


'''
@File    :   RobotPage.py
@Time    :   2026/01/05 18:46:36
@Author  :   Wei Lindong 
@Desc    :   单个机器人控制页面
'''



import os
import math
import yaml
import time
import uuid
from pathlib import Path
from PySide6.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QGroupBox,
                               QPushButton, QPlainTextEdit, QLabel, QTableView, QGridLayout, QHeaderView, QMessageBox, QDialog,
                               QListWidget, QListWidgetItem, QStackedWidget, QSplitter, QFrame, QFileDialog, QApplication, QComboBox, QInputDialog, QStyle, QAbstractItemView,
                               QScrollArea, QToolButton, QSizePolicy, QStyledItemDelegate)
from PySide6.QtCore import Qt, Signal, QTimer, QSize, QEvent
from PySide6.QtGui import QTextCursor, QColor, QStandardItemModel
from datetime import datetime

from openarmx_manager.ui.RobotPageSettings import SettingsGroupBox, MaintenanceSettingsDialog
from openarmx_manager.ui.RobotWorker import RobotWorker
from openarmx_manager.homing.slow_home import HOME_SPEED_DEG_S
from openarmx_manager.ui.RosLaunchStopWorker import RosLaunchStopWorker
from openarmx_manager.ui.SingleMotorTestDialog import SingleMotorTestDialog
from openarmx_manager.ui.MotorParameterDialog import MotorParameterDialog
import openarmx_arm_driver
from openarmx_manager.config.config_manager import ConfigManager
from openarmx_arm_driver import Robot
from openarmx_manager.utils.ros_control_interlock import (control_interlock_state, InterlockedBus,
                                         interlock_notice, find_openarmx_launches)
from openarmx_manager.ui.console_style import apply_pointing_hand_cursors, flash_button_text
from openarmx_manager.ui.i18n import normalize_language, translate_key, translate_widget_tree

_REAL_FIND_OPENARMX_LAUNCHES = find_openarmx_launches


class StatusHighlightDelegate(QStyledItemDelegate):
    """Keep warning colors visible even when the application uses a Qt stylesheet."""

    def paint(self, painter, option, index):
        background = index.data(Qt.ItemDataRole.BackgroundRole)
        if background is None:
            super().paint(painter, option, index)
            return
        painter.save()
        painter.setClipRect(option.rect)
        painter.fillRect(option.rect, background)
        painter.setFont(option.font)
        painter.setPen(index.data(Qt.ItemDataRole.ForegroundRole) or QColor('#20334e'))
        rect = option.rect.adjusted(7, 0, -7, -1)
        text = option.fontMetrics.elidedText(str(index.data() or ''), Qt.TextElideMode.ElideRight, rect.width())
        painter.drawText(rect, Qt.AlignmentFlag.AlignCenter, text)
        painter.setPen(QColor('#e5eaf2'))
        painter.drawLine(option.rect.bottomLeft(), option.rect.bottomRight())
        painter.restore()


class RobotPage(QWidget):
    """单个机器人控制页面"""

    # 信号
    log_signal = Signal(str, str)  # 日志信号 (message, level)
    status_changed = Signal(str)  # 状态改变信号
    can_action_requested = Signal(str)

    def __init__(self, robot_name: str, right_channel: str, left_channel: str, config_manager: ConfigManager, robot_index: int = None, use_default_name: bool = False, parent=None):
        """初始化机器人控制页面

        Args:
            robot_name: 机器人名称
            right_channel: 右臂CAN通道
            left_channel: 左臂CAN通道
            config_manager: 配置管理器
            robot_index: 机器人编号（用于默认名称）
            use_default_name: 是否使用默认名称
            parent: 父窗口
        """
        super().__init__(parent)

        self.robot_name = robot_name
        self.robot_id = uuid.uuid4().hex
        self._status_feedback = {}
        self._log_entries = []
        self.right_channel = right_channel
        self.left_channel = left_channel
        self.robot_index = robot_index
        self.use_default_name = use_default_name
        self.worker = None  # RobotWorker实例
        self._home_stop_requested = False
        self.launch_stop_worker = None
        self.parameter_dialog = None
        self.maintenance_settings_dialog = None
        self.single_motor_dialog = None
        self._page_enabled = False
        self._last_diag_poll = 0.0
        self._sidebar_compact = None
        self.robot = None
        self._continuous_status_active = False
        self._continuous_last_ok = None

        # Each arm owns a fixed ID 1–8 table; feedback never changes row order.
        self.status_models = {}
        self.status_tables = {}
        self._status_raw = {}
        self.home_settings = {'home_mode': 'csp', 'home_kp': 50.0, 'home_kd': 1.0,
                              'home_speed_deg_s': HOME_SPEED_DEG_S, 'home_settle_timeout': 15.0}
        self.position_unit = 'deg'
        self.velocity_unit = 'deg'

        # 翻译系统
        self.config_manager = config_manager
        self.current_language = normalize_language(self.config_manager.get_language())
        self.translations = self.load_translations()

        # 先创建UI（因为Robot初始化时会产生日志）
        self.setup_ui()

        # 创建Robot实例（只创建一次，后续重复使用）
        # Open CAN lazily after checking ownership; creating a page must not
        # reconfigure interfaces or touch motors owned by ROS2.
        self.interlock_timer = QTimer(self)
        self.interlock_timer.setInterval(1500)
        self.interlock_timer.timeout.connect(self._on_interlock_timer)
        self.interlock_timer.start()
        self.continuous_status_timer = QTimer(self)
        self.continuous_status_timer.setInterval(500)
        self.continuous_status_timer.timeout.connect(self._poll_continuous_motor_status)
        if self.current_language == 'en_US':
            self.update_ui_texts()
        else:
            self._refresh_control_interlock()

        self.log(self.tr("robot_page_created").format(
            robot_name=robot_name,
            right_channel=right_channel,
            left_channel=left_channel
        ), "INFO")

    def load_translations(self):
        """加载翻译文件"""
        translations_file = Path(__file__).parent / 'translations.yaml'
        try:
            with open(translations_file, 'r', encoding='utf-8') as f:
                return yaml.safe_load(f)
        except Exception as e:
            print(f"加载翻译文件失败: {e}")
            return {}

    def tr(self, key):
        """翻译文本"""
        return translate_key(self.translations, self.current_language, key)

    def update_ui_texts(self):
        """更新界面文本（用于语言切换）"""
        # 重新加载当前语言
        self.current_language = self.config_manager.get_language()

        # 如果使用默认名称，重新生成翻译后的名称
        if self.use_default_name and self.robot_index is not None:
            self.robot_name = self.tr("robot_add_default_name").format(number=self.robot_index)

        # 更新机器人信息标签
        if hasattr(self, 'info_label'):
            self.info_label.setText(f'<b>{self.robot_name}</b><br>{self.tr("arm_channels_short").format(right=self.right_channel, left=self.left_channel)}')

        # 更新电机控制组
        if hasattr(self, 'motor_control_group'):
            self.motor_control_group.setTitle(self.tr("motor_control_group"))
        if hasattr(self, 'btn_enable_all'):
            self.btn_enable_all.setText(self.tr("enable_all"))
        if hasattr(self, 'btn_disable_all'):
            self.btn_disable_all.setText(self.tr("disable_all"))
        if hasattr(self, 'btn_go_home'):
            self.btn_go_home.setText(self.tr("go_home"))
        if hasattr(self, 'btn_set_zero'):
            self.btn_set_zero.setText(self.tr("set_zero"))
        if hasattr(self, 'btn_test_single'):
            self.btn_test_single.setText(self.tr("test_single"))
        if hasattr(self, 'btn_test_all'):
            self.btn_test_all.setText(self.tr("test_all"))

        # 更新电机监控组
        if hasattr(self, 'motor_monitor_group'):
            self.motor_monitor_group.setTitle(self.tr("motor_monitor_group"))
        if hasattr(self, 'btn_check_status'):
            self.btn_check_status.setText(self.tr("check_status"))
        if hasattr(self, 'btn_continuous_status'):
            self.btn_continuous_status.setText(
                self.tr("stop_continuous_status") if self._continuous_status_active else self.tr("continuous_status")
            )

        # 更新输出栏组
        if hasattr(self, 'output_group'):
            self.output_group.setTitle(self.tr("robot_page_output_group"))
        if hasattr(self, 'navigation'):
            for index, key in enumerate(self._navigation_keys):
                self.navigation.item(index).setText('' if self.width() < 980 else self.tr(key))
                self.navigation.item(index).setToolTip(self.tr(key))
            cur_row = self.navigation.currentRow()
            if hasattr(self, 'context_label') and cur_row >= 0:
                self.context_label.setText(
                    self.navigation.item(cur_row).toolTip()
                    + f'     {self.tr("right_arm")} {self.right_channel} · {self.tr("left_arm")} {self.left_channel}'
                )
        if hasattr(self, 'maintenance_heading_label'):
            self.maintenance_heading_label.setText(self.tr('console_maintenance'))
            self.maintenance_subtitle_label.setText(self.tr('maintenance_joint_count'))
            self.motor_status_heading.setText(self.tr('motor_status_heading'))
            self.motor_status_legend.setText(self.tr('motor_status_legend'))
            for side, name_key in ((1, 'left_arm'), (0, 'right_arm')):
                self.arm_title_labels[side].setText(self.tr(name_key))
                self.status_models[side].setHorizontalHeaderLabels([
                    self.tr('motor_id'), self.tr('position_deg'),
                    self.tr('temperature_c'), self.tr('status')])
        if hasattr(self, 'log_toggle'):
            expanded = self.log_toggle.isChecked()
            self.log_toggle.setText(('▾ ' if expanded else '▸ ') + self.tr('console_logs'))
            prev_filter = self.log_filter.currentIndex()
            self.log_filter.blockSignals(True)
            self.log_filter.clear()
            self.log_filter.addItems([self.tr(key) for key in
                ('log_filter_all', 'console_maintenance', 'console_ros', 'log_filter_warnings')])
            if 0 <= prev_filter < self.log_filter.count():
                self.log_filter.setCurrentIndex(prev_filter)
            self.log_filter.blockSignals(False)
            for button, key in zip(self.log_action_buttons, ('log_copy', 'log_save')):
                button.setProperty('_flash_orig_text', None)
                button.setText(self.tr(key))
        if hasattr(self, 'refresh_connections_button'):
            self.refresh_connections_button.setProperty('_flash_orig_text', None)
            self.refresh_connections_button.setText('Refresh status' if self.current_language == 'en_US' else '刷新状态')
        if hasattr(self, 'motor_parameters_button'):
            self.motor_parameters_button.setText('' if self.width() < 980 else self.tr('console_motor_parameters'))
            self.motor_parameters_button.setToolTip(self.tr('console_motor_parameters'))
        if hasattr(self, 'can_buttons'):
            for operation, key in (('start', 'start_can'), ('stop', 'stop_can'), ('check', 'check_can')):
                self.can_buttons[operation].setProperty('_flash_orig_text', None)
                self.can_buttons[operation].setText(self.tr(key))
        if hasattr(self, 'ros_console'):
            self._refresh_control_interlock()
            if hasattr(self.ros_console, 'retranslate_ui'):
                self.ros_console.retranslate_ui()
        if hasattr(self, 'diagnostics_title'):
            self.diagnostics_title.setText(self.tr('console_diagnostics'))
            self.diagnostics_note.setText(self.tr('diagnostics_process_note'))
            self.diagnostics_refresh_button.setProperty('_flash_orig_text', None)
            self.diagnostics_refresh_button.setText(self.tr('diagnostics_rescan'))
            self.diagnostics_stop_button.setText(self.tr('diagnostics_stop_selected'))
            self.refresh_diagnostics_processes()
        if hasattr(self, 'vr_panel'):
            self.vr_panel.refresh()
        if hasattr(self, 'device_page'):
            self.refresh_connections()
        for side in (0, 1):
            model = self.status_models.get(side)
            if model is None:
                continue
            for motor_id in range(1, 9):
                entry = self._status_feedback.get((side, motor_id))
                if entry is None:
                    self.update_motor_status(side, motor_id, {'available': False, 'pending': True})
                else:
                    self.update_motor_status(side, motor_id, entry[0])
        translate_widget_tree(self, self.current_language, self.translations)

    def _flash_button(self, button, flash_text: str, duration_ms: int = 900):
        flash_button_text(button, flash_text, duration_ms)

    def _create_robot_instance(self):
        """创建Robot实例

        Returns:
            Robot: 机器人实例
        """
        # 获取密码
        password = None
        if self.config_manager:
            password = self.config_manager.get_sudo_password()

        # 创建Robot实例，传入密码和log回调
        if password:
            robot = Robot(
                right_can_channel=self.right_channel,
                left_can_channel=self.left_channel,
                password=password,
                auto_enable_can=False,
                log=self._robot_log
            )
        else:
            robot = Robot(
                right_can_channel=self.right_channel,
                left_can_channel=self.left_channel,
                auto_enable_can=False,
                log=self._robot_log
            )

        return robot

    def _robot_log(self, message, level='INFO'):
        """Robot日志回调函数"""
        self.log(message, level)

    def setup_ui(self):
        """设置UI - 左右布局"""
        from openarmx_manager.ui.console_style import line_icon
        main_layout = QVBoxLayout()
        main_layout.setContentsMargins(0, 0, 0, 0)
        main_layout.setSpacing(0)
        self.workspace_splitter = QSplitter(Qt.Orientation.Vertical)
        workspace = QWidget()
        content_layout = QHBoxLayout(workspace)
        content_layout.setContentsMargins(0, 0, 0, 0)
        content_layout.setSpacing(0)
        self.sidebar = QWidget()
        self.sidebar.setObjectName('consoleSidebar')
        self.sidebar.setFixedWidth(224)
        sidebar_layout = QVBoxLayout(self.sidebar)
        sidebar_layout.setContentsMargins(12, 0, 12, 8)
        sidebar_layout.setSpacing(8)
        self.info_label = QLabel(f'<b>{self.robot_name}</b><br>{self.tr("arm_channels_short").format(right=self.right_channel, left=self.left_channel)}')
        self.info_label.setObjectName('robotIdentity')
        sidebar_layout.addWidget(self.info_label)
        self.navigation = QListWidget()
        self.navigation.setObjectName('consoleNavigation')
        self.navigation.setIconSize(QSize(21, 21))
        self.navigation.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self._navigation_keys = ('console_devices', 'console_maintenance', 'console_ros', 'console_moveit', 'console_vr', 'console_diagnostics')
        self.navigation.addItems([self.tr(k) for k in self._navigation_keys])
        for index, name in enumerate(('overview', 'motor', 'power', 'moveit', 'vr', 'diagnostic')):
            self.navigation.item(index).setIcon(line_icon(name))
            self.navigation.item(index).setToolTip(self.tr(self._navigation_keys[index]))
        sidebar_layout.addWidget(self.navigation, 1)
        # Keep the old attribute as a hidden compatibility entry point for
        # integrations that trigger parameter editing programmatically. The
        # visible entry now lives in the maintenance settings dialog.
        self.motor_parameters_button = QPushButton(self.tr('console_motor_parameters'), self.sidebar)
        self.motor_parameters_button.setObjectName('sidebarParametersButton')
        self.motor_parameters_button.setIcon(line_icon('gear'))
        self.motor_parameters_button.setIconSize(QSize(21, 21))
        self.motor_parameters_button.setToolTip(self.tr('console_motor_parameters'))
        self.motor_parameters_button.clicked.connect(self.on_motor_parameters)
        self.motor_parameters_button.hide()
        work = QWidget()
        work.setObjectName('workspaceBody')
        work_layout = QVBoxLayout(work)
        work_layout.setContentsMargins(24, 5, 24, 15)
        work_layout.setSpacing(14)
        self.context_label = QLabel(self.tr('maintenance_context_pending'))
        self.context_label.setObjectName('contextStrip')
        work_layout.addWidget(self.context_label)
        self.interlock_banner = QWidget()
        self.interlock_banner.setObjectName('interlockBanner')
        banner_layout = QHBoxLayout(self.interlock_banner)
        banner_layout.setContentsMargins(14, 12, 14, 12)
        self.interlock_label = QLabel()
        self.interlock_label.setWordWrap(True)
        banner_layout.addWidget(self.interlock_label, 1)
        self.btn_stop_ros_launch = QPushButton('停止 ROS2 Launch')
        self.btn_stop_ros_launch.setObjectName('dangerButton')
        self.btn_stop_ros_launch.setMinimumWidth(155)
        self.btn_stop_ros_launch.clicked.connect(self.on_stop_ros_launch)
        banner_layout.addWidget(self.btn_stop_ros_launch)
        work_layout.addWidget(self.interlock_banner)
        self.stack = QStackedWidget()
        work_layout.addWidget(self.stack, 1)
        # Reserve a footer row so transient task messages never resize the
        # controls or motor tables. Safety warnings keep their existing banner.
        self.task_status_label = QLabel()
        self.task_status_label.setObjectName('deviceMuted')
        self.task_status_label.setAccessibleName('当前任务状态')
        self.task_status_label.setTextFormat(Qt.TextFormat.PlainText)
        self.task_status_label.setFixedHeight(32)
        self.task_status_label.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)
        self.task_status_label.hide()
        work_layout.addWidget(self.task_status_label)
        self.device_page = QScrollArea()
        self.device_page.setObjectName('deviceConnections')
        self.device_page.setWidgetResizable(True)
        self.device_page.setFrameShape(QFrame.Shape.NoFrame)
        self.device_page.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        device_content = QWidget()
        self.device_page.setWidget(device_content)
        device_layout = QVBoxLayout(device_content)
        device_layout.setContentsMargins(4, 8, 4, 12)
        device_layout.setSpacing(18)
        header_row = QHBoxLayout()
        header_text = QVBoxLayout()
        header_text.setSpacing(4)
        title = QLabel('设备与连接')
        title.setObjectName('pageTitle')
        header_text.addWidget(title)
        subtitle = QLabel('查看双臂 CAN 接口状态，并执行接口级操作')
        subtitle.setObjectName('pageSubtitle')
        header_text.addWidget(subtitle)
        header_row.addLayout(header_text, 1)
        self.refresh_connections_button = QPushButton('刷新状态')
        self.refresh_connections_button.setIcon(line_icon('refresh'))
        self.refresh_connections_button.setToolTip('只读刷新当前机器人左右臂绑定的 CAN 接口状态。')
        self.refresh_connections_button.clicked.connect(self._on_refresh_connections_clicked)
        header_row.addWidget(self.refresh_connections_button, 0, Qt.AlignmentFlag.AlignTop)
        device_layout.addLayout(header_row)
        status_row = QHBoxLayout()
        self.connection_badge = QLabel('状态待检查')
        self.connection_badge.setObjectName('statusBadge')
        status_row.addWidget(self.connection_badge)
        status_row.addStretch()
        self.connection_checked_at = QLabel('尚未检查')
        self.connection_checked_at.setObjectName('deviceMuted')
        status_row.addWidget(self.connection_checked_at)
        device_layout.addLayout(status_row)
        self.connection_summary = QLabel()
        self.connection_summary.setParent(device_content)
        self.connection_summary.setVisible(False)
        self.can_status_labels = {}
        self.can_cards = []
        self.connection_cards_layout = cards = QGridLayout()
        cards.setHorizontalSpacing(14)
        cards.setVerticalSpacing(14)
        for column, (side, label, channel) in enumerate((('right', '右臂', self.right_channel), ('left', '左臂', self.left_channel))):
            card = QFrame()
            card.setObjectName('canStatusCard')
            card_layout = QVBoxLayout(card)
            card_layout.setContentsMargins(18, 16, 18, 16)
            card_layout.setSpacing(8)
            card_header = QHBoxLayout()
            side_label = QLabel(label)
            side_label.setObjectName('cardTitle')
            channel_label = QLabel(channel)
            channel_label.setObjectName('channelPill')
            channel_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
            card_header.addWidget(side_label)
            card_header.addStretch()
            card_header.addWidget(channel_label)
            card_layout.addLayout(card_header)
            state = QLabel('尚未检查')
            state.setObjectName('canStateValue')
            state.setMinimumHeight(40)
            card_layout.addWidget(state)
            detail = QLabel('点击“检查状态”读取接口状态')
            detail.setObjectName('cardDetail')
            detail.setWordWrap(True)
            card_layout.addWidget(detail)
            divider = QFrame()
            divider.setObjectName('deviceDivider')
            divider.setFixedHeight(1)
            card_layout.addWidget(divider)
            metrics = QLabel('波特率 —  ·  CAN 错误 —')
            metrics.setObjectName('cardDetail')
            metrics.setWordWrap(True)
            card_layout.addWidget(metrics)
            cards.addWidget(card, 0, column)
            self.can_cards.append(card)
            self.can_status_labels[side] = (state, detail, metrics)
        device_layout.addLayout(cards)
        host_can_box = QFrame()
        host_can_box.setObjectName('hostCanCard')
        host_can_box.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Minimum)
        self.host_can_box = host_can_box
        host_can_layout = QVBoxLayout(host_can_box)
        host_can_layout.setContentsMargins(18, 14, 18, 16)
        host_can_layout.setSpacing(10)
        host_can_header = QHBoxLayout()
        self.host_can_title = QLabel('本机全部已发现 CAN 接口')
        self.host_can_title.setObjectName('cardTitle')
        host_can_header.addWidget(self.host_can_title)
        host_can_header.addStretch()
        self.host_can_count_badge = QLabel('待检测')
        self.host_can_count_badge.setObjectName('channelPill')
        host_can_header.addWidget(self.host_can_count_badge)
        host_can_layout.addLayout(host_can_header)
        self.host_can_hint = QLabel('接入多个 CAN 盒时，此处自动列出本机全部 can* 通道、链路状态及所属机器人/模块绑定。')
        self.host_can_hint.setObjectName('deviceMuted')
        self.host_can_hint.setWordWrap(True)
        host_can_layout.addWidget(self.host_can_hint)
        self.host_can_grid = QGridLayout()
        self.host_can_grid.setHorizontalSpacing(10)
        self.host_can_grid.setVerticalSpacing(10)
        host_can_layout.addLayout(self.host_can_grid)
        self._host_can_items = []
        device_layout.addWidget(host_can_box)
        operation_box = QFrame()
        operation_box.setObjectName('deviceOperations')
        operation_layout = QVBoxLayout(operation_box)
        operation_layout.setContentsMargins(18, 16, 18, 18)
        operation_layout.setSpacing(12)
        operation_title = QLabel('CAN 接口管理')
        operation_title.setObjectName('cardTitle')
        operation_layout.addWidget(operation_title)
        scope = QLabel('作用范围：本机全部真实 CAN 接口，包含其他机器人绑定的接口。')
        scope.setObjectName('deviceScope')
        scope.setWordWrap(True)
        operation_layout.addWidget(scope)
        can_row = QHBoxLayout()
        can_row.setSpacing(10)
        self.can_buttons = {}
        for operation, key in (('start', 'start_can'), ('stop', 'stop_can'), ('check', 'check_can')):
            button = QPushButton(self.tr(key))
            button.setIcon(line_icon('diagnostic' if operation == 'check' else 'power', '#ffffff' if operation == 'start' else '#61718c'))
            if operation in ('start', 'stop'):
                button.setObjectName('primaryButton' if operation == 'start' else 'dangerButton')
            button.clicked.connect(lambda _checked=False, op=operation: self.can_action_requested.emit(op))
            self.can_buttons[operation] = button
            can_row.addWidget(button)
        can_row.addStretch()
        operation_layout.addLayout(can_row)
        lock_note = QLabel('真机控制栈占用接口时，启用和禁用操作自动锁定；可将鼠标移到按钮查看原因。')
        lock_note.setObjectName('deviceMuted')
        lock_note.setWordWrap(True)
        operation_layout.addWidget(lock_note)
        device_layout.addWidget(operation_box)
        note_box = QFrame()
        note_box.setObjectName('deviceNote')
        note_layout = QVBoxLayout(note_box)
        note_layout.setContentsMargins(16, 12, 16, 12)
        self.connection_help_toggle = QToolButton()
        self.connection_help_toggle.setObjectName('deviceHelpToggle')
        self.connection_help_toggle.setText('连接与使用说明')
        self.connection_help_toggle.setCheckable(True)
        self.connection_help_toggle.setArrowType(Qt.ArrowType.RightArrow)
        self.connection_help_toggle.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        self.connection_help_toggle.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        note_layout.addWidget(self.connection_help_toggle)
        self.connection_help = QLabel('接口 UP 仅表示系统接口已启用，不代表 J1–J8 已有电机反馈；请到“电机维护”检查。\n机器人添加、自动配对与手工配对位于顶部“机器人”菜单；每个机器人独立绑定左右 CAN。\n电机内部参数位于“电机维护”页面右上角齿轮的“电机参数”选项卡；ROS 功能需要在“ROS 控制栈”页单独连接环境。\n打开此页和刷新状态只检查接口，不会连接电机或发送使能、运动指令。')
        self.connection_help.setObjectName('cardDetail')
        self.connection_help.setWordWrap(True)
        self.connection_help.setVisible(False)
        self.connection_help_toggle.toggled.connect(self._toggle_connection_help)
        note_layout.addWidget(self.connection_help)
        device_layout.addWidget(note_box)
        device_layout.addStretch()
        self.device_page.viewport().installEventFilter(self)
        self.stack.addWidget(self.device_page)
        maintenance = QWidget()
        maintenance.setObjectName('maintenanceContent')
        maintenance.setStyleSheet('QWidget#maintenanceContent{background:#f3f5fa;}')
        maintenance_layout = QVBoxLayout(maintenance)
        maintenance_layout.setContentsMargins(0, 0, 0, 0)
        heading = QLabel(self.tr('console_maintenance'))
        self.maintenance_heading_label = heading
        heading.setObjectName('pageTitle')
        maintenance_heading = QHBoxLayout()
        maintenance_heading.addWidget(heading)
        maintenance_heading.addStretch()
        subtitle = QLabel(self.tr('maintenance_joint_count'))
        self.maintenance_subtitle_label = subtitle
        subtitle.setObjectName('deviceMuted')
        maintenance_heading.addWidget(subtitle)
        maintenance_layout.addLayout(maintenance_heading)
        maintenance_layout.setSpacing(10)
        maintenance_layout.addWidget(self.create_motor_control_group())
        maintenance_layout.addWidget(self.create_motor_monitor_group(), 1)
        self.maintenance_page = QScrollArea()
        self.maintenance_page.setWidgetResizable(True)
        self.maintenance_page.setFrameShape(QFrame.Shape.NoFrame)
        self.maintenance_page.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.maintenance_page.setWidget(maintenance)
        self.maintenance_page.viewport().installEventFilter(self)
        self.stack.addWidget(self.maintenance_page)
        from openarmx_manager.ui.RosConsolePanel import RosConsolePanel
        self.ros_console = RosConsolePanel(self)
        self.stack.addWidget(self.ros_console)
        self.stack.addWidget(self.ros_console.moveit_widget)
        from openarmx_manager.ui.VrPipelinePanel import VrPipelinePanel
        self.vr_panel = VrPipelinePanel(self.ros_console, 'bridge')
        self.stack.addWidget(self.vr_panel)
        diagnostic = QWidget()
        diag_layout = QVBoxLayout(diagnostic)
        diag_layout.setContentsMargins(4, 8, 4, 12)
        diag_layout.setSpacing(10)
        self.diagnostics_title = QLabel(self.tr('console_diagnostics'))
        self.diagnostics_title.setObjectName('pageTitle')
        diag_layout.addWidget(self.diagnostics_title)
        self.diagnostics_note = QLabel(self.tr('diagnostics_process_note'))
        self.diagnostics_note.setObjectName('deviceMuted')
        self.diagnostics_note.setWordWrap(True)
        diag_layout.addWidget(self.diagnostics_note)
        diagnostics_toolbar = QHBoxLayout()
        self.diagnostics_refresh_button = QPushButton(self.tr('diagnostics_rescan'))
        self.diagnostics_refresh_button.setObjectName('softButton')
        self.diagnostics_refresh_button.clicked.connect(self.on_scan_ros_processes)
        self.diagnostics_stop_button = QPushButton(self.tr('diagnostics_stop_selected'))
        self.diagnostics_stop_button.setObjectName('dangerButton')
        self.diagnostics_stop_button.clicked.connect(self.on_stop_selected_ros_processes)
        diagnostics_toolbar.addWidget(self.diagnostics_refresh_button)
        diagnostics_toolbar.addWidget(self.diagnostics_stop_button)
        diagnostics_toolbar.addStretch()
        diag_layout.addLayout(diagnostics_toolbar)
        self.diagnostics_process_list = QListWidget()
        self.diagnostics_process_list.setObjectName('diagnosticsProcessList')
        self.diagnostics_process_list.setSelectionMode(QAbstractItemView.SelectionMode.ExtendedSelection)
        self.diagnostics_process_list.setMinimumHeight(76)
        self.diagnostics_process_list.setMaximumHeight(150)
        self.diagnostics_process_list.itemSelectionChanged.connect(self._update_diagnostics_stop_button)
        diag_layout.addWidget(self.diagnostics_process_list)
        self.diagnostics_text = QPlainTextEdit()
        self.diagnostics_text.setReadOnly(True)
        diag_layout.addWidget(self.diagnostics_text)
        self.stack.addWidget(diagnostic)
        self.navigation.currentRowChanged.connect(self.stack.setCurrentIndex)
        self.navigation.currentRowChanged.connect(self._navigation_changed)
        self.navigation.setCurrentRow(1)
        content_layout.addWidget(self.sidebar)
        content_layout.addWidget(work, 1)
        self.workspace_splitter.addWidget(workspace)
        log_area = QWidget()
        log_layout = QVBoxLayout(log_area)
        log_layout.setContentsMargins(0, 0, 0, 0)
        toolbar = QHBoxLayout()
        self.log_toggle = QPushButton('▾ ' + self.tr('console_logs'))
        self.log_toggle.setCheckable(True)
        self.log_toggle.setChecked(True)
        self.log_filter = QComboBox()
        self.log_filter.addItems([self.tr(key) for key in
            ('log_filter_all', 'console_maintenance', 'console_ros', 'log_filter_warnings')])
        self.log_filter.currentIndexChanged.connect(self._render_logs)
        toolbar.addWidget(self.log_toggle)
        toolbar.addWidget(self.log_filter)
        toolbar.addStretch()
        self.log_action_buttons = []
        for key, callback in [('log_copy', self.copy_logs), ('log_save', self.export_logs)]:
            text = self.tr(key)
            button = QPushButton(text)
            button.clicked.connect(callback)
            toolbar.addWidget(button)
            self.log_action_buttons.append(button)
        log_layout.addLayout(toolbar)
        log_layout.addWidget(self.create_output_group())
        self.log_toggle.toggled.connect(self._toggle_logs)
        self.workspace_splitter.addWidget(log_area)
        self.workspace_splitter.setStretchFactor(0, 5)
        self.workspace_splitter.setStretchFactor(1, 1)
        # Keep roughly five log rows visible by default; the splitter remains
        # user-adjustable and the log toggle can collapse it completely.
        self.workspace_splitter.setSizes([560, 160])
        main_layout.addWidget(self.workspace_splitter, 1)

        self.setLayout(main_layout)
        self._toggle_logs(True)
        apply_pointing_hand_cursors(self)

        # 初始时禁用所有控件
        self.set_enabled(False)

    def _diagnostics_nav_index(self):
        return self._navigation_keys.index('console_diagnostics')

    def _navigation_changed(self, index):
        if index != 1 and self._continuous_status_active:
            self.stop_continuous_status_monitor(silent=False)
        if index == 0:
            self.refresh_connections()
        elif index == self._diagnostics_nav_index():
            self.refresh_diagnostics()
        if hasattr(self, 'context_label') and index >= 0:
            self.context_label.setText(self.navigation.item(index).toolTip() + f'     {self.tr("right_arm")} {self.right_channel} · {self.tr("left_arm")} {self.left_channel}')

    def refresh_connections(self):
        from openarmx_manager.utils.can_detector import CANDetector
        lines = [self.robot_name, f'右臂 {self.right_channel} · 左臂 {self.left_channel}']
        up_count = 0
        has_issue = False
        has_error_history = False
        # Batch-query all host CAN interfaces in one `ip` call unless unit tests mock check_can_status.
        batched = {}
        if getattr(CANDetector.check_can_status, '__module__', '') == 'openarmx_manager.utils.can_detector':
            batched = CANDetector.check_all_can_statuses()
        def _status_for(ch):
            if ch in batched:
                return batched[ch]
            if batched and not os.path.isdir(os.path.join('/sys/class/net', ch)):
                return {'exists': False, 'state': 'UNKNOWN', 'can_state': 'UNKNOWN', 'bitrate': None, 'error_count': None}
            return CANDetector.check_can_status(ch)
        for side, channel in (('right', self.right_channel), ('left', self.left_channel)):
            data = _status_for(channel)
            lines.append(channel + '：' + (data['state'] if data['exists'] else '设备不存在'))
            state, detail, metrics = self.can_status_labels[side]
            errors = data.get('error_count')
            can_state = data.get('can_state', 'UNKNOWN')
            problem = can_state in ('BUS-OFF', 'ERROR-PASSIVE', 'ERROR-WARNING')
            if not data['exists']:
                text, explanation, tone = '未检测到接口', '请检查 CAN 适配器和连接线。', 'warning'
            elif data['state'] != 'UP':
                text, explanation, tone = '接口未启用', '系统接口为 DOWN，可在下方启用。', 'muted'
            elif problem:
                text, explanation, tone = '接口状态异常', f'CAN 总线状态：{can_state}', 'warning'
            else:
                up_count += 1
                text, explanation, tone = 'UP · 已启用', '接口可用；电机反馈请到“电机维护”检查。', 'online'
            has_issue = has_issue or problem
            has_error_history = has_error_history or bool(errors)
            state.setText(text)
            state.setProperty('tone', tone)
            state.style().unpolish(state)
            state.style().polish(state)
            detail.setText(explanation)
            bitrate = data.get('bitrate')
            rate = (f'{bitrate / 1_000_000:g} Mbit/s' if bitrate >= 1_000_000 else f'{bitrate / 1000:g} kbit/s') if bitrate else '—'
            metrics.setText(f'波特率 {rate}  ·  累计错误 {errors if errors is not None else "—"}')
            metrics.setToolTip(f'CAN 总线状态：{can_state}；错误数为系统累计 RX/TX 错误，不是本次新增。')
        self.connection_summary.setText('\n'.join(lines))
        suffix = ' · 总线状态异常' if has_issue else ' · 有累计错误记录' if has_error_history else ''
        self.connection_badge.setText(f'{up_count} / 2 接口可用' + suffix)
        self.connection_badge.setProperty('tone', 'online' if up_count == 2 and not has_issue and not has_error_history else 'warning')
        self.connection_badge.style().unpolish(self.connection_badge)
        self.connection_badge.style().polish(self.connection_badge)
        self.connection_checked_at.setText('最近检查 ' + datetime.now().strftime('%H:%M:%S'))
        self._refresh_host_can_overview(CANDetector, status_lookup=_status_for)
        if self.current_language == 'en_US' and hasattr(self, 'device_page'):
            translate_widget_tree(self.device_page, 'en_US', self.translations)

    def _channel_binding_labels(self):
        """Return a map of CAN interface name -> human-readable binding role."""
        roles = {
            self.right_channel: f'{self.robot_name} · 右臂',
            self.left_channel: f'{self.robot_name} · 左臂',
        }
        # Include any configured standalone gripper CAN channels from RosConsolePanel
        if hasattr(self, 'ros_console') and hasattr(self.ros_console, 'modular_config'):
            raw_cfg = self.ros_console.modular_config
            cfg = raw_cfg() if callable(raw_cfg) else raw_cfg
            if isinstance(cfg, dict):
                for side_key, label in (('right_gripper_can', '独立右夹爪'), ('left_gripper_can', '独立左夹爪')):
                    ch = str(cfg.get(side_key, '') or '').strip()
                    if ch and ch not in roles:
                        roles[ch] = f'{self.robot_name} · {label}'
        # Include other open robot tabs if available
        main_win = self.window()
        raw_pages = getattr(main_win, 'robot_pages', ())
        pages_iter = raw_pages.values() if isinstance(raw_pages, dict) else raw_pages
        for page in pages_iter:
            if page is self:
                continue
            for ch, side_label in ((getattr(page, 'right_channel', ''), '右臂'),
                                   (getattr(page, 'left_channel', ''), '左臂')):
                if ch and ch not in roles:
                    roles[ch] = f'{getattr(page, "robot_name", "其他机器人")} · {side_label}'
        return roles

    def _refresh_host_can_overview(self, detector_cls, status_lookup=None):
        """Populate the host-wide CAN interface strip so multi-CAN-box setups are all visible."""
        if not hasattr(self, 'host_can_grid'):
            return
        while self._host_can_items:
            widget = self._host_can_items.pop()
            self.host_can_grid.removeWidget(widget)
            widget.setParent(None)
            widget.deleteLater()
        detected = list(detector_cls.detect_can_interfaces())
        roles = self._channel_binding_labels()
        ordered = list(detected)
        for bound in (self.right_channel, self.left_channel, *roles.keys()):
            if bound and bound not in ordered:
                ordered.append(bound)
        if not ordered:
            self.host_can_count_badge.setText('0 个接口')
            empty = QLabel('本机暂未检测到 SocketCAN 接口（can0/can1/…）。请检查 CAN 盒 USB 连接与驱动。')
            empty.setObjectName('deviceMuted')
            empty.setWordWrap(True)
            self.host_can_grid.addWidget(empty, 0, 0)
            self._host_can_items.append(empty)
            return
        self.host_can_count_badge.setText(f'共发现 {len(detected)} 个本机接口')
        viewport_w = self.device_page.viewport().width() if hasattr(self, 'device_page') else 800
        columns = 1 if viewport_w < 620 else (3 if viewport_w >= 960 and len(ordered) > 4 else 2)
        _get_status = status_lookup or detector_cls.check_can_status
        for idx, channel in enumerate(ordered):
            data = _get_status(channel)
            can_state = data.get('can_state', 'UNKNOWN')
            problem = can_state in ('BUS-OFF', 'ERROR-PASSIVE', 'ERROR-WARNING')
            if not data.get('exists'):
                state_text, tone = '未检测到', 'warning'
            elif data.get('state') != 'UP':
                state_text, tone = 'DOWN · 未启用', 'muted'
            elif problem:
                state_text, tone = f'异常 · {can_state}', 'warning'
            else:
                bitrate = data.get('bitrate')
                rate = (f'{bitrate / 1_000_000:g}M' if bitrate >= 1_000_000 else f'{bitrate / 1000:g}k') if bitrate else ''
                state_text = f'UP · {rate}' if rate else 'UP · 已启用'
                tone = 'online'
            item = QFrame()
            item.setObjectName('hostCanItem')
            item.setProperty('tone', tone)
            item.setMinimumHeight(44)
            item.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
            item_layout = QHBoxLayout(item)
            item_layout.setContentsMargins(12, 8, 12, 8)
            item_layout.setSpacing(8)
            name_lbl = QLabel(f'<b>{channel}</b>')
            name_lbl.setMinimumHeight(24)
            role_text = roles.get(channel, '未绑定 / 其他通道')
            role_lbl = QLabel(role_text)
            role_lbl.setObjectName('deviceMuted')
            role_lbl.setMinimumHeight(24)
            state_lbl = QLabel(state_text)
            state_lbl.setObjectName('statusBadge')
            state_lbl.setProperty('tone', tone if tone in ('online', 'warning') else '')
            state_lbl.setMinimumHeight(24)
            item_layout.addWidget(name_lbl)
            item_layout.addWidget(role_lbl, 1)
            item_layout.addWidget(state_lbl)
            self.host_can_grid.addWidget(item, idx // columns, idx % columns)
            self._host_can_items.append(item)
        for col in range(columns):
            self.host_can_grid.setColumnStretch(col, 1)
        if hasattr(self, 'host_can_box'):
            self.host_can_box.updateGeometry()
        if hasattr(self, 'device_page') and self.device_page.widget() is not None:
            self.device_page.widget().adjustSize()

    def _on_refresh_connections_clicked(self):
        self.refresh_connections()
        self._flash_button(
            self.refresh_connections_button,
            '✓ Refreshed' if self.current_language == 'en_US' else '✓ 已刷新',
        )
        self.log('已刷新当前机器人 CAN 接口状态。', 'INFO')

    def _toggle_connection_help(self, expanded):
        self.connection_help.setVisible(expanded)
        self.connection_help_toggle.setArrowType(Qt.ArrowType.DownArrow if expanded else Qt.ArrowType.RightArrow)

    def eventFilter(self, watched, event):
        if event.type() == QEvent.Type.Resize:
            if hasattr(self, 'device_page') and watched is self.device_page.viewport():
                # Use the final viewport size; the parent resize event runs before
                # the sidebar and scroll area have finished their own layouts.
                self._reflow_connection_cards(event.size().width())
            elif hasattr(self, 'maintenance_page') and watched is self.maintenance_page.viewport():
                self._reflow_maintenance_cards(event.size().width())
        return super().eventFilter(watched, event)

    def _reflow_connection_cards(self, width):
        columns = 1 if width < 620 else 2
        if getattr(self, '_connection_card_columns', None) != columns:
            self._connection_card_columns = columns
            for index, card in enumerate(self.can_cards):
                self.connection_cards_layout.addWidget(card, index // columns, index % columns)
            for column in (0, 1):
                self.connection_cards_layout.setColumnStretch(column, 1 if column < columns else 0)
        if getattr(self, '_host_can_items', None):
            host_cols = 1 if width < 620 else (3 if width >= 960 and len(self._host_can_items) > 4 else 2)
            if getattr(self, '_host_can_columns', None) != host_cols:
                self._host_can_columns = host_cols
                for idx, item in enumerate(self._host_can_items):
                    self.host_can_grid.addWidget(item, idx // host_cols, idx % host_cols)
                for col in range(3):
                    self.host_can_grid.setColumnStretch(col, 1 if col < host_cols else 0)

    def _reflow_maintenance_cards(self, width):
        if not getattr(self, 'arm_status_cards', None):
            return
        columns = 1 if width < 740 else 2
        if getattr(self, '_maintenance_card_columns', None) == columns:
            return
        self._maintenance_card_columns = columns
        for idx, card in enumerate(self.arm_status_cards):
            self.arm_status_layout.addWidget(card, idx // columns, idx % columns)
        for col in (0, 1):
            self.arm_status_layout.setColumnStretch(col, 1 if col < columns else 0)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, 'navigation'):
            compact = self.width() < 980
            if self._sidebar_compact == compact:
                return
            self._sidebar_compact = compact
            self.sidebar.setFixedWidth(78 if compact else 224)
            self.navigation.setStyleSheet('QListWidget#consoleNavigation{padding:8px 0;} QListWidget#consoleNavigation::item{padding:10px 9px;}' if compact else '')
            self.info_label.setVisible(not compact)
            self.motor_parameters_button.setText('' if compact else self.tr('console_motor_parameters'))
            for index, key in enumerate(self._navigation_keys):
                self.navigation.item(index).setText('' if compact else self.tr(key))
            if hasattr(self, '_motor_buttons'):
                columns = len(self._motor_buttons)
                for index, button in enumerate(self._motor_buttons):
                    self.motor_toolbar.addWidget(button, index // columns, index % columns)
                self.motor_toolbar.addWidget(self.maintenance_gear, 0, columns)
                for col in range(7):
                    self.motor_toolbar.setColumnStretch(col, 1 if col < columns else 0)


    def refresh_diagnostics(self):
        self._last_diag_poll = time.monotonic()
        bridge = self.ros_console.bridge
        state = control_interlock_state(max_age=.25, channels=(self.right_channel, self.left_channel))
        text = [f'{self.robot_name} · 右臂 {self.right_channel} / 左臂 {self.left_channel}',
                '直接 CAN 互锁：' + state.reason,
                'ROS 后台：' + ('已连接' if bridge.ready else '未连接'),
                '自有进程：' + str(bridge.running),
                'ROS 节点：\n' + ('\n'.join(bridge.nodes) or '未发现 / 未连接'),
                '控制器：' + str(bridge.snapshot.get('controllers', {})),
                '硬件插件：' + str(bridge.snapshot.get('plugins', [])),
                '轨迹 Action：' + str(bridge.snapshot.get('actions', []))]
        joined = '\n\n'.join(text)
        if self.diagnostics_text.toPlainText() != joined:
            self.diagnostics_text.setPlainText(joined)
        self.refresh_diagnostics_processes()

    def refresh_diagnostics_processes(self):
        """Refresh the allow-listed OpenArmX launch list without wiping active selection."""
        if not hasattr(self, 'diagnostics_process_list'):
            return
        selected_keys = {
            (proc.pid, proc.start_time)
            for item in self.diagnostics_process_list.selectedItems()
            if (proc := item.data(Qt.ItemDataRole.UserRole)) is not None
        }
        desired = []
        try:
            launches = find_openarmx_launches()
        except Exception as exc:
            launches = []
            desired.append((self.tr('diagnostics_scan_failed').format(error=exc), None, ''))
        for process in launches:
            command = ' '.join(process.args)
            desired.append((
                f"PID {process.pid} · {self.tr('diagnostics_process_openarmx_launch')} · {process.state}\n{command}",
                process,
                command,
            ))
        if not desired:
            desired.append((self.tr('diagnostics_no_stoppable'), None, ''))
        current = [
            (
                self.diagnostics_process_list.item(i).text(),
                self.diagnostics_process_list.item(i).data(Qt.ItemDataRole.UserRole),
            )
            for i in range(self.diagnostics_process_list.count())
        ]
        if current != [(label, proc) for label, proc, _tip in desired]:
            self.diagnostics_process_list.blockSignals(True)
            self.diagnostics_process_list.clear()
            for label, proc, tip in desired:
                item = QListWidgetItem(label)
                if proc is not None:
                    item.setData(Qt.ItemDataRole.UserRole, proc)
                    item.setToolTip(tip)
                self.diagnostics_process_list.addItem(item)
                if proc is not None and (proc.pid, proc.start_time) in selected_keys:
                    item.setSelected(True)
            self.diagnostics_process_list.blockSignals(False)
        self._update_diagnostics_stop_button()

    def _update_diagnostics_stop_button(self):
        if not hasattr(self, 'diagnostics_stop_button'):
            return
        selected = [item for item in self.diagnostics_process_list.selectedItems()
                    if item.data(Qt.ItemDataRole.UserRole) is not None]
        busy = self.launch_stop_worker is not None and self.launch_stop_worker.isRunning()
        self.diagnostics_stop_button.setEnabled(bool(selected) and not busy)

    def on_scan_ros_processes(self):
        self.refresh_diagnostics()
        self._flash_button(
            self.diagnostics_refresh_button,
            '✓ Scanned' if self.current_language == 'en_US' else '✓ 已扫描',
        )
        self.log(self.tr('diagnostics_rescan_complete'), 'INFO')

    def on_stop_selected_ros_processes(self):
        if self.launch_stop_worker is not None and self.launch_stop_worker.isRunning():
            return
        selected = [item.data(Qt.ItemDataRole.UserRole)
                    for item in self.diagnostics_process_list.selectedItems()
                    if item.data(Qt.ItemDataRole.UserRole) is not None]
        if not selected:
            return
        try:
            current = {item.pid: item for item in find_openarmx_launches()}
        except Exception as exc:
            QMessageBox.warning(self, self.tr('diagnostics_stop_failed_title'), str(exc))
            return
        verified = [current[item.pid] for item in selected
                    if item.pid in current and current[item.pid].args == item.args
                    and current[item.pid].start_time == item.start_time]
        if len(verified) != len(selected):
            QMessageBox.warning(self, self.tr('diagnostics_identity_changed_title'),
                                self.tr('diagnostics_identity_changed_message'))
            self.refresh_diagnostics_processes()
            return
        targets = '\n'.join(f"PID {item.pid}：{' '.join(item.args)}" for item in verified)
        answer = QMessageBox.question(
            self, self.tr('diagnostics_confirm_title'),
            self.tr('diagnostics_confirm_message').format(targets=targets),
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No)
        if answer != QMessageBox.StandardButton.Yes:
            return
        self.log(self.tr('diagnostics_stopping').format(pids=', '.join(str(item.pid) for item in verified)), 'WARNING')
        self.launch_stop_worker = RosLaunchStopWorker(verified, self)
        self.launch_stop_worker.result.connect(self._on_ros_launch_stop_result)
        self.launch_stop_worker.finished.connect(self._refresh_control_interlock)
        self.launch_stop_worker.finished.connect(self.refresh_diagnostics_processes)
        self.launch_stop_worker.start()
        self._update_diagnostics_stop_button()

    def _toggle_logs(self, expanded):
        self.output_group.setVisible(expanded)
        self.log_toggle.setText(('▾ ' if expanded else '▸ ') + self.tr('console_logs'))
        self.workspace_splitter.setSizes([560, 160] if expanded else [680, 40])

    _LOG_COLORS = {
        "INFO": QColor(100, 100, 100),
        "SUCCESS": QColor(0, 150, 0),
        "WARNING": QColor(200, 100, 0),
        "ERROR": QColor(200, 0, 0),
    }

    def _log_matches_filter(self, level: str, is_ros: bool, index: int | None = None) -> bool:
        if index is None:
            index = self.log_filter.currentIndex() if hasattr(self, 'log_filter') else 0
        return (
            index == 0
            or (index == 1 and not is_ros)
            or (index == 2 and is_ros)
            or (index == 3 and level in ('WARNING', 'ERROR'))
        )

    def _append_colored_log(self, formatted_message: str, level: str) -> None:
        color = self._LOG_COLORS.get(level, QColor(0, 0, 0))
        cursor = self.output_text.textCursor()
        cursor.movePosition(QTextCursor.MoveOperation.End)
        fmt = cursor.charFormat()
        fmt.setForeground(color)
        cursor.setCharFormat(fmt)
        cursor.insertText(formatted_message + "\n")
        self.output_text.setTextCursor(cursor)
        bar = self.output_text.verticalScrollBar()
        bar.setValue(bar.maximum())

    def _render_logs(self, *_):
        index = self.log_filter.currentIndex()
        self.output_text.clear()
        cursor = self.output_text.textCursor()
        cursor.beginEditBlock()
        try:
            for text, level, ros in self._log_entries:
                if self._log_matches_filter(level, ros, index):
                    fmt = cursor.charFormat()
                    fmt.setForeground(self._LOG_COLORS.get(level, QColor(0, 0, 0)))
                    cursor.setCharFormat(fmt)
                    cursor.insertText(text + "\n")
        finally:
            cursor.endEditBlock()
        self.output_text.setTextCursor(cursor)
        self.output_text.verticalScrollBar().setValue(self.output_text.verticalScrollBar().maximum())

    def copy_logs(self):
        QApplication.clipboard().setText(self.output_text.toPlainText())
        if getattr(self, 'log_action_buttons', None):
            self._flash_button(
                self.log_action_buttons[0],
                '✓ Copied' if self.current_language == 'en_US' else '✓ 已复制',
            )

    def export_logs(self):
        path, _ = QFileDialog.getSaveFileName(self, '保存当前机器人日志', self.robot_name + '.log', '日志 (*.log)')
        if path:
            Path(path).write_text('\n'.join(row[0] for row in self._log_entries), encoding='utf-8')

    def verify_ros_start(self, selection, *, channels=None, ee_types=None):
        from openarmx_manager.utils.can_detector import CANDetector
        sides = (0, 1) if selection == 'both' else (0,) if selection == 'right' else (1,)
        if channels is not None:
            check_channels = list(dict.fromkeys(str(ch).strip() for ch in channels if str(ch or '').strip()))
        else:
            check_channels = [self.right_channel if side == 0 else self.left_channel for side in sides]
        for channel in check_channels:
            can = CANDetector.check_can_status(channel)
            if 'exists' in can and not can['exists']:
                raise RuntimeError(channel + ' 设备不存在；请检查 CAN 适配器连接后重试。')
            if can.get('state') != 'UP':
                raise RuntimeError(channel + ' 未 UP；请在设备与连接页启用 CAN 后重试。')
            if can.get('can_state') == 'BUS-OFF':
                raise RuntimeError(channel + ' 已 UP 但总线处于 BUS-OFF 异常状态；请检查供电与接线后在设备与连接页重新启用 CAN。')
        for side in sides:
            channel = self.right_channel if side == 0 else self.left_channel
            side_name = 'right' if side == 0 else 'left'
            ee_type = (ee_types or {}).get(side_name, 'openarmx_hand')
            if ee_type == 'solo_gripper':
                motor_ids = (8,)
            elif ee_type == 'openarmx_hand':
                motor_ids = range(1, 9)
            else:
                motor_ids = range(1, 8)
            for motor_id in motor_ids:
                entry = self._status_feedback.get((side, motor_id))
                # Do not require a separate Motor Maintenance visit just to
                # start bringup. The hardware/control stack acquires feedback
                # itself; cached GUI telemetry is only an optional warning.
                if entry and time.monotonic() - entry[1] <= 30:
                    info = entry[0]
                    if not info.get('available', True) or info.get('fault_code', 0) != 0:
                        raise RuntimeError(f'{channel} J{motor_id} 未响应或处于故障状态，请检查供电与线路。')

    def release_idle_can(self):
        self.stop_continuous_status_monitor(silent=True)
        if self.worker is not None and self.worker.isRunning() or self.parameter_dialog is not None:
            raise RuntimeError('CAN 任务尚未完成。')
        if self.robot is not None:
            # Driver Robot.shutdown only closes arm sockets; it sends no motor command.
            self.robot.shutdown()
            self.robot = None

    def create_motor_control_group(self):
        """创建电机控制组"""
        self.motor_control_group = SettingsGroupBox(self.tr("motor_control_group"), '电机维护设置')
        self.motor_control_group.settings_requested.connect(self.open_maintenance_settings)
        self.motor_control_group.setObjectName('maintenanceControls')
        self.motor_control_group.setTitle('')
        layout = QGridLayout()
        layout.setContentsMargins(0, 0, 0, 0)
        self.motor_toolbar = layout

        # 创建按钮
        self.btn_check_status = QPushButton(self.tr("check_status"))
        self.btn_check_status.clicked.connect(self.on_check_motor_status)
        self.btn_continuous_status = QPushButton(self.tr("continuous_status"))
        self.btn_continuous_status.setObjectName('continuousMonitorButton')
        self.btn_continuous_status.setCheckable(True)
        self.btn_continuous_status.toggled.connect(self.toggle_continuous_status_monitor)
        # Keep the existing handlers and interlock references, without exposing
        # the standalone enable/disable actions in the maintenance toolbar.
        self.btn_enable_all = QPushButton(self.tr("enable_all"), self.motor_control_group)
        self.btn_disable_all = QPushButton(self.tr("disable_all"), self.motor_control_group)
        self.btn_enable_all.hide()
        self.btn_disable_all.hide()
        self.btn_go_home = QPushButton(self.tr("go_home"))
        self.btn_go_home.setToolTip('默认CSP回零，速度默认10°/s，可在齿轮中调整；到位后自动失能并读回确认。')
        self.btn_set_zero = QPushButton(self.tr("set_zero"))
        self.btn_test_single = QPushButton(self.tr("test_single"), self.motor_control_group)
        self.btn_test_single.hide()
        self.btn_test_all = QPushButton(self.tr("test_all"))

        # 连接信号
        self.btn_enable_all.clicked.connect(self.on_enable_all_motors)
        self.btn_disable_all.clicked.connect(self.on_disable_all_motors)
        self.btn_go_home.clicked.connect(self.on_go_home)
        self.btn_set_zero.clicked.connect(self.on_set_zero)
        self.btn_test_single.clicked.connect(self.on_test_single_motor)
        self.btn_test_all.clicked.connect(self.on_test_all_motors)

        self._motor_buttons = (self.btn_go_home,
                               self.btn_set_zero, self.btn_test_all)
        for index, button in enumerate(self._motor_buttons):
            layout.addWidget(button, 0, index)
            layout.setColumnStretch(index, 1)
        self.motor_control_group.settings_button.hide()
        gear = QPushButton()
        gear.setIcon(__import__('openarmx_manager.ui.console_style', fromlist=['line_icon']).line_icon('gear'))
        gear.setToolTip('电机维护设置：回零参数与监控单位')
        gear.setAccessibleName('电机维护设置')
        gear.clicked.connect(self.open_maintenance_settings)
        self.maintenance_gear = gear
        gear.setFixedWidth(46)
        layout.addWidget(gear, 0, len(self._motor_buttons))
        self.motor_control_group.setLayout(layout)
        return self.motor_control_group

    def create_motor_monitor_group(self):
        """创建电机监控组"""
        self.motor_monitor_group = SettingsGroupBox(self.tr("motor_monitor_group"), '电机维护设置')
        self.motor_monitor_group.settings_requested.connect(self.open_maintenance_settings)
        self.motor_monitor_group.setObjectName('maintenanceMonitor')
        self.motor_monitor_group.setTitle('')
        layout = QVBoxLayout()
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)

        self.motor_status_heading = QLabel(self.tr('motor_status_heading'))
        self.motor_status_heading.setObjectName('pageTitle')
        layout.addWidget(self.motor_status_heading)

        # Reserve the same settings-column width to keep both button rows aligned.
        bar = QGridLayout()
        bar.setContentsMargins(0, 0, 0, 0)
        for column in range(len(self._motor_buttons)):
            bar.setColumnStretch(column, 1)
        bar.addWidget(self.btn_check_status, 0, 0)
        bar.addWidget(self.btn_continuous_status, 0, 1)
        self.motor_monitor_group.settings_button.hide()
        bar.setColumnMinimumWidth(len(self._motor_buttons), 46)
        layout.addLayout(bar)
        legend = QLabel(self.tr('motor_status_legend'))
        self.motor_status_legend = legend
        legend.setObjectName('deviceMuted')
        legend.setWordWrap(True)

        self.arm_status_layout = QGridLayout()
        self.arm_status_layout.setContentsMargins(0, 0, 0, 0)
        self.arm_status_layout.setHorizontalSpacing(16)
        self.arm_status_layout.setVerticalSpacing(14)
        self.arm_status_cards = []
        self.arm_title_labels = {}
        for col_idx, (side, name, channel) in enumerate(((1, self.tr('left_arm'), self.left_channel), (0, self.tr('right_arm'), self.right_channel))):
            card = QFrame()
            card.setObjectName('motorStatusCard')
            card.setMinimumWidth(0)
            card_layout = QVBoxLayout(card)
            card_layout.setContentsMargins(12, 12, 12, 12)
            card_layout.setSpacing(10)
            title_row = QHBoxLayout()
            title = QLabel(name)
            self.arm_title_labels[side] = title
            title.setObjectName('cardTitle')
            title_row.addWidget(title)
            title_row.addStretch()
            channel_label = QLabel(channel + ' · ID 1–8')
            channel_label.setObjectName('channelPill')
            title_row.addWidget(channel_label)
            card_layout.addLayout(title_row)

            model = QStandardItemModel(8, 4, self)
            model.setHorizontalHeaderLabels([self.tr('motor_id'), self.tr('position_deg'),
                                             self.tr('temperature_c'), self.tr('status')])
            table = QTableView()
            table.setModel(model)
            table.setItemDelegate(StatusHighlightDelegate(table))
            table.setStyleSheet('QHeaderView::section{padding:6px 4px;} QTableView::item{padding:4px;}')
            table.setEditTriggers(QTableView.EditTrigger.NoEditTriggers)
            table.setSelectionMode(QTableView.SelectionMode.NoSelection)
            table.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            table.verticalHeader().hide()
            header = table.horizontalHeader()
            header.setMinimumSectionSize(48)
            header.setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
            header.setSectionResizeMode(1, QHeaderView.ResizeMode.ResizeToContents)
            header.setSectionResizeMode(2, QHeaderView.ResizeMode.ResizeToContents)
            header.setSectionResizeMode(3, QHeaderView.ResizeMode.Stretch)
            table.verticalHeader().setDefaultSectionSize(28)
            table.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
            table.ensurePolished()
            table.setMinimumHeight(max(250, header.sizeHint().height()
                + sum(table.rowHeight(row) for row in range(8)) + 2*table.frameWidth() + 4))
            table.setAlternatingRowColors(True)
            table.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
            card_layout.addWidget(table, 1)
            self.status_models[side] = model
            self.status_tables[side] = table
            self.arm_status_cards.append(card)
            self.arm_status_layout.addWidget(card, 0, col_idx)
            self.arm_status_layout.setColumnStretch(col_idx, 1)
        self.left_status_model, self.right_status_model = self.status_models[1], self.status_models[0]
        self.left_status_table, self.right_status_table = self.status_tables[1], self.status_tables[0]
        layout.addLayout(self.arm_status_layout, 1)
        layout.addWidget(legend)
        self.missing_motor_hint = QLabel()
        self.missing_motor_hint.setObjectName('missingMotorHint')
        self.missing_motor_hint.setAccessibleName('离线电机与线束检查提示')
        self.missing_motor_hint.setTextFormat(Qt.TextFormat.PlainText)
        self.missing_motor_hint.setWordWrap(True)
        self.missing_motor_hint.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Minimum)
        self.missing_motor_hint.setStyleSheet(
            'QLabel{background:#FFF1F0;color:#9F2424;border:1px solid #E6A8A4;'
            'border-radius:7px;padding:10px 12px;}')
        self.missing_motor_hint.hide()
        layout.addWidget(self.missing_motor_hint)
        for side in (0, 1):
            for motor_id in range(1, 9):
                self.update_motor_status(side, motor_id, {'available': False, 'pending': True})

        self.motor_monitor_group.setLayout(layout)
        return self.motor_monitor_group

    def open_maintenance_settings(self):
        self.stop_continuous_status_monitor(silent=False)
        if self.maintenance_settings_dialog is not None and self.maintenance_settings_dialog.isVisible():
            self.maintenance_settings_dialog.raise_()
            self.maintenance_settings_dialog.activateWindow()
            return
        editor = self._create_motor_parameter_editor()
        if editor is None:
            # Keep homing/unit settings available even when CAN is not ready.
            # The parameter tab will explain why its table is unavailable.
            self.log('未能打开电机参数表格；回零和监控设置仍可继续使用。', 'WARNING')
        dialog = MaintenanceSettingsDialog(
            self.home_settings, self.position_unit, self.velocity_unit, self,
            parameter_editor=editor)
        self.maintenance_settings_dialog = dialog
        if editor is not None:
            self.parameter_dialog = editor
            self.set_enabled(False)
        if dialog.exec() == QDialog.DialogCode.Accepted:
            self.home_settings = dialog.settings()
            self.position_unit = dialog.position_unit.currentData()
            self.velocity_unit = dialog.velocity_unit.currentData()
            self._refresh_status_units()
            self._refresh_control_interlock()
        if editor is not None:
            editor.stop_for_parent_cleanup()
            self.parameter_dialog = None
            self.set_enabled(True)
        self.maintenance_settings_dialog = None
        dialog.deleteLater()

    def create_output_group(self):
        """创建输出栏组"""
        self.output_group = QGroupBox()
        self.output_group.setObjectName('consoleLogs')
        layout = QVBoxLayout()

        self.output_text = QPlainTextEdit()
        self.output_text.setReadOnly(True)
        self.output_text.setMinimumHeight(100)
        self.output_text.setMaximumBlockCount(1000)  # 限制最大行数

        layout.addWidget(self.output_text)

        self.output_group.setLayout(layout)
        return self.output_group

    def set_enabled(self, enabled: bool):
        """设置页面是否可用

        Args:
            enabled: 是否启用
        """
        self._page_enabled = enabled
        self._refresh_control_interlock()

    def _on_interlock_timer(self):
        if not self.isVisible():
            return
        self._refresh_control_interlock()

    def _refresh_control_interlock(self):
        state = control_interlock_state(max_age=1.2, channels=(self.right_channel, self.left_channel))
        raw_busy = self.worker is not None and self.worker.isRunning()
        active_task = getattr(self.worker, 'task', None) if raw_busy else None
        silent_polling = (
            raw_busy
            and active_task == 'check_status'
            and bool(getattr(self.worker, 'task_params', {}).get('silent', False))
        )
        busy = raw_busy and not silent_polling
        homing = active_task == 'go_home'
        stopping = self.launch_stop_worker is not None and self.launch_stop_worker.isRunning()
        ros_busy = hasattr(self, 'ros_console') and (self.ros_console.bridge.busy or self.ros_console.bridge.running['control'])
        if hasattr(self, 'motor_parameters_button'):
            self.motor_parameters_button.setEnabled(not busy and not stopping and not self.ros_console.bridge.busy)
            self.motor_parameters_button.setToolTip(
                '请等待当前电机任务或控制栈启停完成。' if busy or stopping or self.ros_console.bridge.busy else
                '电机内部参数：读取、修改、校验和 Flash 保存；写入前请停止运动。')
        if hasattr(self, 'can_buttons'):
            from openarmx_manager.utils.ros_console_bridge import ConsoleRegistry
            global_state = control_interlock_state(max_age=1.2)
            pending = any(bridge.busy for bridge in ConsoleRegistry.members)
            for operation in ('start', 'stop'):
                button = self.can_buttons[operation]
                button.setEnabled(not global_state.blocked and not pending and not busy and self.parameter_dialog is None)
                button.setToolTip('请先关闭真机控制栈并等待当前任务完成。'
                                  if not button.isEnabled() else '操作本机所有真实 CAN 接口。')
            self.can_buttons['check'].setEnabled(not busy)
            self.can_buttons['check'].setToolTip('只读检查全部 CAN 接口状态。')
        enabled = self._page_enabled and not state.blocked and not busy and not stopping and not ros_busy
        reason = (interlock_notice(state, self.tr) if state.blocked else
                  ('本页面电机任务正在执行，请等待完成。' if busy else
                   ('本页面 ROS 栈正在启动或运行。' if ros_busy else
                    ('电机参数窗口正在使用 CAN。' if not self._page_enabled else state.reason))))
        banner_text = ('⚠ ' if state.blocked else '') + reason
        if self.interlock_label.text() != banner_text:
            self.interlock_label.setText(banner_text)
        # The global interlock is actionable only from the two pages that can
        # operate CAN directly. Other pages stay focused on their own task.
        interlock_page = getattr(self, 'navigation', None) is None or self.navigation.currentRow() in (0, 1)
        self.interlock_banner.setVisible(interlock_page and (state.blocked or stopping))
        task_message = ('本页面电机任务正在执行，请等待完成。' if busy else
                        ('正在停止 ROS2 Launch，请等待完成。' if stopping else
                         ('本页面 ROS 栈正在启动或运行。' if ros_busy else '')))
        if homing:
            task_message = ('正在停止回零并核验电机状态，请等待…' if self._home_stop_requested
                            else '正在回零；可点击“停止回零”取消。回零完成或手动停止后，全部电机均会失能。')
        shown_task_text = task_message if (interlock_page or homing) else ''
        if self.task_status_label.text() != shown_task_text:
            self.task_status_label.setText(shown_task_text)
        self.task_status_label.setToolTip(task_message)
        self.task_status_label.setVisible(bool(task_message) and interlock_page)
        label_css = 'QLabel{color:#664D03;}' if state.blocked else 'QLabel{color:#465565;padding:2px 0;}'
        if self.interlock_label.styleSheet() != label_css:
            self.interlock_label.setStyleSheet(label_css)
        banner_css = ('QWidget#interlockBanner{background:#FFF3CD;border:1px solid #E5C96C;border-radius:4px;}'
                      if state.blocked else '')
        if self.interlock_banner.styleSheet() != banner_css:
            self.interlock_banner.setStyleSheet(banner_css)
        self.btn_stop_ros_launch.setVisible(state.blocked or stopping)
        try:
            if state.blocked and not stopping:
                launches = (find_openarmx_launches(max_age=0.4)
                            if find_openarmx_launches is _REAL_FIND_OPENARMX_LAUNCHES
                            else find_openarmx_launches())
            else:
                launches = []
            stop_tip = ('停止检测到的 OpenArmX ROS2 launch 及其子进程；操作前须确认机械臂处于安全位置。'
                        if launches else '未找到可识别的 OpenArmX ROS2 launch；请手动关闭对应控制栈。')
        except Exception as exc:
            launches = []
            stop_tip = f'无法确认 launch 进程：{exc}'
        self.btn_stop_ros_launch.setEnabled(bool(launches) and not stopping and not busy)
        stop_text = '正在停止…' if stopping else '停止 ROS2 Launch'
        if self.btn_stop_ros_launch.text() != stop_text:
            self.btn_stop_ros_launch.setText(stop_text)
        self.btn_stop_ros_launch.setToolTip('正在等待 ROS2 launch 及其子进程退出。' if stopping else stop_tip)
        set_zero_text = '设置零点中…' if active_task == 'set_zero' else self.tr('set_zero')
        if self.btn_set_zero.text() != set_zero_text:
            self.btn_set_zero.setText(set_zero_text)
        test_all_text = '测试中…' if active_task == 'test_all' else self.tr('test_all')
        if self.btn_test_all.text() != test_all_text:
            self.btn_test_all.setText(test_all_text)
        for button in (self.btn_enable_all, self.btn_disable_all, self.btn_go_home,
                       self.btn_set_zero, self.btn_test_single, self.btn_test_all):
            button.setEnabled(enabled)
            tip = (button.text() + '：请先关闭真机 OpenArmX ROS2 控制栈后再使用。'
                   if state.blocked else reason)
            button.setToolTip('' if enabled else tip)
            button.setStatusTip('' if enabled else tip)
        status_enabled = self._page_enabled and not busy and not self._continuous_status_active
        self.btn_check_status.setEnabled(status_enabled)
        check_text = '检查中…' if active_task == 'check_status' and not silent_polling else self.tr('check_status')
        if self.btn_check_status.text() != check_text:
            self.btn_check_status.setText(check_text)
        self.btn_check_status.setToolTip(
            '单次只读检查 J1–J8 状态；真机 ROS2 控制栈运行时也可使用，不发送运动、使能、失能或设零指令。'
            if status_enabled else (
                '持续监控运行中，请先停止持续监控或直接查看实时表格。'
                if self._continuous_status_active
                else ('本页面电机任务正在执行，请等待完成。' if busy else '请先关闭电机参数窗口。')
            ))
        self.btn_check_status.setStatusTip(self.btn_check_status.toolTip())
        if hasattr(self, 'btn_continuous_status'):
            cont_enabled = self._page_enabled and not busy
            self.btn_continuous_status.setEnabled(cont_enabled or self._continuous_status_active)
            cont_text = (self.tr('stop_continuous_status')
                         if self._continuous_status_active else self.tr('continuous_status'))
            if self.btn_continuous_status.text() != cont_text:
                self.btn_continuous_status.setText(cont_text)
            self.btn_continuous_status.setToolTip(
                '正在以约 2 Hz 持续只读监控左右臂 J1–J8 状态；点击立即停止。'
                if self._continuous_status_active else
                '开启后以约 2 Hz 持续只读轮询左右臂 J1–J8 位置、温度与故障状态；不发送任何运动或使能指令。'
            )
            self.btn_continuous_status.setStatusTip(self.btn_continuous_status.toolTip())
        if enabled:
            self.btn_go_home.setToolTip(f'回零速度上限{self.home_settings["home_speed_deg_s"]:g}°/s，可在齿轮中调整；'
                '从实测角度平滑到0，到位后自动失能并读回确认。请确保机械臂有安全支撑。')
            self.btn_set_zero.setToolTip('设置零点：请先将机器人各关节手动旋转至正确零位并保持静止，再确认设置当前位置为零点。')
        home_text = (('停止中…' if self._home_stop_requested else '停止回零')
                     if homing else self.tr('go_home'))
        if self.btn_go_home.text() != home_text:
            self.btn_go_home.setText(home_text)
        home_obj = 'dangerButton' if homing else ''
        if self.btn_go_home.objectName() != home_obj:
            self.btn_go_home.setObjectName(home_obj)
            self.btn_go_home.style().unpolish(self.btn_go_home)
            self.btn_go_home.style().polish(self.btn_go_home)
        home_css = 'color:#c44749;border-color:#e4b6b6;' if homing else ''
        if self.btn_go_home.styleSheet() != home_css:
            self.btn_go_home.setStyleSheet(home_css)
        if homing:
            # Cancelling the owning worker remains possible while ordinary
            # motion controls are locked. Never start a second worker.
            self.btn_go_home.setEnabled(not self._home_stop_requested)
            tip = ('正在停止回零并逐轴核验，请等待。' if self._home_stop_requested else
                   '停止回零：取消轨迹并失能双臂电机；请确保机械臂有安全支撑。')
            self.btn_go_home.setToolTip(tip)
            self.btn_go_home.setStatusTip(tip)
        if (hasattr(self, 'navigation')
                and self.navigation.currentRow() == self._diagnostics_nav_index()
                and time.monotonic() - self._last_diag_poll >= 1.5):
            self.refresh_diagnostics()
        if self.current_language == 'en_US':
            for dynamic_widget in (self.interlock_banner, self.task_status_label,
                                   self.btn_go_home, self.btn_check_status,
                                   self.btn_continuous_status,
                                   self.btn_set_zero, self.btn_test_all):
                translate_widget_tree(dynamic_widget, self.current_language, self.translations)

    def on_stop_ros_launch(self):
        if self.launch_stop_worker is not None and self.launch_stop_worker.isRunning():
            return
        if self.worker is not None and self.worker.isRunning():
            return
        try:
            launches = find_openarmx_launches()
        except Exception as exc:
            QMessageBox.warning(self, '无法停止 ROS2 Launch', str(exc))
            return
        if not launches:
            QMessageBox.information(self, '停止 ROS2 Launch', '未找到可识别的 OpenArmX ROS2 launch，请检查控制栈是否已退出。')
            self._refresh_control_interlock()
            return
        if len(launches) > 1:
            choices = [f'PID {item.pid}：' + ' '.join(item.args) for item in launches]
            selected, accepted = QInputDialog.getItem(self, '选择要停止的 ROS2 Launch',
                '检测到多个 launch；请选择本次要停止的进程（其他机器人不会一并停止）：', choices, 0, False)
            if not accepted:
                return
            launches = [launches[choices.index(selected)]]
        targets = '\n'.join(f'PID {item.pid}：' + ' '.join(item.args) for item in launches)
        answer = QMessageBox.question(
            self, '确认机械臂处于安全位置',
            '停止 ROS2 Launch 将终止控制栈，机械臂可能失去保持力或下落。\n'
            '请确认两臂已处于安全位置，并已获得必要支撑，周围无人接触机械臂。\n\n'
            '将停止以下 OpenArmX launch 及其子进程：\n' + targets + '\n\n'
            '先发送 SIGINT；未退出时依次使用 SIGTERM / SIGKILL。\n'
            '确认安全并停止？',
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No)
        if answer != QMessageBox.StandardButton.Yes:
            return
        self.log('已确认机械臂处于安全位置，正在停止 OpenArmX ROS2 Launch：' +
                 ', '.join(str(item.pid) for item in launches), 'WARNING')
        self.launch_stop_worker = RosLaunchStopWorker(launches, self)
        self.launch_stop_worker.result.connect(self._on_ros_launch_stop_result)
        self.launch_stop_worker.finished.connect(self._refresh_control_interlock)
        self.launch_stop_worker.start()
        self._refresh_control_interlock()

    def _on_ros_launch_stop_result(self, success, message):
        self.log(message, 'SUCCESS' if success else 'ERROR')
        state = control_interlock_state(channels=(self.right_channel, self.left_channel))
        if not success:
            QMessageBox.warning(self, 'ROS2 Launch 停止未确认', message)
        elif state.blocked:
            self.log('launch 停止后仍检测到控制栈占用，运动按钮继续保持锁定。' + state.reason, 'WARNING')
        self._refresh_control_interlock()

    def _allow_direct_can(self):
        self.stop_continuous_status_monitor(silent=False)
        if hasattr(self, 'ros_console') and (self.ros_console.bridge.busy or self.ros_console.bridge.running['control']):
            self.log('本页面 ROS 控制栈正在启动或运行，请先停止后进行直接电机操作。', 'WARNING')
            return False
        state = control_interlock_state(channels=(self.right_channel, self.left_channel))
        if state.blocked:
            self._refresh_control_interlock()
            notice = interlock_notice(state, self.tr)
            self.log(notice, 'WARNING')
            QMessageBox.warning(self, '电机操作已锁定', notice)
            return False
        if self.parameter_dialog is not None and self.parameter_dialog.isVisible():
            self.log('请先关闭电机参数窗口，再进行其他 CAN 操作。', 'WARNING')
            return False
        return self._ensure_robot_connection()

    def _ensure_robot_connection(self):
        # Opening sockets does not send commands or reconfigure CAN. Parameter
        # access may connect while ROS2 owns motion control.
        if self.robot is None:
            try:
                self.robot = self._create_robot_instance()
                for arm, channel in ((self.robot.left_arm, self.left_channel),
                                     (self.robot.right_arm, self.right_channel)):
                    arm.bus = InterlockedBus(arm.bus, channels=(channel,))
            except Exception as exc:
                self.log(f'CAN 初始化失败：{exc}', 'ERROR')
                return False
        return True

    def log(self, message: str, level: str = "INFO"):
        """输出日志

        Args:
            message: 日志消息
            level: 日志级别 (INFO, SUCCESS, WARNING, ERROR)
        """
        timestamp = datetime.now().strftime("%H:%M:%S")
        formatted_message = f"[{timestamp}] {message}"
        is_ros = message.startswith('[ROS]')
        self._log_entries.append((formatted_message, level, is_ros))
        if len(self._log_entries) > 1000:
            del self._log_entries[:-1000]
        if self._log_matches_filter(level, is_ros):
            self._append_colored_log(formatted_message, level)

        # 发送信号
        self.log_signal.emit(message, level)

    def start_worker(self, task: str, **kwargs):
        """启动工作线程

        Args:
            task: 任务类型
            **kwargs: 任务参数
        """
        silent = bool(kwargs.get('silent', False))
        if task != 'check_status' or not silent:
            self.stop_continuous_status_monitor(silent=False)
        if self.worker is not None and self.worker.isRunning():
            if silent:
                return
            self.log(self.tr("robot_page_task_running"), "WARNING")
            return
        if task == 'check_status':
            if self.parameter_dialog is not None and self.parameter_dialog.isVisible():
                if not silent:
                    self.log('请先关闭电机参数窗口，再检查电机状态。', 'WARNING')
                return
            if not self._ensure_robot_connection():
                if silent:
                    self.stop_continuous_status_monitor(silent=False)
                return
            if not silent:
                self._status_raw.clear()
                for side in (0, 1):
                    for motor_id in range(1, 9):
                        self.update_motor_status(side, motor_id, {'available': False, 'pending': True})
        elif not self._allow_direct_can():
            return

        # 创建并启动worker，传入robot实例
        self._home_stop_requested = False
        self.worker = RobotWorker(task, robot=self.robot, **kwargs)
        self.worker.log_signal.connect(self.log)
        self.worker.finished_signal.connect(self.on_worker_finished)
        self.worker.motor_status_signal.connect(self.update_motor_status)
        self.worker.error_signal.connect(self.on_motor_error)  # 连接错误信号
        self.worker.finished.connect(self._refresh_control_interlock)
        self.worker.start()
        self._refresh_control_interlock()

        if not silent:
            self.log(self.tr("robot_page_task_start").format(task=task), "INFO")

    def on_worker_finished(self, success: bool, message: str):
        """Worker完成回调"""
        silent_check = (
            self.worker is not None
            and self.worker.task == 'check_status'
            and bool(getattr(self.worker, 'task_params', {}).get('silent', False))
        )
        if silent_check:
            if self._continuous_last_ok is not success:
                self._continuous_last_ok = success
                self.log(f'[持续监控] {message}', 'SUCCESS' if success else 'WARNING')
            return
        if success:
            self.log(message, "SUCCESS")
        else:
            cancelled = (self.worker is not None and self.worker.task == 'go_home'
                         and getattr(self.worker, 'home_cancelled', False))
            self.log(message, 'INFO' if cancelled else 'ERROR')
            if self.worker is not None and self.worker.task == 'check_status':
                QMessageBox.warning(self, '电机缺失或状态检查异常', message)
            elif self.worker is not None and self.worker.task == 'go_home' and not cancelled:
                QMessageBox.warning(self, '回零未完成', message)

    def on_motor_error(self, arm_name: str, operation: str, error_details: str):
        """电机错误回调 - 弹窗告警

        Args:
            arm_name: 机械臂名称（右臂/左臂）
            operation: 操作描述
            error_details: 错误详情
        """
        # 弹出错误对话框
        msg_box = QMessageBox(self)
        msg_box.setIcon(QMessageBox.Icon.Critical)
        msg_box.setWindowTitle("电机错误")
        msg_box.setText(f"<b>{arm_name}: {operation}</b>")
        msg_box.setInformativeText(f"错误详情: {error_details}")
        msg_box.setStandardButtons(QMessageBox.StandardButton.Ok)
        msg_box.exec()

    def update_motor_status(self, can_channel: int, motor_id: int, info: dict):
        """更新电机状态"""
        if can_channel not in self.status_models or motor_id not in range(1, 9):
            return
        if info.get('pending', False):
            # Placeholder rows are not real feedback and must not satisfy the
            # hardware startup gate or preserve an earlier successful check.
            self._status_feedback.pop((can_channel, motor_id), None)
        else:
            self._status_feedback[(can_channel, motor_id)] = (dict(info), time.monotonic())
        self._refresh_missing_motor_hint()
        model = self.status_models[can_channel]
        row = motor_id - 1
        key = (can_channel, motor_id)
        if info.get('available') is False:
            self._status_raw.pop(key, None)
            pending = info.get('pending', False)
            offline_background, offline_foreground = self._position_colors(math.radians(10))
            english = self.current_language == 'en_US'
            pending_txt = 'Pending' if english else '等待检查'
            offline_txt = 'Missing / No reply' if english else '缺失 / 未响应'
            values = [motor_id, '—', '—', pending_txt if pending else offline_txt]
            for col, value in enumerate(values):
                index = model.index(row, col)
                model.setData(index, value)
                model.setData(index, None if pending else offline_background, Qt.ItemDataRole.BackgroundRole)
                model.setData(index, QColor('#7b889b') if pending else offline_foreground, Qt.ItemDataRole.ForegroundRole)
                model.setData(index, Qt.AlignmentFlag.AlignCenter, Qt.ItemDataRole.TextAlignmentRole)
                model.setData(index, ('Waiting for motor status check' if english else '等待检查电机状态') if pending else
                    (('Motor missing / no response; check power, wiring, CAN bus and motor ID: ' if english
                      else '电机缺失 / 未响应；请检查供电、硬件线路、CAN 接线与电机 ID；')
                     + info.get('error', 'timeout' if english else '反馈超时')), Qt.ItemDataRole.ToolTipRole)
            return
        for col in range(model.columnCount()):
            index = model.index(row, col)
            for role in (Qt.ItemDataRole.BackgroundRole, Qt.ItemDataRole.ForegroundRole, Qt.ItemDataRole.ToolTipRole):
                model.setData(index, None, role)
            model.setData(index, Qt.AlignmentFlag.AlignCenter, Qt.ItemDataRole.TextAlignmentRole)
        self._status_raw[key] = info.get('angle', 0.0)
        model.setData(model.index(row, 0), motor_id)
        self._render_status_values(*key)
        model.setData(model.index(row, 2), f"{info.get('temperature', 0.0):.1f}")
        fault = info.get('fault_status', '未知')
        if info.get('fault_code', 0):
            fault = f"故障 0x{info['fault_code']:X} · {fault}"
            for col in (0, 3):
                model.setData(model.index(row, col), QColor('#FDE2E2'), Qt.ItemDataRole.BackgroundRole)
                model.setData(model.index(row, col), QColor('#9F2424'), Qt.ItemDataRole.ForegroundRole)
        model.setData(model.index(row, 3), fault)
        model.setData(model.index(row, 3), fault, Qt.ItemDataRole.ToolTipRole)

    def _refresh_missing_motor_hint(self):
        missing = []
        for side, name in ((1, '左臂'), (0, '右臂')):
            for motor_id in range(1, 9):
                entry = self._status_feedback.get((side, motor_id))
                if entry and entry[0].get('available') is False and not entry[0].get('pending', False):
                    missing.append(f'{name} J{motor_id}')
        if missing:
            self.missing_motor_hint.setText(
                '未在线电机：' + '、'.join(missing) + '。'
                '请检查电机是否通电，线束及接头是否插紧，线束是否破损、断裂或接触不良；'
                '检查后点击“检查电机状态”重新检测。')
        else:
            self.missing_motor_hint.clear()
        self.missing_motor_hint.setVisible(bool(missing))

    @staticmethod
    def _position_colors(angle_rad):
        """Encode absolute distance from zero; units and sign cannot change severity."""
        degrees = abs(math.degrees(angle_rad))
        if degrees <= 1:
            return None, None
        # Continuous yellow -> orange -> red, saturated at 10 degrees.
        # The normal band is now deliberately tight around zero at ±1°.
        stops = ((1., '#FFF2B3'), (5., '#FFC078'), (10., '#EF6B64'))
        for (low, start), (high, end) in zip(stops, stops[1:]):
            if degrees <= high:
                weight = (degrees - low) / (high - low)
                a, b = QColor(start), QColor(end)
                color = QColor(*(round(x + (y - x) * weight) for x, y in
                                 zip(a.getRgb()[:3], b.getRgb()[:3])))
                return color, QColor('#542719')
        return QColor(stops[-1][1]), QColor('#542719')

    def _render_status_values(self, side, motor_id):
        raw = self._status_raw[(side, motor_id)]
        model = self.status_models[side]
        index = model.index(motor_id - 1, 1)
        value = math.degrees(raw) if self.position_unit == 'deg' else raw
        model.setData(index, f'{value:.3f}')
        background, foreground = self._position_colors(raw)
        model.setData(index, background, Qt.ItemDataRole.BackgroundRole)
        model.setData(index, foreground, Qt.ItemDataRole.ForegroundRole)
        degrees = math.degrees(raw)
        model.setData(index, f'距零点 {abs(degrees):.2f}°；黄色高亮阈值 ±1°，红色告警阈值 ±10°。'
                      + ('已超出阈值，颜色随偏差加深。' if abs(degrees) > 1 else '在阈值内。'),
                      Qt.ItemDataRole.ToolTipRole)

    def _refresh_status_units(self):
        for model in self.status_models.values():
            model.setHeaderData(1, Qt.Orientation.Horizontal, self.tr('position_deg') if self.position_unit == 'deg' else self.tr('position_rad'))
        for key in self._status_raw:
            self._render_status_values(*key)

    # ==================== 电机控制槽函数 ====================

    def on_enable_all_motors(self):
        """启用所有电机"""
        self.start_worker('enable_all')

    def on_disable_all_motors(self):
        """禁用所有电机"""
        self.start_worker('disable_all')

    def on_go_home(self):
        """回零"""
        if (self.worker is not None and self.worker.isRunning()
                and self.worker.task == 'go_home'):
            if not self._home_stop_requested:
                self._home_stop_requested = True
                self.worker.stop()
                self.log('已请求停止回零，正在停止电机并核验反馈。', 'INFO')
                self._refresh_control_interlock()
            return
        if not self._allow_direct_can():
            return
        answer = QMessageBox.question(
            self, '确认回零',
            '即将检查双臂 J1–J8 的当前位置，检查通过后开始慢速回零。\n\n'
            f'本次速度上限：{self.home_settings["home_speed_deg_s"]:g}°/s；CSP夹爪保留更低限速。\n\n'
            '回零完成或手动停止后，全部电机将自动失能、不再主动保持姿态；请确保机械臂有安全支撑。\n\n'
            '任一关节距零位超过90°时将禁止回零。请确认机械臂周围无障碍、人员已远离运动范围，是否继续？',
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No)
        if answer != QMessageBox.StandardButton.Yes:
            return
        self.start_worker('go_home', **self.home_settings)

    def on_set_zero(self):
        """设置零点"""
        if not self._allow_direct_can():
            return
        answer = QMessageBox.question(
            self, '确认设置零点',
            '请先将机器人双臂各关节手动旋转至正确的机械零位，并保持静止。\n\n'
            '本操作会将双臂 J1–J8 的当前位置设置为零点，改变后续位置参考；不会驱动机器人回零。\n\n'
            '确认已手动对准零位，继续设置？',
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No)
        if answer != QMessageBox.StandardButton.Yes:
            return
        self.start_worker('set_zero')

    def on_test_single_motor(self):
        """单电机测试"""
        if not self._allow_direct_can():
            return
        # 创建并显示单电机测试对话框
        dialog = SingleMotorTestDialog(self, config_manager=self.config_manager)
        self.single_motor_dialog = dialog
        dialog.command_signal.connect(self.on_single_motor_command)
        dialog.exec()
        self.single_motor_dialog = None

    def on_test_all_motors(self):
        """测试全部电机"""
        if not self._allow_direct_can():
            return
        answer = QMessageBox.question(
            self, '确认测试全部电机',
            '即将切换MIT模式、使能双臂电机，并逐轴执行测试运动（现有目标角度约17.2°）。\n\n'
            '请确认机械臂姿态安全、周围无障碍、人员已远离运动范围，是否开始？',
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No)
        if answer != QMessageBox.StandardButton.Yes:
            return
        self.start_worker('test_all')

    def on_motor_parameters(self):
        """Open the maintenance settings with the parameter table selected."""
        self.stop_continuous_status_monitor(silent=False)
        if self.maintenance_settings_dialog is not None and self.maintenance_settings_dialog.isVisible():
            self.maintenance_settings_dialog.tabs.setCurrentIndex(2)
            self.maintenance_settings_dialog.raise_()
            self.maintenance_settings_dialog.activateWindow()
            return
        editor = self._create_motor_parameter_editor()
        if editor is None:
            return
        dialog = MaintenanceSettingsDialog(
            self.home_settings, self.position_unit, self.velocity_unit, self,
            parameter_editor=editor)
        dialog.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose, True)
        dialog.tabs.setCurrentIndex(2)
        self.maintenance_settings_dialog = dialog
        self.parameter_dialog = editor
        self.set_enabled(False)
        dialog.finished.connect(lambda *_: self._embedded_settings_closed(editor, dialog))
        dialog.show()

    def _embedded_settings_closed(self, editor, dialog):
        if dialog is not None and dialog.result() == QDialog.DialogCode.Accepted:
            self.home_settings = dialog.settings()
            self.position_unit = dialog.position_unit.currentData()
            self.velocity_unit = dialog.velocity_unit.currentData()
            self._refresh_status_units()
        if editor is not None:
            editor.stop_for_parent_cleanup()
        if self.parameter_dialog is editor:
            self.parameter_dialog = None
        if self.maintenance_settings_dialog is dialog:
            self.maintenance_settings_dialog = None
        self.set_enabled(True)

    def _create_motor_parameter_editor(self):
        """Create the embedded editor after validating the installed SDK."""
        if self.parameter_dialog is not None and self.parameter_dialog.isVisible():
            return self.parameter_dialog
        if self.worker is not None and self.worker.isRunning():
            self.log('请等待当前电机任务完成后再打开参数窗口。', 'WARNING')
            return None
        if ((self.launch_stop_worker is not None and self.launch_stop_worker.isRunning())
                or self.ros_console.bridge.busy):
            self.log('请等待控制栈启动或停止完成后再打开参数窗口。', 'WARNING')
            return None
        # Older installed 1.5.0 builds predate the watchdog/current-limit API.
        # Do not guess the encoding or silently offer a partial parameter UI.
        specs = getattr(openarmx_arm_driver, 'PARAMETERS', ())
        watchdog = next((spec for spec in specs if spec.name == 'canTimeout'), None)
        current_limit = next((spec for spec in specs if spec.name == 'limit_cur'), None)
        if (not current_limit or not hasattr(openarmx_arm_driver, 'parameter_default')
                or not watchdog or getattr(watchdog, 'data_type', None) != 'uint32'
                or not all(hasattr(spec, 'data_type') and hasattr(spec, 'optional_read')
                           for spec in specs)):
            source = getattr(openarmx_arm_driver, '__file__', '未知路径')
            message = (f'当前加载的电机驱动缺少新版电流限制/看门狗参数支持：\n{source}\n\n'
                       '请将本机 openarmx_arm_driver 更新至最新安装包，'
                       '然后完全退出并重启上位机。尚未向电机发送任何参数命令。')
            self.log(message, 'ERROR')
            QMessageBox.critical(self, '驱动版本不兼容', message)
            return None
        if not self._ensure_robot_connection():
            return None
        return MotorParameterDialog(
            self.robot_name,
            {'left': self.robot.left_arm, 'right': self.robot.right_arm},
            parent=self,
        )

    def _parameter_dialog_closed(self, *_args):
        self.parameter_dialog = None
        if self.robot is not None:
            self.set_enabled(True)

    def on_single_motor_command(self, arm_name: str, motor_id: int, params: dict):
        """处理单电机控制命令

        Args:
            arm_name: 机械臂名称 ('right' 或 'left')
            motor_id: 电机ID
            params: MIT模式参数字典
        """
        arm_cn = "右臂" if arm_name == "right" else "左臂"

        # 检查是否是失能命令
        if params.get('disable', False):
            self.log(
                f"失能命令: {arm_cn} 电机 {motor_id}",
                "INFO"
            )
        else:
            # 正常控制命令，显示详细参数
            self.log(
                f"发送命令: {arm_cn} 电机 {motor_id} - "
                f"位置={params['position']:.3f}, "
                f"速度={params['velocity']:.3f}, "
                f"扭矩={params['torque']:.3f}, "
                f"Kp={params['kp']:.2f}, "
                f"Kd={params['kd']:.2f}",
                "INFO"
            )

        # 启动worker执行单电机控制
        self.start_worker(
            'single_motor_mit',
            arm_name=arm_name,
            motor_id=motor_id,
            params=params
        )

    def on_check_motor_status(self):
        """检查电机状态"""
        # A status query needs an UP SocketCAN interface.  Do not make users
        # navigate to the connection page just to recover from a DOWN link;
        # reuse its existing start action and keep the actual motor check
        # explicit so the user can see the interface startup result first.
        if not self._can_interfaces_ready():
            answer = QMessageBox.question(
                self, 'CAN接口未启动',
                f'当前绑定的 CAN 接口（{self.right_channel}、{self.left_channel}）'
                '未全部启动，暂时无法读取电机状态。\n\n'
                '是否现在启动 CAN 接口？启动完成后请再次点击“检查电机状态”。',
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.Yes)
            if answer != QMessageBox.StandardButton.Yes:
                return
            self.log('电机状态检查需要 CAN 接口，正在复用“设备与连接”的启动接口功能。', 'INFO')
            self.can_action_requested.emit('start')
            # on_start_can() is synchronous and shows its own success/failure
            # result.  Refresh the cards and leave the check as a deliberate
            # second action, avoiding a query while the link is settling.
            self.refresh_connections()
            if self._can_interfaces_ready():
                self.log('CAN 接口已启动，请再次点击“检查电机状态”。', 'SUCCESS')
            else:
                self.log('CAN 接口未全部启动，暂不检查电机状态。', 'WARNING')
            return
        # 传递通道信息用于日志显示
        self.start_worker('check_status', right_channel=self.right_channel, left_channel=self.left_channel)

    def toggle_continuous_status_monitor(self, checked: bool):
        """开启或关闭 2 Hz 只读持续电机状态监控"""
        if not checked:
            self.stop_continuous_status_monitor(silent=False)
            return
        if self.parameter_dialog is not None and self.parameter_dialog.isVisible():
            self.log('请先关闭电机参数窗口，再开启持续监控。', 'WARNING')
            self.stop_continuous_status_monitor(silent=True)
            return
        if not self._can_interfaces_ready():
            answer = QMessageBox.question(
                self, 'CAN接口未启动',
                f'当前绑定的 CAN 接口（{self.right_channel}、{self.left_channel}）'
                '未全部启动，暂时无法持续读取电机状态。\n\n'
                '是否现在启动 CAN 接口？启动完成后请再次点击“持续监控电机状态”。',
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.Yes)
            self.stop_continuous_status_monitor(silent=True)
            if answer == QMessageBox.StandardButton.Yes:
                self.log('持续监控需要 CAN 接口，正在复用“设备与连接”的启动接口功能。', 'INFO')
                self.can_action_requested.emit('start')
                self.refresh_connections()
            return
        self._continuous_status_active = True
        self._continuous_last_ok = None
        self.log('已开启电机状态持续监控（约 2 Hz 只读轮询，不发送任何运动或使能指令）。', 'INFO')
        self.continuous_status_timer.start()
        self._refresh_control_interlock()
        self._poll_continuous_motor_status()

    def stop_continuous_status_monitor(self, silent: bool = True):
        """停止持续监控并等待当前只读轮询安全退出"""
        was_active = self._continuous_status_active
        self._continuous_status_active = False
        self._continuous_last_ok = None
        if hasattr(self, 'continuous_status_timer'):
            self.continuous_status_timer.stop()
        if hasattr(self, 'btn_continuous_status') and self.btn_continuous_status.isChecked():
            self.btn_continuous_status.blockSignals(True)
            self.btn_continuous_status.setChecked(False)
            self.btn_continuous_status.blockSignals(False)
        if (self.worker is not None and self.worker.isRunning()
                and self.worker.task == 'check_status'
                and bool(getattr(self.worker, 'task_params', {}).get('silent', False))):
            self.worker.stop()
            self.worker.wait(800)
        if was_active and not silent:
            self.log('已停止电机状态持续监控。', 'INFO')
        if was_active:
            self._refresh_control_interlock()

    def _poll_continuous_motor_status(self):
        """定时触发一次单飞只读状态轮询"""
        if not self._continuous_status_active:
            return
        if self.parameter_dialog is not None and self.parameter_dialog.isVisible():
            self.stop_continuous_status_monitor(silent=False)
            return
        if self.worker is not None and self.worker.isRunning():
            return
        self.start_worker(
            'check_status',
            right_channel=self.right_channel,
            left_channel=self.left_channel,
            silent=True,
            timeout=0.08,
        )

    def _can_interfaces_ready(self):
        """Return whether both CAN channels assigned to this robot are UP."""
        from openarmx_manager.utils.can_detector import CANDetector
        try:
            return all(
                (data := CANDetector.check_can_status(channel)).get('exists', False)
                and data.get('state') == 'UP'
                for channel in (self.right_channel, self.left_channel)
            )
        except Exception as exc:
            self.log(f'检查 CAN 接口状态失败：{exc}', 'WARNING')
            return False

    def cleanup(self):
        """清理资源"""
        self.stop_continuous_status_monitor(silent=True)
        if hasattr(self, 'ros_console'):
            self.ros_console.auto_connect_timer.stop()
        if self.worker is not None and self.worker.isRunning():
            return False
        if self.launch_stop_worker is not None and self.launch_stop_worker.isRunning():
            return False
        if hasattr(self, 'ros_console') and not self.ros_console.bridge.close_idle():
            return False
        self.interlock_timer.stop()
        if hasattr(self, 'ros_console'):
            self.ros_console.timer.stop()

        if self.parameter_dialog is not None:
            self.parameter_dialog.stop_for_parent_cleanup()
            self.parameter_dialog = None
        if self.maintenance_settings_dialog is not None:
            self.maintenance_settings_dialog.close()
            self.maintenance_settings_dialog = None

        # 关闭Robot实例
        if self.robot is not None:
            try:
                self.robot.shutdown()
            except:
                pass
            self.robot = None

        self.log(self.tr("robot_page_cleanup").format(robot_name=self.robot_name), "INFO")
        return True
