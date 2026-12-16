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
@File    :   MainUI_MultiRobot.py
@Time    :   2026/01/05 18:46:24
@Author  :   Wei Lindong 
@Desc    :   多机器人管理主界面
'''



import yaml
from pathlib import Path
from PySide6.QtWidgets import (QMainWindow, QTabWidget, QMessageBox, QDialog,
                               QInputDialog, QDialogButtonBox, QMenu, QWidget, QVBoxLayout, QHBoxLayout, QLabel, QLineEdit, QPushButton, QApplication)
from PySide6.QtCore import Qt, QTimer, QSize
from PySide6.QtGui import QAction, QIcon
from PySide6.QtWidgets import QToolButton

from openarmx_manager.ui.ui.ui_MainUI import Ui_MainWindow
from openarmx_manager.ui.RobotPage import RobotPage
from openarmx_manager.ui.SettingsDialog import SettingsDialog
from openarmx_manager.config.config_manager import ConfigManager
from openarmx_manager.utils.can_detector import CANDetector
from openarmx_manager.utils.ros_control_interlock import control_interlock_state, interlock_notice
from openarmx_manager.utils.ros_console_bridge import validate_channels
from openarmx_manager.ui.i18n import normalize_language, translate_key, translate_widget_tree

# 导入CAN管理函数
from openarmx_arm_driver import (
    get_all_can_interfaces,
    get_available_can_interfaces,
    check_can_interface_type,
    enable_can_interface,
    disable_can_interface,
    verify_can_interface
)


class MainUI_MultiRobot(QMainWindow):
    """多机器人管理主界面"""

    def __init__(self):
        super().__init__()

        # 配置管理器
        self.config_manager = ConfigManager()

        # 当前语言
        self.current_language = normalize_language(self.config_manager.get_language())

        # 翻译字典
        self.translations = self.load_translations()

        # sudo密码（内存中）
        self.sudo_password = None

        # 机器人页面列表
        self.robot_pages = []

        # 欢迎页面组件引用
        self.welcome_label = None
        self.welcome_tab_index = None

        # UI设置
        self.ui = Ui_MainWindow()
        self.ui.setupUi(self)
        screen = self.screen()
        avail = screen.availableGeometry() if screen is not None else None
        if avail is not None and avail.width() > 0 and avail.height() > 0:
            self.resize(min(1380, int(avail.width() * 0.92)), min(880, int(avail.height() * 0.90)))
        else:
            self.resize(1360, 860)
        self.setMinimumSize(780, 580)
        from openarmx_manager.ui.console_style import apply_console_style
        apply_console_style(self)
        self._closing_pages = set()
        self._exit_requested = False
        self.close_timer = QTimer(self)
        self.close_timer.setInterval(200)
        self.close_timer.timeout.connect(self._poll_closing)

        # 隐藏原有的中央部件内容
        self.hide_original_widgets()

        # 创建标签页管理器
        self.tab_widget = QTabWidget()
        self.tab_widget.setTabsClosable(True)
        self.tab_widget.tabCloseRequested.connect(self.on_close_robot_tab)
        self.setCentralWidget(self.tab_widget)

        # 设置菜单
        self.setup_menus()
        self.setup_brand_header()
        self.add_robot_button = QPushButton('＋ 添加机器人')
        self.add_robot_button.setObjectName('addRobotButton')
        self.add_robot_button.setCursor(Qt.CursorShape.PointingHandCursor)
        self.add_robot_button.clicked.connect(self.on_add_robot)
        self.tab_widget.setCornerWidget(self.add_robot_button, Qt.Corner.TopRightCorner)
        self.tab_widget.currentChanged.connect(self._update_advanced_actions)
        self._update_advanced_actions()

        # 应用翻译
        self._update_ui_texts()
        self.interlock_timer = QTimer(self)
        self.interlock_timer.setInterval(1500)
        self.interlock_timer.timeout.connect(self._refresh_can_interlock)
        self.interlock_timer.start()
        self._refresh_can_interlock()

        # 设置窗口图标
        self.load_icon()

        # 欢迎页面
        self.add_welcome_page()

        self.log_to_current_page(self.tr("log_startup"), "SUCCESS")
        self.log_to_current_page(self.tr("log_waiting"), "INFO")

        # 首次运行检测
        self.check_first_run()

    def setup_brand_header(self):
        from openarmx_manager.ui.console_style import line_icon
        header = QWidget()
        header.setObjectName('brandHeader')
        row = QHBoxLayout(header)
        row.setContentsMargins(20, 6, 20, 6)
        icon = QLabel()
        icon.setPixmap(line_icon('robot', '#263c59').pixmap(23, 23))
        row.addWidget(icon)
        brand = QLabel('OpenArmX')
        brand.setObjectName('brandName')
        row.addWidget(brand)
        # Preserve all menu actions and translations in the branded header.
        self.ui.menubar.setNativeMenuBar(False)
        row.addWidget(self.ui.menubar)
        row.addStretch()
        self.brand_note = QLabel()
        self.brand_note.setObjectName('brandNote')
        row.addWidget(self.brand_note)
        # The language menu is presented as one consistent line icon in the
        # branded header instead of another text-heavy top-level menu.
        self.ui.menubar.removeAction(self.ui.menu_2.menuAction())
        self.language_button = QToolButton()
        self.language_button.setObjectName('languageButton')
        self.language_button.setIcon(line_icon('language', '#61718c'))
        self.language_button.setIconSize(QSize(20, 20))
        self.language_button.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        self.language_button.setPopupMode(QToolButton.ToolButtonPopupMode.InstantPopup)
        self.language_button.setMenu(self.ui.menu_2)
        self.language_button.setCursor(Qt.CursorShape.PointingHandCursor)
        row.addWidget(self.language_button)
        self.setMenuWidget(header)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, 'brand_note'):
            self.brand_note.setVisible(self.width() >= 940)

    def hide_original_widgets(self):
        """隐藏原UI文件中的控件"""
        # 隐藏所有groupBox和控件
        if hasattr(self.ui, 'centralwidget'):
            for child in self.ui.centralwidget.findChildren(QWidget):
                child.setVisible(False)

    def add_welcome_page(self):
        """添加欢迎页面"""
        welcome_widget = QWidget()
        layout = QVBoxLayout(welcome_widget)
        layout.setContentsMargins(28, 24, 28, 24)
        layout.setSpacing(0)
        content = QWidget()
        content.setMaximumWidth(800)
        content_layout = QVBoxLayout(content)
        content_layout.setContentsMargins(0, 0, 0, 0)
        content_layout.setSpacing(0)

        self.welcome_label = QLabel()
        self.welcome_label.setObjectName('welcomeHeading')
        self.welcome_label.setWordWrap(True)
        self.welcome_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        content_layout.addWidget(self.welcome_label)
        content_layout.addSpacing(10)
        self.welcome_greeting_label = QLabel()
        self.welcome_greeting_label.setObjectName('welcomeGuide')
        self.welcome_greeting_label.setWordWrap(True)
        self.welcome_greeting_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        content_layout.addWidget(self.welcome_greeting_label)
        content_layout.addSpacing(24)
        self.welcome_add_robot_button = QPushButton()
        self.welcome_add_robot_button.setObjectName('welcomeAddRobotButton')
        self.welcome_add_robot_button.setMinimumWidth(240)
        self.welcome_add_robot_button.setCursor(Qt.CursorShape.PointingHandCursor)
        self.welcome_add_robot_button.clicked.connect(self.on_add_robot)
        content_layout.addWidget(self.welcome_add_robot_button, 0, Qt.AlignmentFlag.AlignHCenter)
        content_layout.addSpacing(28)
        self.welcome_guide_label = QLabel()
        self.welcome_guide_label.setObjectName('welcomeGuide')
        self.welcome_guide_label.setWordWrap(True)
        self.welcome_guide_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        content_layout.addWidget(self.welcome_guide_label)
        self._update_welcome_texts()

        layout.addStretch()
        center_row = QHBoxLayout()
        center_row.addStretch(1)
        center_row.addWidget(content, 8)
        center_row.addStretch(1)
        layout.addLayout(center_row)
        layout.addStretch()

        self.welcome_tab_index = self.tab_widget.addTab(welcome_widget, self.tr("welcome_tab_title"))

    def _update_welcome_texts(self):
        self.welcome_label.setText(self.tr('welcome_title'))
        self.welcome_greeting_label.setText(self.tr('welcome_greeting'))
        self.welcome_add_robot_button.setText('＋  ' + self.tr('action_add_robot'))
        self.welcome_add_robot_button.setAccessibleName(self.tr('action_add_robot'))
        self.welcome_guide_label.setText(
            f'<h3>{self.tr("welcome_quick_start")}</h3>'
            f'<p>{self.tr("welcome_step1")}</p>'
            f'<p>{self.tr("welcome_step2")}</p>'
            f'<p>{self.tr("welcome_step3")}</p>')

    def setup_menus(self):
        """设置菜单栏"""
        # 移除原有的"开始"菜单
        self.ui.menubar.removeAction(self.ui.menu.menuAction())

        # 1. 创建"机器人"菜单
        self.robot_menu = QMenu(self.tr("menu_robot"), self)
        self.ui.menubar.insertMenu(self.ui.menu_2.menuAction(), self.robot_menu)

        # 添加机器人
        self.action_add_robot = QAction(self.tr("action_add_robot"), self)
        self.action_add_robot.triggered.connect(self.on_add_robot)
        self.robot_menu.addAction(self.action_add_robot)

        # CAN 操作集中到每个机器人的“设备与连接”页面。
        # QAction 继续复用既有实现及互锁，不再创建重复的顶部菜单。
        self.action_start_can = QAction(self.tr("start_can"), self)
        self.action_stop_can = QAction(self.tr("stop_can"), self)
        self.action_check_can = QAction(self.tr("check_can"), self)

        self.action_start_can.triggered.connect(self.on_start_can)
        self.action_stop_can.triggered.connect(self.on_stop_can)
        self.action_check_can.triggered.connect(self.on_check_can_status)
        # Compatibility holders for callers that still inspect these actions.
        # They are deliberately not inserted into the visible menu bar.
        self.can_menu = QMenu(self.tr("menu_can"), self)
        self.can_menu.addActions([self.action_start_can, self.action_stop_can, self.action_check_can])

        # 电机参数入口移至机器人侧栏底部。
        self.action_motor_parameters = QAction("电机内部参数", self)
        self.action_motor_parameters.triggered.connect(self.on_motor_parameters)
        self.advanced_menu = QMenu("高级", self)
        self.advanced_menu.addAction(self.action_motor_parameters)

        # 3. 创建"设置"菜单
        self.settings_menu = QMenu(self.tr("menu_settings"), self)
        self.ui.menubar.insertMenu(self.ui.menu_2.menuAction(), self.settings_menu)

        # 设置和退出
        self.action_settings = QAction(self.tr("action_preferences"), self)
        self.action_settings.triggered.connect(self.on_show_settings)
        self.settings_menu.addAction(self.action_settings)
        self.settings_menu.addSeparator()

        self.action_exit = QAction(self.tr("action_exit"), self)
        self.action_exit.triggered.connect(self.close)
        self.settings_menu.addAction(self.action_exit)

        # 语言菜单和帮助菜单保持原有连接
        self.ui.action_3.triggered.connect(self.on_show_about)
        self.ui.action_4.triggered.connect(self.on_set_chinese)
        self.ui.action_5.triggered.connect(self.on_set_english)
        self.ui.action_6.setVisible(False)
        self.ui.action_7.setVisible(False)
        from openarmx_manager.ui.console_style import line_icon
        language_action = self.ui.menu_2.menuAction()
        language_action.setIcon(line_icon('language', '#61718c'))
        language_action.setStatusTip(self.tr('menu_language'))

    def load_icon(self):
        """加载窗口图标"""
        # 使用相对于当前文件的路径
        icon_path = Path(__file__).parent / 'texture' / 'icon.png'
        if icon_path.exists():
            self.setWindowIcon(QIcon(str(icon_path)))
            self.log_to_current_page(self.tr("log_icon_loaded").format(icon_name=icon_path.name), "SUCCESS")
        else:
            # 如果找不到，尝试使用 .ico 格式
            icon_path = Path(__file__).parent / 'texture' / 'icon.ico'
            if icon_path.exists():
                self.setWindowIcon(QIcon(str(icon_path)))
                self.log_to_current_page(self.tr("log_icon_loaded").format(icon_name=icon_path.name), "SUCCESS")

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

    def log_to_current_page(self, message: str, level: str = "INFO"):
        """输出日志到当前页面"""
        current_widget = self.tab_widget.currentWidget()
        if isinstance(current_widget, RobotPage):
            current_widget.log(message, level)
        else:
            # 如果当前不是机器人页面，输出到控制台
            print(f"[{level}] {message}")

    # ==================== 机器人管理 ====================

    def on_add_robot(self):
        """添加机器人"""
        # 检测CAN接口
        interfaces = CANDetector.detect_can_interfaces()

        if len(interfaces) < 2:
            if self.current_language == 'en_US':
                reply = QMessageBox.question(
                    self, 'Create Offline Workspace',
                    'Fewer than 2 CAN interfaces detected. Create an offline / Fake simulation workspace?\n'
                    'Creating the page will not connect to motors; real hardware launch still requires CAN and motor checks.',
                    QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No, QMessageBox.StandardButton.No)
            else:
                reply = QMessageBox.question(self, '创建离线工作区',
                    '未检测到两个 CAN 接口。是否先创建离线 / Fake 仿真工作区？\n'
                    '创建页面不会连接电机；真机启动仍需通过 CAN 和电机反馈检查。',
                    QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No, QMessageBox.StandardButton.No)
            if reply == QMessageBox.StandardButton.Yes:
                used = {channel for page in self.robot_pages for channel in (page.right_channel, page.left_channel)}
                index = 0
                while {f'can{index}', f'can{index + 1}'} & used:
                    index += 2
                number = len(self.robot_pages) + 1
                name = self.tr('robot_add_default_name').format(number=number)
                self.add_robot_page(name, f'can{index}', f'can{index + 1}', number, True)
            return

        # 显示配置选择对话框
        config_dialog = QMessageBox(self)
        config_dialog.setWindowTitle(self.tr("robot_add_config_title"))
        config_dialog.setText(self.tr("robot_add_config_prompt").format(
            count=len(interfaces),
            interfaces=', '.join(interfaces)
        ))
        config_dialog.setIcon(QMessageBox.Icon.Question)

        auto_btn = config_dialog.addButton(
            self.tr("robot_add_auto_config_recommended"),
            QMessageBox.ButtonRole.AcceptRole,
        )
        auto_width = max(180, auto_btn.fontMetrics().horizontalAdvance(auto_btn.text()) + 64)
        self._style_recommended_button(auto_btn, auto_width)
        manual_btn = config_dialog.addButton(self.tr("robot_add_manual_config"), QMessageBox.ButtonRole.RejectRole)
        manual_width = max(110, manual_btn.fontMetrics().horizontalAdvance(manual_btn.text()) + 32)
        manual_btn.setMinimumWidth(manual_width)
        cancel_btn = config_dialog.addButton(QMessageBox.StandardButton.Cancel)
        if cancel_btn is not None:
            cancel_btn.setText(self.tr("cancel") if self.tr("cancel") != "cancel" else ("Cancel" if self.current_language == "en_US" else "取消"))
            cancel_btn.setMinimumWidth(max(86, cancel_btn.fontMetrics().horizontalAdvance(cancel_btn.text()) + 32))
        config_dialog.setDefaultButton(auto_btn)
        auto_btn.setFocus()
        config_dialog.adjustSize()

        config_dialog.exec()
        clicked_button = config_dialog.clickedButton()

        if clicked_button == auto_btn:
            # 自动配置
            self.add_robot_auto_config(interfaces)
        elif clicked_button == manual_btn:
            # 手动配置
            self.add_robot_manual_config(interfaces)

    def add_robot_auto_config(self, interfaces):
        """自动配置添加机器人"""
        # 自动配对CAN接口
        pairs = CANDetector.auto_pair_can_interfaces(interfaces)

        if not pairs:
            QMessageBox.warning(
                self,
                self.tr("can_config_failed_title"),
                self.tr("can_config_failed_msg")
            )
            return

        # 找出未使用的配对
        used_interfaces = set()
        for page in self.robot_pages:
            used_interfaces.add(page.right_channel)
            used_interfaces.add(page.left_channel)

        available_pair = None
        for pair in pairs:
            if pair[0] not in used_interfaces and pair[1] not in used_interfaces:
                available_pair = pair
                break

        if not available_pair:
            QMessageBox.warning(
                self,
                self.tr("can_no_available_pair_title"),
                self.tr("can_no_available_pair_msg")
            )
            return

        # 让用户输入机器人名称
        robot_index = len(self.robot_pages) + 1
        default_name = self.tr("robot_add_default_name").format(number=robot_index)
        robot_name, ok = self._get_robot_name(
            self.tr("robot_add_auto_pair_info").format(
                right=available_pair[0],
                left=available_pair[1]
            ),
            default_name,
        )

        if not ok or not robot_name:
            return

        # 检查是否使用默认名称
        use_default_name = (robot_name == default_name)

        # 创建机器人页面
        self.add_robot_page(robot_name, available_pair[0], available_pair[1], robot_index, use_default_name)

    def _get_robot_name(self, prompt, default_name):
        """显示机器人名称输入框，并将默认焦点放在确定按钮上。"""
        dialog = QInputDialog(self)
        dialog.setWindowTitle(self.tr("robot_add_title"))
        dialog.setLabelText(prompt)
        dialog.setInputMode(QInputDialog.InputMode.TextInput)
        dialog.setTextValue(default_name)

        def focus_ok_button():
            button_box = dialog.findChild(QDialogButtonBox)
            if button_box is None:
                return
            ok_button = button_box.button(QDialogButtonBox.StandardButton.Ok)
            if ok_button is not None:
                self._style_recommended_button(ok_button, 88)
                ok_button.setDefault(True)
                ok_button.setAutoDefault(True)
                ok_button.setFocus()

        QTimer.singleShot(0, focus_ok_button)
        dialog.exec()
        return dialog.textValue(), dialog.result() == QDialog.DialogCode.Accepted

    @staticmethod
    def _style_recommended_button(button, minimum_width):
        """统一设置推荐操作按钮的强调样式和最小宽度。"""
        button.setObjectName("primaryButton")
        button.setMinimumWidth(minimum_width)
        button.setStyleSheet(
            "QPushButton { background:#4561cf; color:white; border:1px solid #4561cf; "
            "border-radius:7px; font-weight:600; padding:7px 16px; min-height:28px; }"
            "QPushButton:hover { background:#3854c2; border-color:#3854c2; }"
            "QPushButton:pressed { background:#2f48ac; border-color:#2f48ac; }"
            "QPushButton:focus { border:2px solid #263f9c; }"
        )

    def add_robot_manual_config(self, interfaces):
        """手动配置添加机器人"""
        # 让用户输入机器人名称
        robot_index = len(self.robot_pages) + 1
        default_name = self.tr("robot_add_default_name").format(number=robot_index)
        robot_name, ok = self._get_robot_name(self.tr("robot_add_name_prompt"), default_name)

        if not ok or not robot_name:
            return

        # 检查是否使用默认名称
        use_default_name = (robot_name == default_name)

        # 让用户选择右臂CAN通道
        right_channel, ok = QInputDialog.getItem(
            self,
            self.tr("robot_add_select_right"),
            self.tr("robot_add_select_right_prompt"),
            interfaces,
            0,
            False
        )

        if not ok:
            return

        # 让用户选择左臂CAN通道
        available_left = [iface for iface in interfaces if iface != right_channel]
        if not available_left:
            QMessageBox.warning(
                self,
                self.tr("can_no_left_channel_title"),
                self.tr("can_no_left_channel_msg")
            )
            return

        left_channel, ok = QInputDialog.getItem(
            self,
            self.tr("robot_add_select_left"),
            self.tr("robot_add_select_left_prompt"),
            available_left,
            0,
            False
        )

        if not ok:
            return

        # 验证配对
        valid, error_msg = CANDetector.validate_can_pair(right_channel, left_channel)
        if not valid:
            QMessageBox.warning(
                self,
                self.tr("can_config_invalid_title"),
                error_msg
            )
            return

        # 创建机器人页面
        self.add_robot_page(robot_name, right_channel, left_channel, robot_index, use_default_name)

    def add_robot_page(self, robot_name: str, right_channel: str, left_channel: str, robot_index: int = None, use_default_name: bool = False):
        """添加机器人页面

        Args:
            robot_name: 机器人名称
            right_channel: 右臂CAN通道
            left_channel: 左臂CAN通道
            robot_index: 机器人编号（用于默认名称）
            use_default_name: 是否使用默认名称
        """
        try:
            validate_channels(right_channel, left_channel, self.robot_pages)
        except ValueError as error:
            QMessageBox.warning(self, 'CAN 分配冲突', str(error))
            return
        # 创建页面
        robot_page = RobotPage(robot_name, right_channel, left_channel, self.config_manager, robot_index, use_default_name)
        robot_page.can_action_requested.connect(self._dispatch_can_action)
        robot_page.set_enabled(True)  # 启用控件

        # 添加到标签页
        index = self.tab_widget.addTab(robot_page,
            f'{robot_name} · {self.tr("right_arm")} {right_channel} / {self.tr("left_arm")} {left_channel}')
        self.tab_widget.setCurrentIndex(index)

        # 保存到列表
        self.robot_pages.append(robot_page)

        robot_page.log(self.tr("log_robot_added").format(robot_name=robot_name), "SUCCESS")

    def on_close_robot_tab(self, index: int):
        """关闭机器人标签页"""
        # 不允许关闭欢迎页面（索引0）
        if index == 0:
            return

        widget = self.tab_widget.widget(index)
        if isinstance(widget, RobotPage):
            reply = QMessageBox.question(
                self,
                self.tr("robot_close_confirm_title"),
                self.tr("robot_close_confirm_msg").format(name=widget.robot_name),
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No
            )

            if reply == QMessageBox.StandardButton.Yes:
                self._request_page_close(widget)

    def _page_has_task(self, page):
        return any(worker is not None and worker.isRunning() for worker in (page.worker, page.launch_stop_worker)) or (
            page.parameter_dialog is not None and page.parameter_dialog.worker is not None and page.parameter_dialog.worker.isRunning())

    @staticmethod
    def _residual_ros_nodes(page):
        """Return OpenArmX ROS nodes still visible during page shutdown.

        ``bridge.running`` only tracks processes launched by this GUI.  The
        graph can also contain nodes started from a terminal or left behind
        after a backend reconnect, so include the known control-stack and
        pipeline node names in the close guard.
        """
        bridge = page.ros_console.bridge
        known = ('controller_manager', 'joint_state_broadcaster',
                 'forward_position_controller', 'forward_velocity_controller',
                 'joint_trajectory_controller', 'torque_guard_jtc',
                 'jtc_backend', 'cartesian_controller',
                 'cartesian_trajectory_controller', 'controller_mux',
                 'mit_joint_trajectory_controller',
                 'mit_cartesian_trajectory_controller',
                 'mit_trajectory_adapter', 'move_group',
                 'openarmx_teleop_bridge_vr_node',
                 'openarmx_cartesian_vr_adapter', 'vr_cartesian_rt_mapper',
                 'openarmx_cartesian_trajectory',
                 'openarmx_cartesian_trajectory_action')
        return sorted(node for node in bridge.nodes if any(token in node for token in known))

    def _request_page_close(self, page):
        if self._page_has_task(page):
            QMessageBox.information(self, '正在执行任务', '请等待电机或参数事务完成后再关闭页面。')
            return False
        bridge = page.ros_console.bridge
        bridge.reconcile_unknown()
        bridge_owned = any(bridge.running.values()) or bridge.busy
        residual = self._residual_ros_nodes(page)
        if bridge.active and (bridge_owned or residual):
            node_note = ('\n检测到节点：' + '、'.join(residual[:8]) +
                         ('……' if len(residual) > 8 else '')) if residual else ''
            answer = QMessageBox.question(self, '关闭前确认安全', page.robot_name +
                ' 的 ROS 控制节点仍在运行。确认机械臂已有安全支撑，并停止本软件启动的节点后退出？' +
                node_note + '\n外部启动的节点不会被本软件强制终止。',
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No, QMessageBox.StandardButton.No)
            if answer != QMessageBox.StandardButton.Yes:
                return False
            if bridge.ready and bridge_owned:
                bridge.send('stop_control')
            page.log('正在停止本页面启动的 ROS 节点，请等待清理完成后退出…', 'INFO')
        elif bridge_owned or residual:
            node_note = ('\n检测到节点：' + '、'.join(residual[:8]) +
                         ('……' if len(residual) > 8 else '')) if residual else ''
            answer = QMessageBox.question(self, '关闭前确认', page.robot_name +
                ' 的 ROS 节点仍可能在运行，但 ROS 后台当前不可用，无法由本软件确认并停止。' +
                node_note + '\n是否仍要退出？建议先从 ROS2 Launch 或终端停止这些节点。',
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No)
            if answer != QMessageBox.StandardButton.Yes:
                return False
        elif bridge.active and bridge.busy:
            QMessageBox.information(self, '正在停止 ROS 节点', '请等待 ROS 节点停止完成后再关闭。')
            return False
        self._closing_pages.add(page)
        self.statusBar().show()
        self.statusBar().showMessage('正在停止 ROS 节点并清理进程组，完成后将自动关闭…')
        self.close_timer.start()
        self._poll_closing()
        return True

    def _poll_closing(self):
        for page in tuple(self._closing_pages):
            if page.cleanup():
                self._closing_pages.discard(page)
                if page in self.robot_pages:
                    self.robot_pages.remove(page)
                index = self.tab_widget.indexOf(page)
                if index >= 0:
                    self.tab_widget.removeTab(index)
                page.deleteLater()
        if not self._closing_pages:
            self.close_timer.stop()
            self.statusBar().clearMessage()
            self.statusBar().hide()
            if self._exit_requested:
                QTimer.singleShot(0, self.close)

    # ==================== CAN接口操作 ====================

    def _dispatch_can_action(self, operation):
        actions = {'start': self.action_start_can, 'stop': self.action_stop_can,
                   'check': self.action_check_can}
        action = actions.get(operation)
        if action is not None:
            action.trigger()
        for page in self.robot_pages:
            page.refresh_connections()

    def _update_advanced_actions(self, *_args):
        page = self.tab_widget.currentWidget()
        ready = isinstance(page, RobotPage)
        busy = ready and ((page.worker is not None and page.worker.isRunning()) or page.ros_console.bridge.busy)
        self.action_motor_parameters.setEnabled(ready and not busy)
        self.action_motor_parameters.setStatusTip(
            '请先选择机器人页面。' if not ready else
            ('请等待当前电机任务完成。' if busy else
             '读写当前机器人的内部参数；写入及保存 Flash 前请停止运动。'))

    def on_motor_parameters(self):
        page = self.tab_widget.currentWidget()
        if not isinstance(page, RobotPage):
            QMessageBox.information(self, '请选择机器人', '请先添加并选择需要调参的机器人页面。')
            return
        page.on_motor_parameters()

    def _refresh_can_interlock(self):
        if self.isMinimized():
            return
        self._update_advanced_actions()
        state = control_interlock_state(max_age=1.2)
        pending = any(page.ros_console.bridge.busy for page in self.robot_pages)
        for action in (self.action_start_can, self.action_stop_can):
            action.setEnabled(not state.blocked and not pending)
            tip = action.text() + ('：请等待控制栈启动/停止完成。' if pending else '：请先关闭真机 OpenArmX ROS2 控制栈后再使用。')
            action.setToolTip(tip if state.blocked or pending else '')
            action.setStatusTip(tip if state.blocked or pending else '')
        # Keep the warning on the robot page only; no duplicate footer.
        self.statusBar().clearMessage()
        self.statusBar().hide()

    def _allow_can_reconfiguration(self):
        state = control_interlock_state()
        if state.blocked:
            self._refresh_can_interlock()
            QMessageBox.warning(self, 'CAN 操作已锁定', interlock_notice(state, self.tr))
            return False
        if any(page.ros_console.bridge.busy for page in getattr(self, 'robot_pages', [])):
            QMessageBox.warning(self, 'CAN 操作已锁定', '请等待控制栈启动/停止完成。')
            return False
        if any((page.worker is not None and page.worker.isRunning()) or page.parameter_dialog is not None
               for page in getattr(self, 'robot_pages', [])):
            QMessageBox.warning(self, 'CAN 操作已锁定', '请等待电机任务完成，并关闭电机参数窗口后再重配 CAN。')
            return False
        return True

    def _enter_can_busy(self, operation: str, busy_label: str):
        if not isinstance(self, QMainWindow):
            return []
        saved = []
        for page in getattr(self, 'robot_pages', []):
            btn = getattr(page, 'can_buttons', {}).get(operation)
            if btn is not None:
                saved.append((btn, btn.text(), btn.cursor(), btn.isEnabled()))
                btn.setProperty('_flash_orig_text', None)
                btn.setText(busy_label)
                btn.setEnabled(False)
        self.setCursor(Qt.CursorShape.WaitCursor)
        QApplication.processEvents()
        return saved

    def _exit_can_busy(self, saved):
        if not isinstance(self, QMainWindow):
            return
        self.unsetCursor()
        for btn, orig_text, orig_cursor, orig_enabled in saved:
            try:
                btn.setText(orig_text)
                btn.setCursor(orig_cursor)
                btn.setEnabled(orig_enabled)
            except RuntimeError:
                pass
        for page in getattr(self, 'robot_pages', []):
            page._refresh_control_interlock()

    def on_start_can(self):
        """启动CAN接口"""
        if not self._allow_can_reconfiguration():
            return
        # 获取sudo密码
        password = self.get_sudo_password()
        if password is None:
            self.log_to_current_page("未获取到密码，操作取消", "ERROR")
            return

        busy_text = 'Starting…' if getattr(self, 'current_language', 'zh_CN') == 'en_US' else '正在启动…'
        saved_ui = self._enter_can_busy('start', busy_text)
        self.log_to_current_page("开始启动CAN接口...", "INFO")
        if isinstance(self, QMainWindow):
            QApplication.processEvents()

        try:
            # 1. 检测所有CAN接口
            all_interfaces = get_all_can_interfaces()
            self.log_to_current_page(f"检测到 {len(all_interfaces)} 个CAN接口: {', '.join(all_interfaces) if all_interfaces else '无'}", "INFO")

            if not all_interfaces:
                QMessageBox.warning(
                    self,
                    self.tr("can_not_detected_title"),
                    self.tr("can_not_detected_msg")
                )
                self.log_to_current_page("未检测到CAN接口，请插上CAN盒", "ERROR")
                return

            # 2. 过滤虚拟接口
            real_interfaces = []
            for iface in all_interfaces:
                if check_can_interface_type(iface):
                    real_interfaces.append(iface)
                    self.log_to_current_page(f"{iface}: 真实CAN接口 ✓", "SUCCESS")
                else:
                    self.log_to_current_page(f"{iface}: 虚拟接口，跳过", "INFO")

            if not real_interfaces:
                QMessageBox.warning(
                    self,
                    self.tr("can_no_real_title"),
                    self.tr("can_no_real_msg")
                )
                self.log_to_current_page("没有找到真实的CAN接口", "ERROR")
                return

            self.log_to_current_page(f"找到 {len(real_interfaces)} 个真实CAN接口", "SUCCESS")

            # 3. 逐个启用CAN接口
            success_count = 0
            failed_interfaces = []

            for iface in real_interfaces:
                if not self._allow_can_reconfiguration():
                    return
                self.log_to_current_page(f"正在启用 {iface}...", "INFO")
                if isinstance(self, QMainWindow):
                    QApplication.processEvents()
                if enable_can_interface(iface, bitrate=1000000, loopback=False, password=password, verbose=False):
                    # 验证启用结果
                    if verify_can_interface(iface):
                        self.log_to_current_page(f"{iface}: 启用成功 ✓", "SUCCESS")
                        success_count += 1
                    else:
                        self.log_to_current_page(f"{iface}: 启用失败（验证未通过）✗", "WARNING")
                        failed_interfaces.append(iface)
                else:
                    self.log_to_current_page(f"{iface}: 启用失败 ✗", "ERROR")
                    failed_interfaces.append(iface)
                if isinstance(self, QMainWindow):
                    QApplication.processEvents()

            # 4. 显示总结
            if success_count == len(real_interfaces):
                self.log_to_current_page(f"所有CAN接口启用成功！({success_count}/{len(real_interfaces)})", "SUCCESS")
                QMessageBox.information(
                    self,
                    self.tr("can_enable_success_title"),
                    self.tr("can_enable_success_msg").format(
                        count=success_count,
                        interfaces=', '.join(real_interfaces)
                    )
                )
            elif success_count > 0:
                self.log_to_current_page(f"部分CAN接口启用成功 ({success_count}/{len(real_interfaces)})", "WARNING")
                QMessageBox.warning(
                    self,
                    self.tr("can_enable_partial_title"),
                    self.tr("can_enable_partial_msg").format(
                        success=success_count,
                        total=len(real_interfaces),
                        failed=', '.join(failed_interfaces)
                    )
                )
            else:
                self.log_to_current_page("所有CAN接口启用失败", "ERROR")
                QMessageBox.critical(
                    self,
                    self.tr("can_enable_failed_title"),
                    self.tr("can_enable_failed_msg").format(
                        failed=', '.join(failed_interfaces)
                    )
                )

        except Exception as e:
            self.log_to_current_page(f"CAN启动异常: {str(e)}", "ERROR")
            QMessageBox.critical(
                self,
                self.tr("can_enable_error_title"),
                self.tr("can_enable_error_msg").format(error=str(e))
            )
        finally:
            self._exit_can_busy(saved_ui)

    def on_stop_can(self):
        """禁用CAN接口"""
        if not self._allow_can_reconfiguration():
            return
        # 获取sudo密码
        password = self.get_sudo_password()
        if password is None:
            self.log_to_current_page("未获取到密码，操作取消", "ERROR")
            return

        busy_text = 'Disabling…' if getattr(self, 'current_language', 'zh_CN') == 'en_US' else '正在禁用…'
        saved_ui = self._enter_can_busy('stop', busy_text)
        self.log_to_current_page("开始禁用CAN接口...", "INFO")
        if isinstance(self, QMainWindow):
            QApplication.processEvents()

        try:
            # 1. 检测所有已启用的CAN接口
            available_interfaces = get_available_can_interfaces()
            self.log_to_current_page(f"检测到 {len(available_interfaces)} 个已启用的CAN接口: {', '.join(available_interfaces) if available_interfaces else '无'}", "INFO")

            if not available_interfaces:
                QMessageBox.information(
                    self,
                    self.tr("can_disable_no_need_title"),
                    self.tr("can_disable_no_need_msg")
                )
                self.log_to_current_page("未检测到已启用的CAN接口", "INFO")
                return

            # 2. 过滤虚拟接口
            real_interfaces = []
            for iface in available_interfaces:
                if check_can_interface_type(iface):
                    real_interfaces.append(iface)
                    self.log_to_current_page(f"{iface}: 真实CAN接口，将禁用", "INFO")
                else:
                    self.log_to_current_page(f"{iface}: 虚拟接口，跳过", "INFO")

            if not real_interfaces:
                QMessageBox.information(
                    self,
                    self.tr("can_disable_no_real_title"),
                    self.tr("can_disable_no_real_msg")
                )
                self.log_to_current_page("没有找到真实的CAN接口需要禁用", "INFO")
                return

            self.log_to_current_page(f"找到 {len(real_interfaces)} 个真实CAN接口需要禁用", "INFO")

            # 3. 逐个禁用CAN接口
            success_count = 0
            failed_interfaces = []

            for iface in real_interfaces:
                if not self._allow_can_reconfiguration():
                    return
                self.log_to_current_page(f"正在禁用 {iface}...", "INFO")
                if isinstance(self, QMainWindow):
                    QApplication.processEvents()
                if disable_can_interface(iface, password=password, verbose=False):
                    # 验证禁用结果
                    if not verify_can_interface(iface):  # verify返回False表示已DOWN
                        self.log_to_current_page(f"{iface}: 禁用成功 ✓", "SUCCESS")
                        success_count += 1
                    else:
                        self.log_to_current_page(f"{iface}: 禁用失败（仍然UP）✗", "WARNING")
                        failed_interfaces.append(iface)
                else:
                    self.log_to_current_page(f"{iface}: 禁用失败 ✗", "ERROR")
                    failed_interfaces.append(iface)
                if isinstance(self, QMainWindow):
                    QApplication.processEvents()

            # 4. 显示总结
            if success_count == len(real_interfaces):
                self.log_to_current_page(f"所有CAN接口禁用成功！({success_count}/{len(real_interfaces)})", "SUCCESS")
                QMessageBox.information(
                    self,
                    self.tr("can_disable_success_title"),
                    self.tr("can_disable_success_msg").format(
                        count=success_count,
                        interfaces=', '.join(real_interfaces)
                    )
                )
            elif success_count > 0:
                self.log_to_current_page(f"部分CAN接口禁用成功 ({success_count}/{len(real_interfaces)})", "WARNING")
                QMessageBox.warning(
                    self,
                    self.tr("can_disable_partial_title"),
                    self.tr("can_disable_partial_msg").format(
                        success=success_count,
                        total=len(real_interfaces),
                        failed=', '.join(failed_interfaces)
                    )
                )
            else:
                self.log_to_current_page("所有CAN接口禁用失败", "ERROR")
                QMessageBox.critical(
                    self,
                    self.tr("can_disable_failed_title"),
                    self.tr("can_disable_failed_msg").format(
                        failed=', '.join(failed_interfaces)
                    )
                )

        except Exception as e:
            self.log_to_current_page(f"CAN禁用异常: {str(e)}", "ERROR")
            QMessageBox.critical(
                self,
                self.tr("can_disable_error_title"),
                self.tr("can_disable_error_msg").format(error=str(e))
            )
        finally:
            self._exit_can_busy(saved_ui)

    def on_check_can_status(self):
        """检查CAN状态"""
        busy_text = 'Checking…' if getattr(self, 'current_language', 'zh_CN') == 'en_US' else '正在检查…'
        saved_ui = self._enter_can_busy('check', busy_text)
        try:
            interfaces = CANDetector.detect_can_interfaces()
            self.log_to_current_page(f"检测到{len(interfaces)}个CAN接口", "INFO")

            status_info = []
            for iface in interfaces:
                status = CANDetector.check_can_status(iface)
                status_str = f"{iface}: {status['state']}"
                if status['bitrate']:
                    status_str += f" (bitrate: {status['bitrate']})"
                status_info.append(status_str)
                self.log_to_current_page(status_str, "INFO")
                if isinstance(self, QMainWindow):
                    QApplication.processEvents()
        finally:
            self._exit_can_busy(saved_ui)

        QMessageBox.information(
            self,
            self.tr("can_status_title"),
            "\n".join(status_info) if status_info else self.tr("can_status_no_interface")
        )

    def get_sudo_password(self):
        """获取sudo密码"""
        if self.sudo_password is not None:
            return self.sudo_password

        saved_password = self.config_manager.get_sudo_password()
        if saved_password:
            self.sudo_password = saved_password
            self.log_to_current_page("使用已保存的密码", "SUCCESS")
            return saved_password

        # 首次使用CAN操作，请求用户输入密码
        if self.check_and_request_password():
            # 密码已保存，重新获取
            saved_password = self.config_manager.get_sudo_password()
            if saved_password:
                self.sudo_password = saved_password
                return saved_password

        return None

    # ==================== 菜单操作 ====================

    def on_show_about(self):
        """显示关于对话框（使用富文本 HTML 渲染，避免标签源码直出）"""
        import html
        from openarmx_manager.paths import to_workspace_relative_path
        from openarmx_arm_driver.diagnostics import runtime_information

        info = runtime_information()
        english = self.current_language == "en_US"

        title_text = (
            "OpenArmX Multi-Robot Management System"
            if english
            else "OpenArmX 多机器人管理系统"
        )

        meta_rows = (
            [
                ("Author", "Wei Lindong"),
                ("Company", "Tianjin Oribot Intelligent Robot Co., Ltd."),
                ("Website", '<a href="https://openarmx.com/" style="color:#2563eb;text-decoration:none;">https://openarmx.com/</a>'),
            ]
            if english
            else [
                ("作者", "魏林栋"),
                ("公司", "天津奥瑞博特智能机器人有限公司"),
                ("网站", '<a href="https://openarmx.com/" style="color:#2563eb;text-decoration:none;">https://openarmx.com/</a>'),
            ]
        )

        env_title = "Runtime Environment" if english else "运行环境信息"
        env_rows = [
            (
                "Python",
                f"{info.get('python_version', '')} ({info.get('python_executable', '')})",
            ),
            (
                "SDK Source" if english else "SDK 路径",
                to_workspace_relative_path(info.get("sdk_source", "")),
            ),
            (
                "CAN Backend" if english else "CAN 驱动",
                to_workspace_relative_path(info.get("can_implementation", "")),
            ),
            (
                "Parameter Client" if english else "参数客户端",
                to_workspace_relative_path(info.get("parameter_implementation", "")),
            ),
        ]

        meta_html = "".join(
            f"<tr>"
            f"<td style='color:#64748b;padding:2px 12px 2px 0;white-space:nowrap;'>{html.escape(k)}</td>"
            f"<td style='color:#0f172a;padding:2px 0;'>{v if v.startswith('<a ') else html.escape(v)}</td>"
            f"</tr>"
            for k, v in meta_rows
        )
        env_html = "".join(
            f"<tr>"
            f"<td style='color:#64748b;padding:3px 12px 3px 0;white-space:nowrap;vertical-align:top;'>{html.escape(k)}</td>"
            f"<td style='color:#1e293b;padding:3px 0;font-family:monospace;font-size:12px;'>{html.escape(str(v))}</td>"
            f"</tr>"
            for k, v in env_rows
        )

        from PySide6.QtWidgets import QDialog, QDialogButtonBox
        from openarmx_manager.ui.console_style import apply_pointing_hand_cursors

        body_html = (
            "<html><body style='font-size:13px;color:#0f172a;'>"
            f"<div style='font-size:16px;font-weight:700;margin-bottom:10px;'>{html.escape(title_text)}</div>"
            f"<table cellspacing='0' cellpadding='0'>{meta_html}</table>"
            "<hr style='border:none;border-top:1px solid #d9e1ec;margin:12px 0 10px 0;'/>"
            f"<div style='font-size:12px;font-weight:700;color:#475569;margin-bottom:6px;'>{html.escape(env_title)}</div>"
            f"<table cellspacing='0' cellpadding='0'>{env_html}</table>"
            "</body></html>"
        )

        dialog = QDialog(self)
        dialog.setWindowTitle(self.tr("about_title"))
        dialog.setModal(True)
        dialog.setMinimumWidth(680)
        root_layout = QVBoxLayout(dialog)
        root_layout.setContentsMargins(22, 20, 22, 18)
        root_layout.setSpacing(16)

        content_row = QHBoxLayout()
        content_row.setSpacing(16)
        icon = self.windowIcon()
        if not icon.isNull():
            icon_label = QLabel()
            icon_label.setPixmap(icon.pixmap(56, 56))
            icon_label.setAlignment(Qt.AlignmentFlag.AlignTop | Qt.AlignmentFlag.AlignLeft)
            icon_label.setFixedSize(60, 60)
            content_row.addWidget(icon_label, 0, Qt.AlignmentFlag.AlignTop)

        text_label = QLabel(body_html)
        text_label.setTextFormat(Qt.TextFormat.RichText)
        text_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextBrowserInteraction)
        text_label.setOpenExternalLinks(True)
        text_label.setWordWrap(True)
        text_label.setAlignment(Qt.AlignmentFlag.AlignTop | Qt.AlignmentFlag.AlignLeft)
        content_row.addWidget(text_label, 1)
        root_layout.addLayout(content_row)

        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok)
        ok_btn = buttons.button(QDialogButtonBox.StandardButton.Ok)
        if ok_btn is not None:
            ok_btn.setText("OK" if english else "确定")
        buttons.accepted.connect(dialog.accept)
        root_layout.addWidget(buttons)
        apply_pointing_hand_cursors(dialog)
        dialog.adjustSize()
        dialog.resize(max(dialog.width(), 680), dialog.sizeHint().height() + 14)
        dialog.exec()

    def on_show_settings(self):
        """显示设置对话框"""
        dialog = SettingsDialog(self.config_manager, self)
        dialog.exec()

    def on_set_chinese(self):
        """设置中文"""
        if self.current_language != "zh_CN":
            self.current_language = "zh_CN"
            self.config_manager.set_language("zh_CN")
            self._update_ui_texts()
            self.log_to_current_page(self.tr("log_switch_to_chinese"), "SUCCESS")

    def on_set_english(self):
        """设置英语"""
        if self.current_language != "en_US":
            self.current_language = "en_US"
            self.config_manager.set_language("en_US")
            self._update_ui_texts()
            self.log_to_current_page(self.tr("log_switch_to_english"), "SUCCESS")

    def on_set_japanese(self):
        """设置日语"""
        return

    def on_set_russian(self):
        """设置俄语"""
        return

    def _update_ui_texts(self):
        """更新界面文本"""
        # 窗口标题
        self.setWindowTitle(self.tr("window_title"))

        # 菜单标题
        if hasattr(self, 'robot_menu'):
            self.robot_menu.setTitle(self.tr("menu_robot"))
        if hasattr(self, 'can_menu'):
            self.can_menu.setTitle(self.tr("menu_can"))
        if hasattr(self, 'settings_menu'):
            self.settings_menu.setTitle(self.tr("menu_settings"))

        self.ui.menu_2.setTitle(self.tr("menu_language"))
        if hasattr(self, 'brand_note'):
            self.brand_note.setText(self.tr('brand_note'))
        if hasattr(self, 'language_button'):
            self.language_button.setText(self.tr('language_button'))
            self.language_button.setToolTip(self.tr('language_button'))
        if hasattr(self.ui, 'menu_H'):
            self.ui.menu_H.setTitle(self.tr("menu_help"))

        # 机器人菜单项
        if hasattr(self, 'action_add_robot'):
            self.action_add_robot.setText(self.tr("action_add_robot"))
        if hasattr(self, 'add_robot_button'):
            self.add_robot_button.setText('＋ ' + self.tr('action_add_robot'))

        # CAN菜单项
        if hasattr(self, 'action_start_can'):
            self.action_start_can.setText(self.tr("start_can"))
        if hasattr(self, 'action_stop_can'):
            self.action_stop_can.setText(self.tr("stop_can"))
        if hasattr(self, 'action_check_can'):
            self.action_check_can.setText(self.tr("check_can"))

        # 设置菜单项
        if hasattr(self, 'action_settings'):
            self.action_settings.setText(self.tr("action_preferences"))
        if hasattr(self, 'action_exit'):
            self.action_exit.setText(self.tr("action_exit"))

        # 帮助菜单项
        if hasattr(self.ui, 'action_3'):
            self.ui.action_3.setText(self.tr("action_about"))

        # 更新欢迎页面内容
        if self.welcome_label is not None:
            self._update_welcome_texts()

        # 更新欢迎标签页标题
        if self.welcome_tab_index is not None:
            self.tab_widget.setTabText(self.welcome_tab_index, self.tr("welcome_tab_title"))

        # 更新所有机器人页面
        for i, robot_page in enumerate(self.robot_pages):
            robot_page.update_ui_texts()
            # 更新标签页标题
            # 找到该页面在 tab_widget 中的索引
            page_index = self.tab_widget.indexOf(robot_page)
            if page_index != -1:
                self.tab_widget.setTabText(page_index,
                    f'{robot_page.robot_name} · {self.tr("right_arm")} {robot_page.right_channel} / '
                    f'{self.tr("left_arm")} {robot_page.left_channel}')
        # Dialogs are created lazily and may remain open while the language
        # menu is used.  Re-translate every owned Qt window as well as pages;
        # this keeps settings, motor-parameter, and maintenance dialogs in
        # sync without restarting the manager.
        from PySide6.QtWidgets import QApplication
        for dialog in QApplication.topLevelWidgets():
            if dialog is not self and dialog.parent() is not None:
                translate_widget_tree(dialog, self.current_language, self.translations)
        translate_widget_tree(self, self.current_language, self.translations)

    def check_first_run(self):
        """检查首次运行并自动配置"""
        if self.config_manager.is_first_run():
            self.log_to_current_page("检测到首次运行，正在自动检测脚本位置...", "INFO")

            # 自动检测脚本路径
            detected_scripts = self.detect_script_paths()

            script_types = {
                'moveit_sim': '仿真版 MoveIt 脚本',
                'moveit_can': '真机版 MoveIt 脚本 (CAN)'
            }

            found_any = False

            for script_type, type_name in script_types.items():
                paths = detected_scripts[script_type]

                if not paths:
                    continue

                found_any = True

                if len(paths) == 1:
                    # 只找到一个，直接使用
                    selected_path = paths[0]
                    self.log_to_current_page(f"✓ 已检测到{type_name}: {selected_path}", "SUCCESS")
                else:
                    # 找到多个，让用户选择
                    self.log_to_current_page(f"检测到 {len(paths)} 个{type_name}，请选择...", "INFO")

                    selected_path, ok = QInputDialog.getItem(
                        self,
                        f"选择{type_name}",
                        f"检测到多个{type_name}，请选择要使用的版本：",
                        paths,
                        0,
                        False
                    )

                    if not ok or not selected_path:
                        self.log_to_current_page(f"未选择{type_name}，跳过", "WARNING")
                        continue

                    self.log_to_current_page(f"✓ 已选择{type_name}: {selected_path}", "SUCCESS")

                # 保存选中的脚本路径
                self.config_manager.set_script_path(script_type, selected_path)
                self.config_manager.set_default_script_path(script_type, selected_path)

            if found_any:
                # 保存配置
                self.config_manager.save_config()
                self.log_to_current_page("脚本路径已保存到配置文件", "SUCCESS")
            else:
                self.log_to_current_page("未检测到脚本，请在设置中手动配置", "WARNING")

            # 标记首次运行已完成
            self.config_manager.set_first_run_completed()

    def detect_script_paths(self):
        """自动检测脚本路径（优先在当前工作区内按相对路径定位）

        Returns:
            dict: {'moveit_sim': [路径列表], 'moveit_can': [路径列表]}
        """
        from openarmx_manager.paths import to_workspace_relative_path, workspace_root

        result = {
            'moveit_sim': [],
            'moveit_can': []
        }

        ws_root = workspace_root()
        base_paths = [
            ws_root / "src" / "openarmx_ros2" / "openarmx_bimanual_moveit_config",
            ws_root / "openarmx_ros2" / "openarmx_bimanual_moveit_config",
        ]

        script_names = {
            'moveit_sim': 'run_bimanual_moveit_sim.sh',
            'moveit_can': 'run_bimanual_moveit_with_can2.0.sh'
        }

        # 检测每个可能的位置，收集所有找到的脚本并转换为工作区相对路径
        for base_path in base_paths:
            if not base_path.is_dir():
                continue

            for script_type, script_name in script_names.items():
                script_path = base_path / script_name
                if script_path.is_file():
                    rel_path = to_workspace_relative_path(str(script_path))
                    if rel_path not in result[script_type]:
                        result[script_type].append(rel_path)

        return result

    def check_and_request_password(self):
        """检查并请求 sudo 密码

        Returns:
            bool: 是否成功获取密码（如果已有密码或用户输入了密码返回True）
        """
        # 如果已经配置了密码，直接返回
        if self.config_manager.has_sudo_password():
            return True

        # 弹出对话框请求用户输入密码
        password, ok = QInputDialog.getText(
            self,
            self.tr("password_first_time_title"),
            self.tr("password_first_time_msg"),
            QLineEdit.EchoMode.Password
        )

        if ok and password:
            # 保存密码到配置
            self.config_manager.set_sudo_password(password)
            self.config_manager.set_default_password(password)
            self.config_manager.save_config()
            self.log_to_current_page(self.tr("password_saved"), "SUCCESS")
            return True
        else:
            self.log_to_current_page(self.tr("password_not_entered"), "WARNING")
            return False

    def closeEvent(self, event):
        """关闭事件"""
        if not self.robot_pages:
            event.accept()
            return
        event.ignore()
        if self._closing_pages:
            self.statusBar().show()
            self.statusBar().showMessage('正在停止 ROS 节点并清理进程组，请稍候…')
            return
        if any(self._page_has_task(page) for page in self.robot_pages):
            QMessageBox.information(self, '正在执行任务', '请等待电机和参数任务完成后退出。')
            return
        self._exit_requested = True
        for page in tuple(self.robot_pages):
            if not self._request_page_close(page):
                self._exit_requested = False
                break
