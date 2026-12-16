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
@File    :   SingleMotorTestDialog.py
@Time    :   2026/01/05 18:47:27
@Author  :   Wei Lindong 
@Desc    :   单电机测试对话框 - MIT模式参数控制
'''



from PySide6.QtWidgets import (QDialog, QVBoxLayout, QHBoxLayout, QGroupBox,
                               QLabel, QComboBox, QDoubleSpinBox, QPushButton,
                               QGridLayout, QMessageBox, QTextEdit, QFrame,
                               QScrollArea, QSizePolicy, QWidget)
from PySide6.QtCore import Qt, Signal, QTimer
from openarmx_manager.utils.ros_control_interlock import control_interlock_state
from openarmx_manager.ui.console_style import apply_pointing_hand_cursors, flash_button_text
from openarmx_manager.ui.i18n import normalize_language, translate_key, apply_current_language
import yaml
from pathlib import Path


class SingleMotorTestDialog(QDialog):
    """单电机测试对话框 - MIT模式"""

    # 定义信号：发送控制命令
    command_signal = Signal(str, int, dict)  # (arm_name, motor_id, params)

    def __init__(self, parent=None, config_manager=None):
        super().__init__(parent)

        # 翻译系统
        self.config_manager = config_manager
        self.current_language = normalize_language(config_manager.get_language() if config_manager else 'zh_CN')
        self.translations = self.load_translations()

        self.setWindowTitle(self.tr("single_motor_test_title"))
        self.setMinimumWidth(500)
        self.setup_ui()
        apply_current_language(self, self.translations)
        self.interlock_timer = QTimer(self)
        self.interlock_timer.setInterval(500)
        self.interlock_timer.timeout.connect(self._refresh_interlock)
        self.interlock_timer.start()
        self._refresh_interlock()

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

    def setup_ui(self):
        """设置UI"""
        main_layout = QVBoxLayout()

        scroll_area = QScrollArea()
        scroll_area.setWidgetResizable(True)
        scroll_area.setFrameShape(QFrame.Shape.NoFrame)
        scroll_area.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        body = QWidget()
        body_layout = QVBoxLayout(body)
        body_layout.setContentsMargins(0, 0, 4, 0)

        # 安全提示区
        safety_warning = self.create_safety_warning()
        body_layout.addWidget(safety_warning)
        self.interlock_label = QLabel()
        self.interlock_label.setWordWrap(True)
        self.interlock_label.hide()
        body_layout.addWidget(self.interlock_label)

        # 电机选择组
        motor_select_group = self.create_motor_select_group()
        body_layout.addWidget(motor_select_group)

        # MIT参数设置组
        mit_params_group = self.create_mit_params_group()
        body_layout.addWidget(mit_params_group)
        body_layout.addStretch(1)
        scroll_area.setWidget(body)
        main_layout.addWidget(scroll_area, 1)

        self.status_label = QLabel()
        self.status_label.setWordWrap(True)
        self.status_label.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Minimum)
        self.status_label.setStyleSheet(
            "QLabel { background-color: #eaf7ee; color: #246b43; border: 1px solid #9bd0af; "
            "border-radius: 6px; padding: 6px 10px; }"
        )
        self.status_label.hide()
        main_layout.addWidget(self.status_label)

        # 按钮组
        button_layout = self.create_button_layout()
        main_layout.addLayout(button_layout)

        self.setLayout(main_layout)
        apply_pointing_hand_cursors(self)

    def create_safety_warning(self):
        """创建安全提示区"""
        warning_label = QLabel()
        warning_text = self.tr("single_motor_safety_warning")
        warning_label.setText(warning_text)
        warning_label.setWordWrap(True)
        warning_label.setStyleSheet("""
            QLabel {
                background-color: #fff3cd;
                border: 2px solid #dc3545;
                border-radius: 5px;
                padding: 10px;
                font-weight: bold;
            }
        """)
        return warning_label

    def create_motor_select_group(self):
        """创建电机选择组"""
        group = QGroupBox(self.tr("single_motor_select_group"))
        layout = QGridLayout()

        # 机械臂选择
        arm_label = QLabel(self.tr("single_motor_arm_label"))
        self.arm_combo = QComboBox()
        self.arm_combo.addItems([
            self.tr("single_motor_right_arm"),
            self.tr("single_motor_left_arm")
        ])
        layout.addWidget(arm_label, 0, 0)
        layout.addWidget(self.arm_combo, 0, 1)

        # 电机ID选择
        motor_id_label = QLabel(self.tr("single_motor_motor_id_label"))
        self.motor_id_spinbox = QDoubleSpinBox()
        self.motor_id_spinbox.setDecimals(0)
        self.motor_id_spinbox.setRange(1, 8)
        self.motor_id_spinbox.setValue(1)
        layout.addWidget(motor_id_label, 0, 2)
        layout.addWidget(self.motor_id_spinbox, 0, 3)

        group.setLayout(layout)
        return group

    def create_mit_params_group(self):
        """创建MIT参数设置组"""
        group = QGroupBox(self.tr("single_motor_mit_params"))
        layout = QGridLayout()

        # 位置 (Position)
        position_label = QLabel(self.tr("single_motor_position_label"))
        position_label.setToolTip(self.tr("single_motor_position_tooltip"))
        self.position_spinbox = QDoubleSpinBox()
        self.position_spinbox.setRange(-12.56, 12.56)  # -4π to 4π
        self.position_spinbox.setSingleStep(0.1)
        self.position_spinbox.setDecimals(3)
        self.position_spinbox.setValue(0.0)
        layout.addWidget(position_label, 0, 0)
        layout.addWidget(self.position_spinbox, 0, 1)

        # 速度 (Velocity)
        velocity_label = QLabel(self.tr("single_motor_velocity_label"))
        velocity_label.setToolTip(self.tr("single_motor_velocity_tooltip"))
        self.velocity_spinbox = QDoubleSpinBox()
        self.velocity_spinbox.setRange(-30.0, 30.0)
        self.velocity_spinbox.setSingleStep(0.1)
        self.velocity_spinbox.setDecimals(3)
        self.velocity_spinbox.setValue(0.0)
        layout.addWidget(velocity_label, 0, 2)
        layout.addWidget(self.velocity_spinbox, 0, 3)

        # 扭矩 (Torque)
        torque_label = QLabel(self.tr("single_motor_torque_label"))
        torque_label.setToolTip(self.tr("single_motor_torque_tooltip"))
        self.torque_spinbox = QDoubleSpinBox()
        self.torque_spinbox.setRange(-30.0, 30.0)
        self.torque_spinbox.setSingleStep(0.1)
        self.torque_spinbox.setDecimals(3)
        self.torque_spinbox.setValue(0.0)
        layout.addWidget(torque_label, 1, 0)
        layout.addWidget(self.torque_spinbox, 1, 1)

        # Kp (位置增益)
        kp_label = QLabel(self.tr("single_motor_kp_label"))
        kp_label.setToolTip(self.tr("single_motor_kp_tooltip"))
        self.kp_spinbox = QDoubleSpinBox()
        self.kp_spinbox.setRange(0.0, 500.0)
        self.kp_spinbox.setSingleStep(0.5)
        self.kp_spinbox.setDecimals(2)
        self.kp_spinbox.setValue(10.0)
        layout.addWidget(kp_label, 1, 2)
        layout.addWidget(self.kp_spinbox, 1, 3)

        # Kd (速度增益)
        kd_label = QLabel(self.tr("single_motor_kd_label"))
        kd_label.setToolTip(self.tr("single_motor_kd_tooltip"))
        self.kd_spinbox = QDoubleSpinBox()
        self.kd_spinbox.setRange(0.0, 50.0)
        self.kd_spinbox.setSingleStep(0.1)
        self.kd_spinbox.setDecimals(2)
        self.kd_spinbox.setValue(1.0)
        layout.addWidget(kd_label, 2, 0)
        layout.addWidget(self.kd_spinbox, 2, 1)

        group.setLayout(layout)
        return group

    def create_button_layout(self):
        """创建按钮布局"""
        layout = QHBoxLayout()

        layout.addStretch()

        # 执行按钮
        self.btn_send = QPushButton(self.tr("single_motor_send_button"))
        self.btn_send.setStyleSheet(
            "QPushButton { background-color: #2e8b57; color: white; border: 1px solid #287a4c; border-radius: 7px; font-weight: bold; padding: 8px 14px; }"
            "QPushButton:hover { background-color: #26764a; border-color: #20653f; }"
            "QPushButton:pressed { background-color: #1e5f3b; border-color: #194f31; }"
            "QPushButton:disabled { background-color: #e6eaf1; color: #9ba5b4; border-color: #dce2ec; }"
        )
        self.btn_send.clicked.connect(self.send_command)

        self.btn_stop = QPushButton(self.tr("single_motor_disable_button"))
        self.btn_stop.setStyleSheet(
            "QPushButton { background-color: #d94336; color: white; border: 1px solid #c5392d; border-radius: 7px; font-weight: bold; padding: 8px 14px; }"
            "QPushButton:hover { background-color: #c2382c; border-color: #ae3126; }"
            "QPushButton:pressed { background-color: #a82e24; border-color: #93271e; }"
            "QPushButton:disabled { background-color: #e6eaf1; color: #9ba5b4; border-color: #dce2ec; }"
        )
        self.btn_stop.clicked.connect(self.stop_motor)

        layout.addWidget(self.btn_send)
        layout.addWidget(self.btn_stop)

        return layout

    # ==================== 命令发送 ====================

    def _refresh_interlock(self):
        state = control_interlock_state(max_age=0.25)
        reason_text = state.reason if state.blocked else ''
        if self.interlock_label.text() != reason_text:
            self.interlock_label.setText(reason_text)
        self.interlock_label.setVisible(bool(reason_text))
        if self.interlock_label.styleSheet() != 'color:#a12622;':
            self.interlock_label.setStyleSheet('color:#a12622;')
        for button in (self.btn_send, self.btn_stop):
            button.setEnabled(not state.blocked)
            button.setToolTip(state.reason if state.blocked else '')

    def _allow_command(self):
        state = control_interlock_state()
        if state.blocked:
            self._refresh_interlock()
            QMessageBox.warning(self, '电机操作已锁定', state.reason)
            return False
        return True

    def send_command(self):
        """发送控制命令"""
        if not self._allow_command():
            return
        # 获取机械臂选择
        arm_index = self.arm_combo.currentIndex()
        arm_name = "right" if arm_index == 0 else "left"

        # 获取电机ID
        motor_id = int(self.motor_id_spinbox.value())

        # 获取MIT参数
        params = {
            'position': self.position_spinbox.value(),
            'velocity': self.velocity_spinbox.value(),
            'torque': self.torque_spinbox.value(),
            'kp': self.kp_spinbox.value(),
            'kd': self.kd_spinbox.value()
        }

        # 安全确认对话框
        arm_display = self.arm_combo.currentText()

        # 构建确认消息
        msg = self.tr("single_motor_confirm_message").format(
            arm=arm_display,
            motor_id=motor_id,
            position=params['position'],
            velocity=params['velocity'],
            torque=params['torque'],
            kp=params['kp'],
            kd=params['kd']
        )

        msgBox = QMessageBox(self)
        msgBox.setIcon(QMessageBox.Icon.Warning)
        msgBox.setWindowTitle(self.tr("single_motor_confirm_title"))
        msgBox.setText(msg)
        msgBox.setStandardButtons(
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No
        )
        msgBox.setDefaultButton(QMessageBox.StandardButton.No)  # 默认选择"否"

        reply = msgBox.exec()

        if reply == QMessageBox.StandardButton.Yes and self._allow_command():
            # 发送信号
            self.command_signal.emit(arm_name, motor_id, params)
            self.status_label.setText(
                f"✓ 已下发 MIT 指令 ({arm_display} J{motor_id} · "
                f"pos={params['position']:.3f}, kp={params['kp']:.2f}, kd={params['kd']:.2f})"
            )
            self.status_label.show()
            flash_button_text(self.btn_send, "✓ 已下发", 900)

    def stop_motor(self):
        """停止电机 - 失能电机"""
        if not self._allow_command():
            return
        # 获取机械臂选择
        arm_index = self.arm_combo.currentIndex()
        arm_name = "right" if arm_index == 0 else "left"

        # 获取电机ID
        motor_id = int(self.motor_id_spinbox.value())

        # 停止参数：使用特殊标记表示这是失能命令
        params = {
            'disable': True  # 标记这是失能命令
        }

        # 确认对话框
        arm_display = self.arm_combo.currentText()
        msg = self.tr("single_motor_disable_confirm").format(
            arm=arm_display,
            motor_id=motor_id
        )
        reply = QMessageBox.warning(
            self,
            self.tr("single_motor_disable_title"),
            msg,
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.Yes
        )

        if reply == QMessageBox.StandardButton.Yes and self._allow_command():
            # 发送信号
            self.command_signal.emit(arm_name, motor_id, params)
            self.status_label.setText(f"✓ 已发送失能指令 ({arm_display} J{motor_id})")
            self.status_label.show()
            flash_button_text(self.btn_stop, "✓ 已失能", 900)
