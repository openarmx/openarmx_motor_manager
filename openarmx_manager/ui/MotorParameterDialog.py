#!/usr/bin/env python3
"""ROS-independent CAN parameter editor embedded in OpenArmX Manager."""
from __future__ import annotations

import json
from openarmx_manager.paths import parameter_backup_directory
import math
import time
from pathlib import Path

from PySide6.QtCore import QThread, Qt, Signal, QSize
from PySide6.QtGui import QIcon
from PySide6.QtWidgets import (
    QComboBox, QDialog, QDoubleSpinBox, QFrame, QHBoxLayout, QLabel, QMessageBox,
    QProgressBar, QProgressDialog, QPushButton, QSizePolicy, QTableWidget, QTableWidgetItem,
    QToolButton, QVBoxLayout, QWidget, QStyle,
)

import openarmx_arm_driver as driver
from openarmx_arm_driver import (
    PARAMETERS, MotorParameterClient, motor_model_for_joint, parameter_bounds)
from openarmx_manager.utils.ros_control_interlock import MotorParameterBus
from openarmx_manager.ui.console_style import apply_pointing_hand_cursors, flash_button_text
from openarmx_manager.ui.i18n import apply_current_language


class CompactParameterSpinBox(QDoubleSpinBox):
    """Keep parameter precision while presenting a compact three-decimal value."""

    def textFromValue(self, value):
        # Keep five decimals internally (for values such as 0.17453) and
        # shorten only the visible representation to three decimals.
        return f'{value:.3f}'


class ParameterWorker(QThread):
    progress = Signal(int, str)
    result_ready = Signal(object)

    def __init__(self, bus, operation: str, values=None, parent=None):
        super().__init__(parent)
        self.bus = MotorParameterBus(bus)
        self.operation = operation
        self.values = values or {}

    def run(self):
        client = MotorParameterClient(self.bus)
        result = {"success": False, "values": {}, "errors": [], "warnings": [], "flash_saved": False,
                  "cancelled": False, "requested": list(self.values), "phase": "read"}
        total = 8 * len(PARAMETERS) if self.operation == "read" else len(self.values)
        done = 0
        try:
            if self.operation == "read":
                for joint in range(1, 9):
                    for spec in PARAMETERS:
                        if self.isInterruptionRequested():
                            result["cancelled"] = True
                            break
                        try:
                            value = client.read_by_name(joint, spec.name)
                            result["values"][(joint, spec.name)] = value
                        except Exception as exc:
                            target = "warnings" if spec.optional_read else "errors"
                            result[target].append((joint, spec.name, str(exc)))
                        done += 1
                        self.progress.emit(round(100 * done / total), f"读取 J{joint} {spec.name}")
                    if result["cancelled"]:
                        break
                result["success"] = not result["errors"] and not result["cancelled"]
            else:
                result["phase"] = "write"
                for (joint, name), value in self.values.items():
                    if self.isInterruptionRequested():
                        result["cancelled"] = True
                        break
                    actual = client.write_and_verify_by_name(joint, name, value, joint)
                    result["values"][(joint, name)] = actual
                    done += 1
                    self.progress.emit(round(100 * done / total), f"写入校验 J{joint} {name}")
                if result["cancelled"]:
                    self.result_ready.emit(result)
                    return
                if self.operation == "write_flash":
                    result["phase"] = "flash"
                    saved = 0
                    joints = sorted({joint for joint, _name in self.values})
                    for joint in joints:
                        if self.isInterruptionRequested():
                            result["cancelled"] = True
                            break
                        client.save_to_flash(joint)
                        saved += 1
                        self.progress.emit(100, f"已向 J{joint} 发送 Flash 持久化保存帧（本次有修改）")
                    result["flash_saved"] = saved == len(joints)
                result["success"] = not result["cancelled"]
        except Exception as exc:
            result["errors"].append((None, None, str(exc)))
        self.result_ready.emit(result)


class MotorParameterDialog(QDialog):
    """Read/write J1-J8 internal parameters directly through SocketCAN."""

    def __init__(self, robot_name: str, arms: dict, parent=None):
        super().__init__(parent)
        self.robot_name = robot_name
        self.arms = arms  # {'left': Arm, 'right': Arm}; reuse each Arm's CAN socket
        self.worker = None
        self.readback = {"left": {}, "right": {}}
        self.baseline = {"left": {}, "right": {}}
        self.volatile = {"left": {}, "right": {}}
        self.cells = {}
        self.row_status = {}
        self._closing = False
        self._active_operation = None
        self._active_side = None
        self._undo_stack = []
        self._redo_stack = []
        self._last_snapshot = None
        self._applying_snapshot = False

        self.setWindowTitle(f"{robot_name} — 电机内部参数读写（独立 CAN）")
        self.resize(1380, 650)
        self.setMinimumSize(1080, 500)

        self.arm_selector = QComboBox()
        self.arm_selector.addItem("左臂", "left")
        self.arm_selector.addItem("右臂", "right")
        self.read_button = QPushButton("读取当前参数")
        self.restore_defaults_button = QPushButton("全部填入默认值")
        self.restore_defaults_button.setToolTip(
            "只把所选手臂 J1–J8 的驱动预设值填入界面，不写入电机；确认无误后再单独点击 Flash 保存。"
        )
        self.ram_write_button = QPushButton("写入运行参数（不保存 Flash）")
        self.flash_write_button = QPushButton("写入、校验并发送 Flash 保存")
        self.undo_button = QPushButton()
        self.redo_button = QPushButton()
        self.undo_button.setIcon(self._theme_or_fallback_icon("edit-undo", QStyle.StandardPixmap.SP_ArrowBack))
        self.redo_button.setIcon(self._theme_or_fallback_icon("edit-redo", QStyle.StandardPixmap.SP_ArrowForward))
        self.undo_button.setIconSize(QSize(18, 18))
        self.redo_button.setIconSize(QSize(18, 18))
        self.undo_button.setFixedSize(34, 30)
        self.redo_button.setFixedSize(34, 30)
        self.undo_button.setAccessibleName("撤销")
        self.redo_button.setAccessibleName("重做")
        self.undo_button.setToolTip("撤销最近一次界面参数修改；不会向电机发送指令。")
        self.redo_button.setToolTip("重做最近一次撤销的界面参数修改；不会向电机发送指令。")
        self.restore_defaults_button.setEnabled(False)
        self.ram_write_button.setEnabled(False)
        self.flash_write_button.setEnabled(False)
        self.undo_button.setEnabled(False)
        self.redo_button.setEnabled(False)
        top = QHBoxLayout()
        top.addWidget(QLabel("手臂")); top.addWidget(self.arm_selector)
        top.addWidget(self.read_button); top.addWidget(self.restore_defaults_button)
        top.addWidget(self.undo_button); top.addWidget(self.redo_button)
        top.addWidget(self.ram_write_button); top.addWidget(self.flash_write_button); top.addStretch(1)

        self.table = QTableWidget(8, 3 + len(PARAMETERS))
        self.table.setHorizontalHeaderLabels(
            ["关节", "型号", "CAN 状态"] +
            [("看门狗 canTimeout\n(ms)" if p.name == "canTimeout"
              else "limit_cur\n(A)" if p.name == "limit_cur"
              else f"{p.name}\n({p.unit})" if p.unit
              else p.name) for p in PARAMETERS])
        self.table.verticalHeader().setVisible(False)
        self.table.verticalHeader().setDefaultSectionSize(36)
        self.table.setAlternatingRowColors(True)
        self.table.setHorizontalScrollMode(QTableWidget.ScrollMode.ScrollPerPixel)
        self.table.setStyleSheet(
            "QTableWidget::item { padding: 2px 4px; } "
            "QTableWidget QDoubleSpinBox { min-height: 20px; padding: 2px 4px; }"
        )
        for joint in range(1, 9):
            model = motor_model_for_joint(joint)
            self.table.setItem(joint - 1, 0, QTableWidgetItem(f"J{joint}"))
            self.table.setItem(joint - 1, 1, QTableWidgetItem(model))
            status = QTableWidgetItem("未读取")
            self.table.setItem(joint - 1, 2, status)
            self.row_status[joint] = status
            for col, spec in enumerate(PARAMETERS, start=3):
                box = CompactParameterSpinBox()
                minimum, maximum = parameter_bounds(joint, spec)
                box.setRange(minimum, maximum)
                box.setDecimals(5)
                box.setMinimumWidth(0)
                box.setFixedHeight(30)
                box.setSingleStep(0.01 if maximum <= 1.0 else 1.0)
                if spec.data_type == "uint32":
                    # Keep the protocol's 0.05 ms resolution; the custom
                    # renderer still presents every value with three visible
                    # decimal places.
                    box.setDecimals(2)
                    box.setRange(minimum / 20, maximum / 20)
                    box.setSingleStep(0.05)
                    box.setSuffix(" ms")
                    box.setSpecialValueText("未读回")
                    box.setEnabled(False)
                    self.table.setColumnWidth(col, 134)
                    self.table.horizontalHeaderItem(col).setToolTip(
                        "CAN 看门狗：输入和显示均为毫秒，0 = 关闭；0.05 ms = 1 tick。保存时自动换算为 uint32。"
                        "OB03 本版手册只标 W，实际固件需成功读回后才能在本页写入校验。")
                if spec.name == "limit_cur":
                    box.setSuffix(" A")
                    self.table.setColumnWidth(col, 110)
                    self.table.horizontalHeaderItem(col).setToolTip(
                        "速度/位置模式电流限制：OB04 0–90 A、OB03 0–43 A、OB00 0–16 A。"
                        "软件预设为各型号上限，不代表厂家出厂默认值。")
                box.setKeyboardTracking(False)
                box.setValue(self._display_value(spec.name, driver.parameter_default(joint, spec) or 0.0))
                box.valueChanged.connect(lambda _v, j=joint, name=spec.name: self._on_cell_value_changed(j, name))
                self.table.setCellWidget(joint - 1, col, box)
                self.cells[(joint, spec.name)] = box

        self.table.setColumnWidth(0, 52)
        self.table.setColumnWidth(1, 66)
        self.table.setColumnWidth(2, 92)
        for col in range(3, self.table.columnCount()):
            if self.table.columnWidth(col) not in (110, 134):
                self.table.setColumnWidth(col, 104)
        timeout_col = next((index for index, spec in enumerate(PARAMETERS, start=3)
                            if spec.name == 'canTimeout'), None)
        if timeout_col is not None:
            self.table.setColumnWidth(timeout_col, 134)
        for (joint, name), box in self.cells.items():
            col = 3 + next(index for index, spec in enumerate(PARAMETERS) if spec.name == name)
            box.setFixedWidth(self.table.columnWidth(col) - 4)

        self.status = QLabel("选择手臂后读取真实 CAN 参数；预填值仅作参考，不代表电机当前值。")
        self.status.setObjectName('parameterStatus')
        self.status.setWordWrap(True)
        self.status.setMinimumHeight(32)
        self.status.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Minimum)
        self.progress = QProgressBar(); self.progress.setRange(0, 100)
        self.progress_label = QLabel("空闲")
        self.progress.hide(); self.progress_label.hide()
        self.progress_dialog = None
        progress_row = QHBoxLayout(); progress_row.addWidget(self.progress_label); progress_row.addWidget(self.progress, 1)

        info_card = QFrame()
        info_card.setObjectName('parameterInfoCard')
        info_layout = QVBoxLayout(info_card)
        info_layout.setContentsMargins(10, 6, 10, 8)
        info_layout.setSpacing(4)
        self.info_toggle = QToolButton()
        self.info_toggle.setObjectName('parameterInfoToggle')
        self.info_toggle.setText('参数说明')
        self.info_toggle.setCheckable(True)
        self.info_toggle.setChecked(False)
        self.info_toggle.setArrowType(Qt.ArrowType.RightArrow)
        self.info_toggle.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        self.info_toggle.toggled.connect(self._toggle_info)
        info_layout.addWidget(self.info_toggle)
        self.info_body = QWidget()
        body_layout = QVBoxLayout(self.info_body)
        body_layout.setContentsMargins(4, 0, 4, 0)
        body_layout.setSpacing(2)
        for text in (
            '• 直接 SocketCAN 读取 J1–J8，不依赖 ROS 2、MIT 控制器或参数服务。',
            '• 黄色表示界面有未应用修改；橙色表示运行参数已写入，Flash 持久性需安全重启后复读。',
            '• 先读取，再修改；RAM 写入不保存 Flash；Flash 只提交已修改项目。',
            '• 写入前请停止运动并确认机械臂安全；看门狗未读回时保持禁用。',
        ):
            label = QLabel(text)
            label.setObjectName('parameterInfoText')
            label.setWordWrap(True)
            body_layout.addWidget(label)
        info_layout.addWidget(self.info_body)
        self.info_body.setVisible(False)
        layout = QVBoxLayout(self)
        layout.addLayout(top); layout.addWidget(self.table, 1)
        layout.addWidget(self.status); layout.addLayout(progress_row)
        layout.addWidget(info_card)

        self.arm_selector.currentIndexChanged.connect(self._select_arm)
        self.read_button.clicked.connect(self.read_all)
        self.restore_defaults_button.clicked.connect(self.restore_defaults)
        self.ram_write_button.clicked.connect(self.write_ram)
        self.flash_write_button.clicked.connect(self.write_all)
        self.undo_button.clicked.connect(self.undo)
        self.redo_button.clicked.connect(self.redo)
        self._last_snapshot = self._snapshot_cells()
        self._update_history_buttons()
        self._refresh_all()
        apply_pointing_hand_cursors(self)
        apply_current_language(self)

    def _toggle_info(self, expanded):
        self.info_body.setVisible(expanded)
        self.info_toggle.setArrowType(Qt.ArrowType.DownArrow if expanded else Qt.ArrowType.RightArrow)

    @staticmethod
    def _display_value(name, raw):
        return raw / 20 if name == "canTimeout" else raw

    @staticmethod
    def _raw_value(name, displayed):
        return int(round(displayed * 20)) if name == "canTimeout" else displayed

    def _theme_or_fallback_icon(self, name, fallback):
        """Use a platform edit icon and retain a Qt fallback on minimal desktops."""
        icon = QIcon.fromTheme(name)
        return icon if not icon.isNull() else self.style().standardIcon(fallback)

    def _side(self):
        return self.arm_selector.currentData()

    def _select_arm(self):
        self._load_side_values()
        self._update_write_buttons()
        self._refresh_all()

    def _load_side_values(self):
        side = self._side()
        for key, box in self.cells.items():
            value = self.readback[side].get(key)
            if value is None:
                joint, name = key
                spec = next(p for p in PARAMETERS if p.name == name)
                value = driver.parameter_default(joint, spec) or 0.0
            box.blockSignals(True); box.setValue(self._display_value(key[1], value)); box.blockSignals(False)
        for joint in range(1, 9):
            ready = all((joint, p.name) in self.readback[side]
                        for p in PARAMETERS if not p.optional_read)
            optional_missing = any(p.optional_read and (joint, p.name) not in self.readback[side]
                                   for p in PARAMETERS)
            self.row_status[joint].setText(
                "基础已读/看门狗未读回" if ready and optional_missing else
                ("读取完成" if ready else "未读取/不完整"))
        self._reset_history()

    def _refresh_cell(self, joint, name):
        side = self._side(); box = self.cells[(joint, name)]
        observed = self.readback[side].get((joint, name))
        actual = self.volatile[side].get((joint, name))
        spec = next(p for p in PARAMETERS if p.name == name)
        prefix = (f"速度/位置模式电流限制；单位 A；{motor_model_for_joint(joint)} 厂家范围0–{parameter_bounds(joint, spec)[1]:g} A，软件预设为该上限。"
                  if name == "limit_cur" else "")
        if spec.data_type == "uint32":
            box.setEnabled(observed is not None)
            box.setSpecialValueText("关闭 (0)" if observed is not None else "未读回")
            prefix = ("CAN 看门狗；单位 ms，0 = 关闭；分辨率0.05 ms，保存时取最近的整数tick。"
                      "范围为协议编码范围，不代表推荐超时时间。")
            if observed is None:
                if box.styleSheet() != "":
                    box.setStyleSheet("")
                box.setToolTip(prefix + "尚未成功读回，禁止写入；OB03 本版手册仅标 W，读取能力取决于固件。")
                return
        matches = lambda value: (self._raw_value(name, box.value()) == value if spec.data_type == "uint32"
                                 else math.isclose(box.value(), value, rel_tol=1e-6, abs_tol=1e-6))
        if actual is not None and matches(actual):
            new_css = "QDoubleSpinBox{background:#ffe3bf;color:#713b00;border:1px solid #e28a24;min-height:20px;padding:2px 4px;}"
            tip_text = prefix + "CAN 写入及读回校验成功；Flash 持久性仍需安全重启后确认。"
        elif observed is not None and not matches(observed):
            new_css = "QDoubleSpinBox{background:#fff4bf;color:#5d4a00;border:1px solid #d9b52e;min-height:20px;padding:2px 4px;}"
            tip_text = prefix + "与最近一次 CAN 读取值不同，尚未写入。"
        else:
            new_css = ""
            tip_text = prefix + "与最近一次 CAN 读取值一致；首次读取前的预填值仅供参考。"
        if box.styleSheet() != new_css:
            box.setStyleSheet(new_css)
        box.setToolTip(tip_text)

    def _snapshot_cells(self):
        """Capture the visible parameter values for the selected arm."""
        return {key: box.value() for key, box in self.cells.items()}

    def _apply_snapshot(self, snapshot):
        self._applying_snapshot = True
        try:
            for key, value in snapshot.items():
                box = self.cells[key]
                box.blockSignals(True)
                box.setValue(value)
                box.blockSignals(False)
        finally:
            self._applying_snapshot = False
        self._last_snapshot = dict(snapshot)
        self._refresh_all()
        self._update_history_buttons()

    def _reset_history(self):
        self._undo_stack.clear()
        self._redo_stack.clear()
        self._last_snapshot = self._snapshot_cells()
        self._update_history_buttons()

    def _on_cell_value_changed(self, joint, name):
        self._refresh_cell(joint, name)
        if self._applying_snapshot:
            return
        current = self._snapshot_cells()
        if self._last_snapshot is not None and current != self._last_snapshot:
            self._undo_stack.append(dict(self._last_snapshot))
            self._redo_stack.clear()
            self._last_snapshot = current
            self._update_history_buttons()

    def _update_history_buttons(self):
        self.undo_button.setEnabled(bool(self._undo_stack) and self.worker is None)
        self.redo_button.setEnabled(bool(self._redo_stack) and self.worker is None)

    def undo(self):
        if not self._undo_stack or self.worker is not None:
            return
        current = self._snapshot_cells()
        target = self._undo_stack.pop()
        self._redo_stack.append(current)
        self._apply_snapshot(target)

    def redo(self):
        if not self._redo_stack or self.worker is not None:
            return
        current = self._snapshot_cells()
        target = self._redo_stack.pop()
        self._undo_stack.append(current)
        self._apply_snapshot(target)

    def _refresh_all(self):
        for joint, name in self.cells:
            self._refresh_cell(joint, name)

    def _full_readback(self, side=None):
        side = side or self._side()
        return all((joint, p.name) in self.readback[side]
                   for joint in range(1, 9) for p in PARAMETERS if not p.optional_read)

    def _update_write_buttons(self):
        enabled = self._full_readback() and self.worker is None
        self.ram_write_button.setEnabled(enabled)
        self.flash_write_button.setEnabled(enabled)
        self.restore_defaults_button.setEnabled(enabled)
        self._update_history_buttons()

    def _set_busy(self, busy):
        self.table.setEnabled(not busy)
        for widget in (self.arm_selector, self.read_button, self.restore_defaults_button,
                       self.undo_button, self.redo_button, self.ram_write_button, self.flash_write_button):
            widget.setEnabled(not busy)
        if not busy:
            self._update_write_buttons()

    def _start_worker(self, operation, values=None):
        if self.worker is not None:
            return
        side = self._side()
        arm = self.arms[side]
        if arm is None or getattr(arm, "bus", None) is None:
            self.status.setText(f"{side} CAN socket 不可用；请先在主界面配置 CAN/机器人。")
            return
        self.worker = ParameterWorker(arm.bus, operation, values, self)
        self.worker.progress.connect(self._on_progress)
        self.worker.result_ready.connect(self._on_worker_result)
        self.worker.finished.connect(self._on_worker_finished)
        self._active_operation = operation
        self._active_side = side
        self._set_busy(True)
        self.progress.setValue(0); self.progress_label.setText("任务启动")
        self.status.setText({"read": "正在从 CAN 逐轴读取参数…",
                             "write_ram": "写入并读回校验，不保存 Flash…",
                             "write_flash": "逐项写入校验，成功后发送 Flash 保存帧…"}[operation])
        self.progress_dialog = QProgressDialog("任务启动", "停止后续操作", 0, 100, self)
        self.progress_dialog.setWindowTitle("电机参数操作")
        self.progress_dialog.setWindowModality(Qt.WindowModality.WindowModal)
        self.progress_dialog.setAutoClose(False)
        self.progress_dialog.setAutoReset(False)
        self.progress_dialog.setMinimumDuration(0)
        self.progress_dialog.canceled.connect(self._cancel_operation)
        self.progress_dialog.show()
        self.worker.start()

    def _cancel_operation(self):
        if self.worker is not None:
            self.worker.requestInterruption()
            self.status.setText("将在当前 CAN 事务结束后停止；已完成的写入不会自动撤回。")

    def read_all(self):
        if self.worker is not None:
            return
        side = self._side()
        # 新一轮读取就是新的基准：清除上一次写入读回的橙色状态，
        # 避免把历史写入结果误显示成当前这次读取的差异。
        self.readback[side] = {}
        self.volatile[side] = {}
        self._load_side_values()
        self._refresh_all()
        self._start_worker("read")

    def write_all(self):
        self._write_changes("write_flash")

    def write_ram(self):
        self._write_changes("write_ram")

    def _write_changes(self, operation):
        if self.worker is not None:
            return
        side = self._side()
        if not self._full_readback(side):
            QMessageBox.warning(self, "需要先完整读取", "J1–J8 的基础参数必须先从 CAN 读取成功；看门狗仅在该项成功读回后允许写入。")
            return
        changed = {}
        for key, box in self.cells.items():
            observed = self.readback[side].get(key)
            if observed is None:
                continue
            spec = next(p for p in PARAMETERS if p.name == key[1])
            equal = (self._raw_value(key[1], box.value()) == observed if spec.data_type == "uint32" else
                     math.isclose(box.value(), observed, rel_tol=1.0e-6, abs_tol=1.0e-5))
            if not equal:
                changed[key] = self._raw_value(key[1], box.value())
        if not changed:
            self.status.setText("没有检测到参数改动；未写入 CAN，也未发送 Flash 保存帧。")
            target_btn = self.flash_write_button if operation == "write_flash" else self.ram_write_button
            flash_button_text(target_btn, "无修改项", 900)
            return
        changed_labels = "、".join(
            f"J{joint} {name}" + (f"={value / 20:g} ms" if name == "canTimeout" else f"={value:g}")
            for (joint, name), value in changed.items())
        changed_joints = sorted({joint for joint, _name in changed})
        save_description = (
            "逐项读回校验后，仅向这些关节发送 Flash 持久化保存帧。"
            if operation == "write_flash" else "仅写入运行参数并读回校验，不发送 Flash 保存帧。")
        answer = QMessageBox.question(
            self, ( "写入并保存 Flash 前请停止运动" if operation == "write_flash" else "写入运行参数前请停止运动" ),
            f"检测到 {len(changed)} 项改动，将只写入：{changed_labels}\n\n"
            f"涉及关节：{', '.join(f'J{j}' for j in changed_joints)}。{save_description}\n\n"
            "ROS2 真机控制栈可以保持运行。请先停止 VR 遥操作、轨迹和其他运动操作；从参数写入开始直到 Flash 保存完成，请勿让机器人运动。\n\n"
            "请勿同时用其他工具修改这些参数。当前 CAN 读数会先自动备份。确认已停止运动并继续吗？",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No)
        if answer != QMessageBox.StandardButton.Yes:
            return
        snapshot = {
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "robot": self.robot_name,
            "arm": side,
            "units": {"canTimeout": "raw ticks (20 ticks/ms)"},
            "values": {
                str(j): {p.name: self.readback[side][(j, p.name)] for p in PARAMETERS
                         if (j, p.name) in self.readback[side]}
                for j in range(1, 9)
            },
        }
        backup_dir = parameter_backup_directory()
        backup_dir.mkdir(parents=True, exist_ok=True)
        backup_path = backup_dir / f"{side}_{time.time_ns()}.json"
        backup_path.write_text(json.dumps(snapshot, ensure_ascii=False, indent=2), encoding="utf-8")
        self.status.setText(f"本次仅提交 {len(changed)} 项改动；写入前 CAN 全量读数已备份：{backup_path}")
        self._start_worker(operation, changed)

    def restore_defaults(self):
        """将当前手臂的表格值填为驱动预设值，不向电机写入。

        该操作只在 J1–J8 的基础参数已经完整从 CAN 读回后可用。limit_spd
        填入0.17453 rad/s；limit_cur 按型号填入上限，看门狗填入0 ms；
        未读回的可选看门狗保持禁用且不写入。
        核对数据后，用户再单独点击 Flash 写入按钮应用参数。
        """
        side = self._side()
        if not self._full_readback(side):
            QMessageBox.warning(
                self, "需要先完整读取",
                "请先点击“读取当前参数”，并确保所选手臂 J1–J8 的基础参数都读取成功。\n"
                "填入默认值不会使用界面预填值。",
            )
            return

        defaults = {}
        preserved = []
        for joint in range(1, 9):
            for spec in PARAMETERS:
                if spec.optional_read and (joint, spec.name) not in self.readback[side]:
                    value = self._raw_value(spec.name, self.cells[(joint, spec.name)].value())
                elif driver.parameter_default(joint, spec) is None:
                    value = self.readback[side].get((joint, spec.name),
                        self._raw_value(spec.name, self.cells[(joint, spec.name)].value()))
                    preserved.append(f"J{joint} {spec.name}")
                else:
                    value = float(driver.parameter_default(joint, spec))
                defaults[(joint, spec.name)] = self._display_value(spec.name, value)

        previous = self._snapshot_cells()
        if previous == defaults:
            self.status.setText("表格已经是驱动预设值；没有写入 CAN 或保存 Flash。")
            flash_button_text(self.restore_defaults_button, "✓ 已填入默认值", 900)
            return
        self._undo_stack.append(previous)
        self._redo_stack.clear()
        self._apply_snapshot(defaults)
        flash_button_text(self.restore_defaults_button, "✓ 已填入默认值", 900)
        preserved_text = "、".join(preserved) if preserved else "无"
        self.status.setText(
            "已将驱动预设值填入表格，没有写入 CAN 或保存 Flash。"
            f"保留当前读取值的项目（速度上限）：{preserved_text}。"
            "请检查数值；需要应用到电机时，再单独点击“写入、校验并发送 Flash 保存”。"
        )

    def _on_progress(self, percent, label):
        self.progress.setValue(percent); self.progress_label.setText(label)
        dialog = self.progress_dialog
        if dialog is not None:
            dialog.setLabelText(label)
            dialog.setValue(percent)

    def _on_worker_result(self, result):
        operation = self._active_operation
        side = self._active_side
        values = result.get("values", {})
        if operation == "read":
            # CAN 读回完成后，旧的写入标记不得参与当前样式判断。
            self.volatile[side] = {}
            self.readback[side].update(values)
            self.baseline[side].update(values)
            for (joint, name), value in values.items():
                if side == self._side():
                    box = self.cells[(joint, name)]
                    box.blockSignals(True); box.setValue(self._display_value(name, value)); box.blockSignals(False)
            errors = result.get("errors", [])
            for joint in range(1, 9):
                good = all((joint, p.name) in self.readback[side]
                           for p in PARAMETERS if not p.optional_read)
                optional_missing = any(p.optional_read and (joint, p.name) not in self.readback[side]
                                       for p in PARAMETERS)
                self.row_status[joint].setText(
                    "基础已读/看门狗未读回" if good and optional_missing else
                    ("读取完成" if good else "读取不完整"))
            if result.get("cancelled"):
                self.status.setText(f"读取已停止：已从 CAN 读到 {len(values)}/{8 * len(PARAMETERS)} 项；需完整读取后才能写入。")
            else:
                self.status.setText(
                    f"CAN 读取完成：{len(values)}/{8 * len(PARAMETERS)} 项成功。" +
                    (f"失败 {len(errors)} 项，检查 CAN 与电机响应后重试。" if errors else "所有值来自电机 CAN 读回。"))
                warnings = result.get("warnings", [])
                if warnings:
                    missing = "、".join(f"J{j} {name}" for j, name, _error in warnings)
                    self.status.setText(self.status.text() +
                        f" {missing} 未读回，已禁用这些项；不影响已完整读取的其他参数。")
            self._reset_history()
        else:
            self.readback[side].update(values)
            self.volatile[side].update(values)
            for (joint, name), value in values.items():
                if side == self._side():
                    self.row_status[joint].setText("写入读回完成")
            errors = result.get("errors", [])
            if result.get("success"):
                if result.get("flash_saved"):
                    requested = result.get("requested", list(values))
                    joints = sorted({joint for joint, _name in requested})
                    self.status.setText(
                        f"本次 {len(requested)} 项改动已逐项写入并 CAN 读回一致；"
                        f"仅向 {', '.join(f'J{j}' for j in joints)} 发送了 Flash 持久化保存帧。"
                        "持久性需安全重启后复读确认。"
                    )
                else:
                    self.status.setText(
                        "运行参数写入并读回一致；未保存 Flash，断电后可能恢复。"
                        if operation == "write_ram" else "参数写入读回完成，Flash 保存未确认完成。")
            else:
                error = errors[-1][2] if errors else "未知错误"
                if result.get("cancelled"):
                    self.status.setText("操作已在当前 CAN 事务结束后停止。部分已完成写入可能已生效；可用自动备份恢复。若 Flash 保存已开始，部分电机可能已收到保存帧。")
                elif result.get("phase") == "flash":
                    self.status.setText(f"Flash 保存阶段中止：{error}。参数写入与读回已完成，前序电机可能已收到 Flash 保存帧。")
                else:
                    self.status.setText(f"写入中止：{error}。已完成的参数可能已生效；可用 CAN 备份恢复。未执行后续 Flash 保存。")
            if result.get("success"):
                for key in values:
                    self.volatile[side].pop(key, None)
                self._reset_history()
        self._refresh_all()
        apply_current_language(self)

    def _on_worker_finished(self):
        dialog = self.progress_dialog
        self.progress_dialog = None
        if dialog is not None:
            dialog.blockSignals(True)
            dialog.close()
            dialog.deleteLater()
        self.worker = None
        self._active_operation = None
        self._active_side = None
        self._set_busy(False)

    def closeEvent(self, event):
        if self.worker is not None and self.worker.isRunning():
            QMessageBox.information(self, "参数事务正在进行", "等待当前 CAN 事务结束后再关闭窗口。")
            event.ignore(); return
        event.accept()

    def stop_for_parent_cleanup(self):
        """Stop a pending batch before RobotPage closes its CAN buses."""
        if self.worker is not None and self.worker.isRunning():
            self.worker.requestInterruption()
            # Let the current bounded CAN transaction finish; never kill a
            # worker between a parameter write and its readback.
            self.worker.wait()
            self.worker = None
        self.close()

