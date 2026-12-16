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
@File    :   RobotWorker.py
@Time    :   2026/01/05 18:46:58
@Author  :   Wei Lindong 
@Desc    :   单个机器人控制Worker - 支持多机器人系统
'''



import time
import copy
import math
from PySide6.QtCore import QThread, Signal
from openarmx_arm_driver import Robot, OpenArmXError
from openarmx_manager.utils.ros_control_interlock import ensure_direct_can_available, MotorStatusBus
from openarmx_manager.homing.slow_home import slow_home, HOME_SPEED_DEG_S
from openarmx_manager.homing.csp_home import csp_home
from openarmx_manager.homing.home_stop import HomeStopped, HomeStopError, stop_home_axes


class RobotWorker(QThread):
    """单个机器人控制Worker线程"""

    # 定义信号
    log_signal = Signal(str, str)  # (message, level)
    finished_signal = Signal(bool, str)  # (success, message)
    motor_status_signal = Signal(int, int, dict)  # (can_channel, motor_id, info)
    error_signal = Signal(str, str, str)  # (arm_name, operation, error_details) - 电机错误信号

    def __init__(self, task, robot=None, **kwargs):
        super().__init__()
        self.task = task
        self.robot = robot  # 使用已创建的Robot实例
        self.task_params = kwargs
        self._is_running = True
        self.home_cancelled = False
        self.failed_motors = []  # 记录失败的电机列表

    def run(self):
        """线程主函数"""
        try:
            if self.task == 'check_status':
                self._check_status()
                return
            channels = []
            for arm_attr in ('left_arm', 'right_arm'):
                arm = getattr(self.robot, arm_attr, None)
                ch = getattr(arm, 'can_channel', None) if arm is not None else None
                if isinstance(ch, str) and ch.strip():
                    channels.append(ch.strip())
            if channels:
                ensure_direct_can_available(channels=tuple(channels))
            else:
                ensure_direct_can_available()
            for arm in (self.robot.left_arm, self.robot.right_arm):
                reset = getattr(arm.bus, 'reset_interlock', None)
                if reset is not None:
                    reset()
            if self.task == 'enable_all':
                self._enable_all()
            elif self.task == 'disable_all':
                self._disable_all()
            elif self.task == 'go_home':
                self._go_home()
            elif self.task == 'set_zero':
                self._set_zero()
            elif self.task == 'test_all':
                self._test_all()
            elif self.task == 'single_motor_mit':
                self._single_motor_mit()
            else:
                self.log_signal.emit(f"未知任务类型: {self.task}", "ERROR")
                self.finished_signal.emit(False, "未知任务")
        except Exception as e:
            self.log_signal.emit(f"任务执行出错: {str(e)}", "ERROR")
            self.finished_signal.emit(False, str(e))

    def stop(self):
        """停止线程"""
        self._is_running = False
        # Robot实例由RobotPage管理，不在这里关闭

    # ==================== 电机控制任务 ====================

    def _enable_all(self):
        """启用所有电机"""
        self.log_signal.emit("启用所有电机...", "INFO")
        self.failed_motors = []  # 清空失败记录

        def progress_callback(arm_name, motor_id, success, error_msg, exec_time):
            """实时进度回调 - 每个电机操作完成时调用"""
            arm_cn = "右臂" if arm_name == "right" else "左臂"

            if success:
                self.log_signal.emit(
                    f"✓ {arm_cn} 电机 {motor_id}: 使能成功 ({exec_time:.3f}s)",
                    "SUCCESS"
                )
            else:
                self.log_signal.emit(
                    f"✗ {arm_cn} 电机 {motor_id}: 使能失败 - {error_msg} ({exec_time:.3f}s)",
                    "ERROR"
                )
                # 记录失败的电机
                self.failed_motors.append(f"{arm_cn} 电机{motor_id}")
                # 立即发送错误信号弹窗
                self.error_signal.emit(
                    arm_cn,
                    f"电机 {motor_id} 使能失败",
                    error_msg
                )

        try:
            # 调用 enable_all 并传入 progress_callback
            results = self.robot.enable_all(
                verbose=True,
                timeout=2.0,
                progress_callback=progress_callback
            )

            # 输出总结信息
            summary = results['summary']
            total = summary['total']
            success_count = summary['success']
            failed_count = summary['failed']
            total_time = summary['total_time']

            if failed_count == 0:
                self.log_signal.emit(
                    f"所有电机已启用 ({success_count}/{total} 成功，耗时 {total_time:.3f}s)",
                    "SUCCESS"
                )
                self.finished_signal.emit(True, "所有电机已启用")
            else:
                self.log_signal.emit(
                    f"电机启用完成，但有 {failed_count} 个失败 ({success_count}/{total} 成功，耗时 {total_time:.3f}s)",
                    "WARNING"
                )
                self.finished_signal.emit(
                    False,
                    f"{failed_count} 个电机启用失败: {', '.join(self.failed_motors)}"
                )

        except Exception as e:
            self.log_signal.emit(f"启用失败: {str(e)}", "ERROR")
            self.finished_signal.emit(False, str(e))

    def _disable_all(self):
        """禁用所有电机"""
        self.log_signal.emit("禁用所有电机...", "INFO")
        self.failed_motors = []  # 清空失败记录

        def progress_callback(arm_name, motor_id, success, error_msg, exec_time):
            """实时进度回调 - 每个电机操作完成时调用"""
            arm_cn = "右臂" if arm_name == "right" else "左臂"

            if success:
                self.log_signal.emit(
                    f"✓ {arm_cn} 电机 {motor_id}: 停止成功 ({exec_time:.3f}s)",
                    "SUCCESS"
                )
            else:
                self.log_signal.emit(
                    f"✗ {arm_cn} 电机 {motor_id}: 停止失败 - {error_msg} ({exec_time:.3f}s)",
                    "ERROR"
                )
                # 记录失败的电机
                self.failed_motors.append(f"{arm_cn} 电机{motor_id}")
                # 立即发送错误信号弹窗
                self.error_signal.emit(
                    arm_cn,
                    f"电机 {motor_id} 停止失败",
                    error_msg
                )

        try:
            if self.robot:
                # 调用 disable_all 并传入 progress_callback
                results = self.robot.disable_all(
                    verbose=True,
                    timeout=2.0,
                    progress_callback=progress_callback
                )

                # 输出总结信息
                summary = results['summary']
                total = summary['total']
                success_count = summary['success']
                failed_count = summary['failed']
                total_time = summary['total_time']

                if failed_count == 0:
                    self.log_signal.emit(
                        f"所有电机已停止 ({success_count}/{total} 成功，耗时 {total_time:.3f}s)",
                        "SUCCESS"
                    )
                    self.finished_signal.emit(True, "所有电机已停止")
                else:
                    self.log_signal.emit(
                        f"电机停止完成，但有 {failed_count} 个失败 ({success_count}/{total} 成功，耗时 {total_time:.3f}s)",
                        "WARNING"
                    )
                    self.finished_signal.emit(
                        False,
                        f"{failed_count} 个电机停止失败: {', '.join(self.failed_motors)}"
                    )

        except Exception as e:
            self.log_signal.emit(f"停止失败: {str(e)}", "ERROR")
            self.finished_signal.emit(False, str(e))

    def _check_home_start(self):
        """Read all expected axes before any mode change, enable or target."""
        outside, invalid = [], []
        for side, arm in enumerate((self.robot.right_arm, self.robot.left_arm)):
            for joint in range(1, 9):
                if not self._is_running:
                    raise RuntimeError('回零任务已取消')
                label = ('右臂' if side == 0 else '左臂') + f' J{joint}'
                try:
                    status = arm.get_status(joint, timeout=0.15)
                    if (not status or not math.isfinite(status.get('angle', float('nan')))
                            or status.get('fault_code', 0)):
                        raise ValueError('反馈缺失、位置无效或存在故障')
                    self.motor_status_signal.emit(side, joint, status)
                    angle = status['angle']
                    if abs(angle) > math.pi / 2:
                        outside.append(f'{label}：{math.degrees(angle):+.2f}°')
                except Exception as exc:
                    invalid.append(f'{label}：{exc}')
        reasons = []
        if outside:
            reasons.append('以下关节距零位超过90°，禁止自动回零：\n' + '\n'.join(outside) +
                           '\n请先确保机械臂被安全支撑并停止控制，在可安全人工调整的状态下，'
                           '人工将上述关节旋转至距0点小于90°的区域，再次点击回零。')
        if invalid:
            reasons.append('以下关节无法完成回零位置检查，禁止回零；请检查供电、硬件线路及故障：\n' +
                           '\n'.join(invalid))
        if reasons:
            raise RuntimeError('\n\n'.join(reasons))
        self.log_signal.emit('回零前检查通过：双臂J1–J8均有有效位置反馈，距零位均不超过90°。', 'INFO')

    def _go_home(self):
        """电机回零"""
        self.log_signal.emit("电机回零中...", "INFO")
        self.failed_motors = []  # 清空失败记录

        try:
            speed = self.task_params.get('home_speed_deg_s', HOME_SPEED_DEG_S)
            if not math.isfinite(speed) or not 0 < speed <= HOME_SPEED_DEG_S:
                raise ValueError('回零参考速度须大于0且不超过10°/s')
            self._check_home_start()
            mode = self.task_params.get('home_mode', 'csp')
            if mode == 'csp':
                self.log_signal.emit('CSP慢速回零：先逐轴校验并初始化当前目标，再启动轨迹。', 'INFO')
                result = csp_home(self.robot,
                                  speed_deg_s=speed,
                                  status_callback=self.motor_status_signal.emit,
                                  settle_timeout=self.task_params.get('home_settle_timeout', 15.0),
                                  running=lambda: self._is_running,
                                  log=lambda message: self.log_signal.emit(message, 'INFO'))
                if not self._is_running:
                    raise RuntimeError('回零任务已取消')
                self._finish_home('CSP慢速回零', result)
                return
            if mode != 'mit':
                raise ValueError('回零模式必须为 CSP 或 MIT')
            # 设置为MIT模式
            self.log_signal.emit("设置MIT模式...", "INFO")
            self._prepare_home_mit('mode')

            # 启用所有电机
            self.log_signal.emit("启用所有电机...", "INFO")
            self._prepare_home_mit('enable')

            # 回到零位
            self.log_signal.emit("移动到零位...", "INFO")
            result = slow_home(self.robot, kp=self.task_params.get('home_kp', 50.0),
                               speed_deg_s=speed,
                               status_callback=self.motor_status_signal.emit,
                               kd=self.task_params.get('home_kd', 1.0),
                               settle_timeout=self.task_params.get('home_settle_timeout', 15.0),
                               running=lambda: self._is_running,
                               log=lambda message: self.log_signal.emit(message, 'INFO'))
            if not self._is_running:
                raise RuntimeError('回零任务已取消')
            self._finish_home('MIT慢速回零', result)
        except Exception as e:
            if not self._is_running and not isinstance(e, HomeStopError):
                try:
                    if not isinstance(e, HomeStopped):
                        stop_home_axes(self.robot,
                            log=lambda message: self.log_signal.emit(message, 'INFO'),
                            status_callback=self.motor_status_signal.emit)
                    self.home_cancelled = True
                    message = '回零已停止，双臂电机已失能。'
                    self.log_signal.emit(message, 'INFO')
                    self.finished_signal.emit(False, message)
                    return
                except Exception as stop_error:
                    e = stop_error
            self.log_signal.emit(f"回零失败: {str(e)}", "ERROR")
            self.finished_signal.emit(False, str(e))

    def _finish_home(self, label, result):
        self.log_signal.emit('回零到位校验通过，正在失能全部电机并核验新鲜反馈…', 'INFO')
        stop_home_axes(self.robot,
            log=lambda message: self.log_signal.emit(message, 'INFO'),
            status_callback=self.motor_status_signal.emit)
        if not self._is_running:
            raise HomeStopped('回零已停止，双臂电机已失能。')
        message = (f'{label}完成：{result["axes"]} 轴到位，'
                   f'到位校验最大误差 {result["max_error_deg"]:.3f}°；全部电机已确认失能。')
        self.log_signal.emit(message, 'SUCCESS')
        self.finished_signal.emit(True, message)

    def _prepare_home_mit(self, operation):
        # Bulk SDK preparation cannot be cancelled between axes. Keep this
        # exclusive worker in charge and check cancellation before every axis.
        for arm in (self.robot.right_arm, self.robot.left_arm):
            for joint in arm.motor_ids:
                if not self._is_running:
                    raise RuntimeError('回零任务已取消')
                state = (arm.set_mode('mit', motor_id=joint, timeout=0.05)
                         if operation == 'mode' else arm.enable(joint, timeout=0.05))
                if state != 0:
                    name = 'MIT 模式切换' if operation == 'mode' else '电机使能'
                    raise RuntimeError(f'J{joint} {name}失败，未开始回零轨迹')
                time.sleep(0.0005)

    def _set_zero(self):
        """设置零点"""
        self.log_signal.emit("设置零点...", "INFO")
        self.failed_motors = []  # 清空失败记录

        def progress_callback(arm_name, motor_id, success, error_msg, exec_time):
            """实时进度回调"""
            arm_cn = "右臂" if arm_name == "right" else "左臂"

            if success:
                self.log_signal.emit(
                    f"✓ {arm_cn} 电机 {motor_id}: 零点设置成功 ({exec_time:.3f}s)",
                    "SUCCESS"
                )
            else:
                self.log_signal.emit(
                    f"✗ {arm_cn} 电机 {motor_id}: 零点设置失败 - {error_msg} ({exec_time:.3f}s)",
                    "ERROR"
                )
                self.failed_motors.append(f"{arm_cn} 电机{motor_id}")
                # 发送错误信号
                self.error_signal.emit(
                    arm_cn,
                    f"电机 {motor_id} 零点设置失败",
                    error_msg
                )

        try:
            # 调用SDK设置零点
            results = self.robot.set_zero_all(
                verbose=True,
                timeout=2.0,
                progress_callback=progress_callback
            )

            # 检查结果
            summary = results['summary']
            if summary['failed'] == 0:
                self.log_signal.emit(
                    f"零点设置完成 ({summary['success']}/{summary['total']} 成功，耗时 {summary['total_time']:.3f}s)",
                    "SUCCESS"
                )
                self.finished_signal.emit(True, "零点设置完成")
            else:
                self.log_signal.emit(
                    f"零点设置完成，但有 {summary['failed']} 个失败",
                    "WARNING"
                )
                self.finished_signal.emit(
                    False,
                    f"{summary['failed']} 个电机零点设置失败: {', '.join(self.failed_motors)}"
                )

        except Exception as e:
            self.log_signal.emit(f"零点设置失败: {str(e)}", "ERROR")
            self.finished_signal.emit(False, str(e))

    def _test_all(self):
        """测试全部电机"""
        self.log_signal.emit("测试全部电机...", "INFO")

        try:
            # 设置为MIT模式
            self.robot.set_mode_all('mit')

            # 启用所有电机
            self.robot.enable_all()

            # 简单的测试运动
            self.log_signal.emit("执行测试运动...", "INFO")

            # 小幅度运动测试
            test_angle = 0.3  # 0.3 rad 约 17.2 度
            self.robot.test_motor_one_by_one([test_angle]*8, [test_angle]*8, kp=10.0, kd=2.0)

            self.log_signal.emit("电机测试完成", "SUCCESS")
            self.finished_signal.emit(True, "测试完成")
        except OpenArmXError as e:
            self.log_signal.emit(f"测试失败: {str(e)}", "ERROR")
            self.finished_signal.emit(False, str(e))

    def _check_status(self):
        """检查电机状态"""
        silent = bool(self.task_params.get('silent', False))
        timeout = float(self.task_params.get('timeout', 0.08 if silent else 0.2))
        if not silent:
            self.log_signal.emit("检查电机状态...", "INFO")

        try:
            right_channel = self.task_params.get('right_channel', 'can0')
            left_channel = self.task_params.get('left_channel', 'can1')

            total_count = 0
            # Keep the shared Arm buses protected for all other operations.
            right_arm = copy.copy(self.robot.right_arm)
            left_arm = copy.copy(self.robot.left_arm)
            right_arm.bus = MotorStatusBus(self.robot.right_arm.bus)
            left_arm.bus = MotorStatusBus(self.robot.left_arm.bus)

            missing = []
            for side, arm, channel, label in ((0, right_arm, right_channel, '右臂'),
                                               (1, left_arm, left_channel, '左臂')):
                if not silent:
                    self.log_signal.emit(f'检查{label} ({channel})...', 'INFO')
                for motor_id in range(1, 9):
                    if not self._is_running:
                        return
                    error = '反馈超时，未收到状态'
                    try:
                        status = arm.get_status(motor_id, timeout=timeout)
                    except Exception as exc:
                        status = None
                        error = str(exc)
                    if status:
                        self.motor_status_signal.emit(side, motor_id, dict(status, available=True))
                        total_count += 1
                    else:
                        name = f'{label} J{motor_id}（{channel}，ID={motor_id}）'
                        missing.append(name)
                        self.motor_status_signal.emit(side, motor_id, {'available': False, 'error': error})
                        if not silent:
                            self.log_signal.emit(
                                f'{name} 电机缺失/未响应：{error}。请检查电机供电、硬件线路、CAN 接线/终端电阻和电机 ID。',
                                'WARNING')
            if missing:
                message = (f'电机状态检查：应有16个，检测到{total_count}个，缺失/未响应{len(missing)}个：'
                           + '、'.join(missing) + '。\n请检查电机供电、硬件线路、CAN 接线/终端电阻和电机 ID（每臂应为1–8）。'
                           '未响应不等同于已确认硬件损坏。')
                if not silent:
                    self.log_signal.emit(message, 'WARNING')
                self.finished_signal.emit(False, message)
            else:
                if not silent:
                    self.log_signal.emit('电机状态检查完成：左右臂 J1–J8 全部响应（16/16）。', 'SUCCESS')
                self.finished_signal.emit(True, '左右臂电机齐全（16/16）')

        except OpenArmXError as e:
            if not silent:
                self.log_signal.emit(f"状态检查失败: {str(e)}", "ERROR")
            self.finished_signal.emit(False, str(e))

    def _single_motor_mit(self):
        """单电机MIT模式控制"""
        # 获取参数
        arm_name = self.task_params.get('arm_name')
        motor_id = self.task_params.get('motor_id')
        params = self.task_params.get('params', {})

        arm_cn = "右臂" if arm_name == "right" else "左臂"

        # 检查是否是失能命令
        if params.get('disable', False):
            self.log_signal.emit(
                f"失能 {arm_cn} 电机 {motor_id}...",
                "INFO"
            )

            try:
                # 获取对应的Arm对象
                arm = self.robot.right_arm if arm_name == "right" else self.robot.left_arm

                # 失能电机
                state = arm.disable(motor_id, timeout=1.0, verbose=True)

                if state == 0:
                    self.log_signal.emit(
                        f"✓ {arm_cn} 电机 {motor_id}: 失能成功",
                        "SUCCESS"
                    )
                    self.finished_signal.emit(True, f"{arm_cn} 电机 {motor_id} 已失能")
                else:
                    self.log_signal.emit(
                        f"✗ {arm_cn} 电机 {motor_id}: 失能失败 (state={state})",
                        "ERROR"
                    )
                    self.error_signal.emit(
                        arm_cn,
                        f"电机 {motor_id} 失能失败",
                        f"返回状态码: {state}"
                    )
                    self.finished_signal.emit(False, f"{arm_cn} 电机 {motor_id} 失能失败")

            except Exception as e:
                self.log_signal.emit(
                    f"✗ {arm_cn} 电机 {motor_id}: 失能出错 - {str(e)}",
                    "ERROR"
                )
                self.error_signal.emit(arm_cn, f"电机 {motor_id} 失能出错", str(e))
                self.finished_signal.emit(False, str(e))

            return

        # 正常的MIT模式控制流程
        self.log_signal.emit(
            f"控制 {arm_cn} 电机 {motor_id} (MIT模式)...",
            "INFO"
        )

        try:
            # 获取对应的Arm对象
            arm = self.robot.right_arm if arm_name == "right" else self.robot.left_arm

            # 步骤1: 切换为MIT模式
            self.log_signal.emit(f"步骤1: 设置 {arm_cn} 电机 {motor_id} 为MIT模式...", "INFO")
            state = arm.set_mode('mit', motor_id, timeout=1.0, verbose=True)
            if state != 0:
                self.log_signal.emit(
                    f"✗ {arm_cn} 电机 {motor_id}: MIT模式设置失败 (state={state})",
                    "ERROR"
                )
                self.error_signal.emit(
                    arm_cn,
                    f"电机 {motor_id} MIT模式设置失败",
                    f"返回状态码: {state}"
                )
                self.finished_signal.emit(False, f"{arm_cn} 电机 {motor_id} MIT模式设置失败")
                return
            self.log_signal.emit(f"✓ MIT模式设置成功", "SUCCESS")

            # 步骤2: 使能电机
            self.log_signal.emit(f"步骤2: 使能 {arm_cn} 电机 {motor_id}...", "INFO")
            state = arm.enable(motor_id, timeout=1.0, verbose=True)
            if state != 0:
                self.log_signal.emit(
                    f"✗ {arm_cn} 电机 {motor_id}: 使能失败 (state={state})",
                    "ERROR"
                )
                self.error_signal.emit(
                    arm_cn,
                    f"电机 {motor_id} 使能失败",
                    f"返回状态码: {state}"
                )
                self.finished_signal.emit(False, f"{arm_cn} 电机 {motor_id} 使能失败")
                return
            self.log_signal.emit(f"✓ 电机使能成功", "SUCCESS")

            # 步骤3: 控制电机运动
            self.log_signal.emit(f"步骤3: 发送运动控制命令...", "INFO")
            state = self.robot.move_one_joint_mit(
                arm=arm_name,
                motor_id=motor_id,
                position=params.get('position', 0.0),
                velocity=params.get('velocity', 0.0),
                torque=params.get('torque', 0.0),
                kp=params.get('kp', 10.0),
                kd=params.get('kd', 1.0),
                wait_response=False,
                timeout=1.0,
                verbose=True
            )

            if state == 0:
                self.log_signal.emit(
                    f"✓ {arm_cn} 电机 {motor_id}: 控制命令发送成功",
                    "SUCCESS"
                )
                self.finished_signal.emit(True, f"{arm_cn} 电机 {motor_id} 控制成功")
            else:
                self.log_signal.emit(
                    f"✗ {arm_cn} 电机 {motor_id}: 控制命令发送失败 (state={state})",
                    "ERROR"
                )
                self.error_signal.emit(
                    arm_cn,
                    f"电机 {motor_id} 控制失败",
                    f"返回状态码: {state}"
                )
                self.finished_signal.emit(False, f"{arm_cn} 电机 {motor_id} 控制失败")

        except Exception as e:
            self.log_signal.emit(
                f"✗ {arm_cn} 电机 {motor_id}: 控制出错 - {str(e)}",
                "ERROR"
            )
            self.error_signal.emit(
                arm_cn,
                f"电机 {motor_id} 控制出错",
                str(e)
            )
            self.finished_signal.emit(False, str(e))
