"""Verified homing disable, owned by the existing worker and CAN buses."""
import time

from openarmx_arm_driver import send_motor_stop_frame
from openarmx_manager.homing.home_feedback import read_fresh_status
from openarmx_manager.homing.home_transport import retry_backpressure


class HomeStopped(RuntimeError):
    """The requested stop has been confirmed for every motor."""


class HomeStopError(RuntimeError):
    """At least one motor could not be confirmed disabled."""


def stop_home_axes(robot, *, log=lambda text: None, status_callback=None):
    """Send ALL stop frames before waiting for any axis to confirm Reset."""
    axes = [(side, arm, joint) for side, arm in enumerate(
        (robot.right_arm, robot.left_arm)) for joint in arm.motor_ids]
    failures = []
    for side, arm, joint in axes:
        label = ('右臂' if side == 0 else '左臂') + f' J{joint}'
        try:
            retry_backpressure(
                lambda: send_motor_stop_frame(arm.bus, joint, timeout=0.0), log=log)
            time.sleep(0.0005)
        except Exception as exc:
            failures.append(f'{label} 停止指令失败：{exc}')
    for side, arm, joint in axes:
        label = ('右臂' if side == 0 else '左臂') + f' J{joint}'
        try:
            status = read_fresh_status(arm, joint, timeout=0.1)
            if status_callback is not None:
                status_callback(side, joint, dict(status))
            if 'Reset模式' not in status.get('mode_status', '') or status.get('fault_code') != 0:
                raise RuntimeError('新鲜反馈未确认无故障失能状态')
        except Exception as exc:
            failures.append(f'{label} 停止状态未确认：{exc}')
    if not axes or failures:
        raise HomeStopError('回零失能未确认：' + ('；'.join(failures) or '没有电机'))
    log(f'回零失能核验：{len(axes)} 轴均已通过新鲜反馈确认失能。')
