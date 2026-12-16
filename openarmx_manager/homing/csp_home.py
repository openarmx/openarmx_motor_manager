"""Verified CSP setup for the GUI's existing slow joint-zero trajectory.

Uses the driver API, never mechanical zero or Flash commands. J1–J7 use the
selected runtime home limit (default 10 deg/s). J8 retains any lower speed cap.
Does not tune motor gains or raise the current limit.
"""
import math
import time

from openarmx_arm_driver import MotorParameterClient, parameter_bounds_by_name
from openarmx_manager.homing.slow_home import slow_home, HOME_SPEED_DEG_S
from openarmx_manager.homing.home_transport import HomeTargets, retry_backpressure
from openarmx_manager.homing.home_setup_io import HomeSetupIO
from openarmx_manager.homing.home_feedback import read_fresh_status
from openarmx_manager.homing.home_stop import HomeStopped, stop_home_axes


STATUS_POSITION_STEP = 25.14 / 65535
STATUS_POSITION_TOLERANCE = 2 * STATUS_POSITION_STEP + 1e-4


def _read_raw_mechanical_position(client, joint):
    return client.read_mechanical_position(joint)


def _csp_home_impl(robot, *, settle_timeout=15.0, running=lambda: True,
                   log=lambda message: None, trajectory=slow_home, setup_io,
                   status_callback=None, speed_deg_s=HOME_SPEED_DEG_S):
    if not math.isfinite(settle_timeout) or not 1 <= settle_timeout <= 60:
        raise ValueError('回零到位等待须在1–60秒之间')
    if not math.isfinite(speed_deg_s) or not 0 < speed_deg_s <= HOME_SPEED_DEG_S:
        raise ValueError('回零参考速度须大于0且不超过10°/s')
    axes = [(arm, joint, ('右臂' if side == 0 else '左臂') + f'J{joint}')
            for side, arm in enumerate((robot.right_arm, robot.left_arm))
            for joint in arm.motor_ids]
    if not axes:
        raise RuntimeError('没有可回零的电机')
    clients = {id(arm): MotorParameterClient(arm.bus, timeout=0.1, settle_s=0.02)
               for arm in (robot.right_arm, robot.left_arm)}
    enabled = []
    touched = []
    sender = HomeTargets(running=running, log=log)

    def check_running():
        if not running():
            raise RuntimeError('回零任务已取消')

    def check(state, label, operation):
        if state != 0:
            raise RuntimeError(f'{label} {operation}失败：{state}')

    def transport(operation):
        value, _ = retry_backpressure(operation, running=running, log=log)
        return value

    def position(arm, joint, label):
        check_running()
        status = transport(lambda: read_fresh_status(
            arm, joint, timeout=0.05,
            on_retry=lambda attempt, wait, gap: log(
                f'{label}状态查询第{attempt}/3次未收到新鲜反馈，'
                f'已等待{wait * 1000:g} ms；{gap * 1000:g} ms后重试。')))
        if not status or not math.isfinite(status.get('angle', float('nan'))):
            raise RuntimeError(f'{label} 回零反馈缺失或无效')
        if status.get('fault_code', 0):
            raise RuntimeError(f'{label} 回零反馈故障：{status["fault_code"]}')
        if status_callback is not None:
            status_callback(0 if arm is robot.right_arm else 1, joint, dict(status))
        return status['angle']

    def keepalive():
        check_running()
        for arm, joint, label, target in enabled:
            sender.send(arm, joint, lambda: arm.move_joint_csp(
                joint, position=target, wait_response=False))

    setup_io.callback = keepalive

    # Reject missing feedback/unsafe limits before changing any mode.
    limits = {}
    for arm, joint, label in axes:
        check_running()
        actual_position = position(arm, joint, label)
        client = clients[id(arm)]
        current = client.read_by_name(joint, 'limit_cur')
        max_current = parameter_bounds_by_name(joint, 'limit_cur')[1]
        speed = client.read_by_name(joint, 'limit_spd')
        if not 0 < current <= max_current or not math.isfinite(speed) or speed <= 0:
            raise RuntimeError(f'{label} 限流/速度限制无效，未开始CSP回零')
        gains = {name: client.read_by_name(joint, name)
                 for name in ('loc_kp', 'spd_kp', 'spd_ki')}
        if (not all(math.isfinite(v) for v in gains.values()) or
                gains['loc_kp'] <= 0 or gains['spd_kp'] <= 0 or gains['spd_ki'] < 0):
            raise RuntimeError(f'{label} 位置/速度环增益无效，未开始CSP回零')
        current_target = client.read_position_reference(joint)
        expected_target = actual_position * arm.direction_multipliers.get(joint, 1.0)
        if not math.isclose(current_target, expected_target, abs_tol=math.radians(1), rel_tol=1e-6):
            log(
                f'{label} 当前LOC_REF与实测位置相差{abs(math.degrees(current_target-expected_target)):.2f}°；'
                '将先失能，以最新实测位置重建目标并读回校验，通过后才使能。')
        limits[(id(arm), joint)] = (math.radians(speed_deg_s) if joint != 8
            else min(speed, math.radians(speed_deg_s)))
        log(f'{label} CSP预检：loc_kp={gains["loc_kp"]:g}，spd_kp={gains["spd_kp"]:g}，'
            f'spd_ki={gains["spd_ki"]:g}，limit_cur={current:g} A（保持），'
            f'回零速度上限={math.degrees(limits[(id(arm), joint)]):.2f}°/s。')
    try:
        for arm, joint, label in axes:
            keepalive()
            touched.append((arm, joint, label))
            check(transport(lambda: arm.disable(joint, timeout=0.05)), label, '切换前停止/失能')
            keepalive()
            stopped = transport(lambda: read_fresh_status(arm, joint, timeout=0.05))
            if (not stopped or 'Reset模式' not in stopped.get('mode_status', '') or
                    stopped.get('fault_code', 0) or
                    not math.isfinite(stopped.get('angle', float('nan')))):
                raise RuntimeError(f'{label} 未确认无故障失能状态，禁止重建目标/使能')
            check(transport(lambda: arm.set_mode('csp', motor_id=joint, timeout=0.05)), label, '切换CSP')
            keepalive()
            if clients[id(arm)].read_run_mode(joint) != 5:
                raise RuntimeError(f'{label} RUN_MODE读回不是5，未启动轨迹')
            keepalive()
            clients[id(arm)].write_and_verify_by_name(joint, 'limit_spd', limits[(id(arm), joint)], joint)
            keepalive()
            start = position(arm, joint, label)
            raw_start = transport(lambda: _read_raw_mechanical_position(
                clients[id(arm)], joint))
            direction = arm.direction_multipliers.get(joint, 1.0)
            precise_start = raw_start * direction
            after_read = position(arm, joint, label)
            if (not math.isfinite(precise_start) or
                    max(abs(precise_start - start), abs(precise_start - after_read))
                    > STATUS_POSITION_TOLERANCE):
                raise RuntimeError(f'{label} 高精度位置与状态帧不一致，未使能')
            start = precise_start
            # Stage and VERIFY the starting target while disabled. Firmware
            # which ignores this write must never enable toward a stale target.
            keepalive()
            check(transport(lambda: arm.move_joint_csp(joint, position=start, wait_response=False)), label, '初始化当前位置目标')
            expected = raw_start
            raw_target = None
            disabled_start = start
            for attempt in range(1, 11):
                # Some firmware applies Type-18 CSP references asynchronously.
                # Allow settling and require matching Type-17 readback before
                # starting the trajectory; no retry advances the target.
                setup_io.sleep(0.03)
                keepalive()
                # Reset firmware can track measured position as it settles.
                # Refresh only the measured seed; never advance toward zero.
                raw_start = transport(lambda: _read_raw_mechanical_position(
                    clients[id(arm)], joint))
                measured = position(arm, joint, label)
                start = raw_start * direction
                if (not math.isfinite(start) or
                        abs(start - measured) > STATUS_POSITION_TOLERANCE):
                    raise RuntimeError(f'{label} 高精度位置与状态帧不一致，未使能')
                if abs(start - disabled_start) > math.radians(1):
                    raise RuntimeError(f'{label} 初始化期间位置变化超过1°，未使能')
                expected = raw_start
                check(transport(lambda: arm.move_joint_csp(joint, position=start,
                      wait_response=False)), label, '重建当前位置目标')
                raw_target = transport(lambda: clients[id(arm)].read_position_reference(joint))
                if math.isclose(raw_target, expected, abs_tol=1e-4, rel_tol=1e-6):
                    break
                log(f'{label} LOC_REF读回尚未匹配（{attempt}/10）：目标={expected:.6f} rad，读回={raw_target:.6f} rad；自动刷新实测起点后重试。')
            else:
                raise RuntimeError(
                    f'{label} LOC_REF初始化读回不一致，禁止启动轨迹：'
                    f'目标={expected:.6f} rad，读回={raw_target:.6f} rad；'
                    '固件未确认失能期间的目标写入，未使能，避免追逐旧目标。')
            actual = position(arm, joint, label)
            if abs(actual - disabled_start) > math.radians(1):
                raise RuntimeError(f'{label} 初始化期间位置变化超过1°，未使能')
            check(transport(lambda: arm.enable(joint, timeout=0.05)), label, '使能CSP')
            enabled.append((arm, joint, label, start))
            keepalive()
            actual = position(arm, joint, label)
            if abs(actual - start) > math.radians(1):
                raise RuntimeError(f'{label} 使能后偏移超过1°，未启动轨迹')
            keepalive()
        log('所有电机CSP模式、速度上限已逐轴读回校验，目标已初始化为实测位置；即将开始慢速回零。')
        result = trajectory(robot, mode='csp', settle_timeout=settle_timeout,
                            running=running, log=log, initial_keepalive=keepalive,
                            speed_deg_s=speed_deg_s,
                            axis_speed_limits_deg_s={key: min(speed_deg_s, math.degrees(value))
                                for key, value in limits.items()},
                            status_callback=status_callback)
        log('CSP回零结束：未写Flash；电机保留CSP模式和本次回零速度上限。'
            '任务结束后停止连续下发，已开启的电机看门狗仍按其超时规则生效。')
        return result
    except Exception:
        # A cancelled setup must not suppress the cleanup stop transactions.
        setup_io.stop_pumping()
        if not running():
            stop_home_axes(robot, log=log, status_callback=status_callback)
            raise HomeStopped('回零已停止，双臂电机已失能。')
        # Do not continue toward zero after a fault, lost feedback or user stop.
        # No restore of a previous mode/target which might restart motion.
        for arm, joint, label in reversed(touched):
            try:
                # A temporarily full TX queue must not suppress the stop frame.
                state, _ = retry_backpressure(
                    lambda: arm.disable(joint, timeout=0.05), log=log)
                if state != 0:
                    time.sleep(0.01)
                    state, _ = retry_backpressure(
                        lambda: arm.disable(joint, timeout=0.05), log=log)
                stopped = read_fresh_status(arm, joint, timeout=0.1)
                confirmed = ('Reset模式' in stopped.get('mode_status', '')
                             and not stopped.get('fault_code', 0))
                log(f'{label} CSP回零中止，停止/失能返回码={state}，'
                    f'新鲜反馈确认失能={confirmed}。')
            except Exception as exc:
                log(f'{label} 停止/失能未确认：{exc}')
        raise


def csp_home(robot, *, settle_timeout=15.0, running=lambda: True,
             log=lambda message: None, trajectory=slow_home, status_callback=None,
             speed_deg_s=HOME_SPEED_DEG_S):
    with HomeSetupIO(robot) as setup_io:
        return _csp_home_impl(robot, settle_timeout=settle_timeout,
            running=running, log=log, setup_io=setup_io,
            trajectory=setup_io.wrap_motion(trajectory), status_callback=status_callback,
            speed_deg_s=speed_deg_s)
