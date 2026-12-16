"""One cooperative event loop owns both target TX and feedback RX while homing."""
import math
import time

from openarmx_manager.homing.home_feedback import HomeFeedback
from openarmx_manager.homing.home_transport import ScheduledHomeTargets


def run_scheduled_home(robot, *, kp=50.0, kd=1.0, settle_timeout=15.0,
                       mode='mit', running=lambda: True, log=lambda text: None,
                       clock=time.monotonic, sleep=time.sleep,
                       initial_keepalive=lambda: None, speed_deg_s=10.0,
                       feedback_factory=HomeFeedback, wall_clock=time.time,
                       status_callback=None, axis_speed_limits_deg_s=None):
    # Import here to keep the shared trajectory functions free of an import cycle.
    from openarmx_manager.homing.slow_home import home_duration, home_reference
    if mode not in ('mit', 'csp'):
        raise ValueError('回零模式必须为 MIT 或 CSP')
    if mode == 'mit' and (not math.isfinite(kp) or not 1 <= kp <= 50):
        raise ValueError('回零Kp须在1–50之间')
    if mode == 'mit' and (not math.isfinite(kd) or not 0 <= kd <= 5):
        raise ValueError('回零Kd须在0–5之间')
    if not math.isfinite(settle_timeout) or not 1 <= settle_timeout <= 60:
        raise ValueError('回零到位等待须在1–60秒之间')
    if not math.isfinite(speed_deg_s) or not 0 < speed_deg_s <= 10:
        raise ValueError('回零参考速度须大于0且不超过10°/s')
    axes = [(arm, j) for arm in (robot.right_arm, robot.left_arm) for j in arm.motor_ids]
    if not axes:
        raise RuntimeError('没有可回零的电机')
    speeds = [speed_deg_s]*len(axes)
    if axis_speed_limits_deg_s is not None:
        if set(axis_speed_limits_deg_s) != {(id(arm), j) for arm, j in axes}:
            raise ValueError('回零逐轴速度限制必须覆盖全部电机')
        speeds = [axis_speed_limits_deg_s[(id(arm), j)] for arm, j in axes]
        if any(not math.isfinite(v) or not 0 < v <= speed_deg_s for v in speeds):
            raise ValueError('回零逐轴速度限制须为正数且不超过所选速度')
    labels = [('右臂' if arm is robot.right_arm else '左臂')+f'J{j}' for arm,j in axes]
    feedback = feedback_factory(robot, clock=clock, wall_clock=wall_clock,
                                running=running, log=log)
    # Acquire post-session, type-2, fresh feedback from ALL axes before motion.
    # CSP setup keepalive is used only during this bounded acquisition stage.
    while True:
        if not running():
            raise RuntimeError('回零任务已取消')
        initial_keepalive()
        feedback.service()
        starts = feedback.positions()
        if status_callback is not None:
            feedback.publish_status(status_callback)
        if all(q is not None for q in starts):
            break
        sleep(0.0005)
    sender = ScheduledHomeTargets(axes, running=running, log=log, clock=clock)
    # Synchronize all axes by the longest required duration, accounting for
    # each axis's own distance and speed cap. A stationary slow gripper must
    # not reduce the speed of all seven arm joints.
    duration = max(home_duration([q], speed_deg_s=v) for q, v in zip(starts, speeds))
    hard_limit = max(60.0, 3*settle_timeout)
    log(f'慢速回零：参考速度≤{speed_deg_s:g}°/s，加速度≤5°/s²，轨迹{duration:.1f}秒。')
    log('回零通信：两条CAN分别排程；每轴目标最高50 Hz，每轴状态查询约10 Hz错峰下发；'
        '非阻塞集中接收，帧间隔至少0.5 ms，不逐轴等待反馈。')
    if mode == 'mit':
        log(f'MIT Kp={kp:g}、Kd={kd:g}；首秒Kp平滑上升，不调整内部增益或限流。')
    else:
        log('CSP使用电机内部位置/速度环，MIT Kp/Kd不参与。')
    log(f'到位基础等待{settle_timeout:g}秒；持续收敛自动续等，总上限{hard_limit:g}秒。')
    elapsed = 0.0
    last_loop = clock()
    last_check = -float('inf')
    checked_sequences = (0,)*len(axes)
    previous = None
    stable_since = in_band_since = settle_start = None
    progress_reference = progress_times = None
    last_log = -float('inf')
    extended = False
    endpoint_sent = set()
    recovery_barrier = None
    while True:
        if not running():
            raise RuntimeError('回零任务已取消')
        now = clock()
        feedback.service(allow_query=sender.query_allowed, query_sent=sender.query_sent)
        actual = feedback.positions()
        if status_callback is not None:
            feedback.publish_status(status_callback)
        sequences = feedback.sequences()
        if sender.recovered or feedback.recovered:
            recovery_barrier = sequences
            stable_since = None
            previous = None
            sender.recovered = feedback.recovered = False
        if recovery_barrier is not None and all(a>b for a,b in zip(sequences,recovery_barrier)):
            recovery_barrier = None
        hold = bool(sender.blocked) or feedback.hold or recovery_barrier is not None
        if hold:
            stable_since = None
        else:
            # A host stall never causes a large catch-up reference jump.
            elapsed = min(duration, elapsed+min(0.0005, max(0.0, now-last_loop)))
        last_loop = now
        references = [home_reference(q,elapsed,duration) for q in starts]
        u = min(1.0,elapsed)
        blend = max(0.0, min(1.0, 10*u**3-15*u**4+6*u**5))
        initial_kp = min(10.0, kp)
        current_kp = max(initial_kp, min(kp, initial_kp+(kp-initial_kp)*blend))
        for i, ((arm,joint),(q,dq)) in enumerate(zip(axes,references)):
            # Bus staggering must not advance an axis before its first seed.
            first_target = (id(arm), joint) not in sender.last_sent
            command_q, command_dq = (starts[i], 0.0) if first_target else (q, dq)
            if hold:
                command_dq = 0.0
            command_kp = initial_kp if first_target else current_kp
            def command():
                if mode == 'csp':
                    return arm.move_joint_csp(joint,position=command_q,wait_response=False,verbose=False)
                return arm.move_joint_mit(joint,position=command_q,velocity=command_dq,torque=0.0,
                    kp=command_kp,kd=kd,wait_response=False,verbose=False)
            if sender.send(arm,joint,command) and elapsed >= duration:
                endpoint_sent.add(i)
        # Give this cycle a chance to refresh a target after a short host or
        # CAN scheduling pause.  Checking before the sends would turn a
        # recoverable delay into an immediate homing failure.
        sender.check_deadlines()
        if any(abs(q-ref[0]) > math.radians(10) for q,ref in zip(actual,references)):
            raise RuntimeError('回零跟踪偏差超过10°，已停止推进参考；请检查机器人状态')
        # Cached positions alone cannot accumulate a successful stability window:
        # every verification requires a new feedback sequence from every axis.
        if (clock()-last_check >= 0.1 and all(a>b for a,b in zip(sequences,checked_sequences))
                and not hold and not sender.blocked):
            last_check = clock()
            checked_sequences = sequences
            if elapsed >= duration and len(endpoint_sent) == len(axes):
                now = clock()
                if settle_start is None:
                    settle_start = now
                    progress_reference = [abs(q) for q in actual]
                    progress_times = [now]*len(actual)
                for i,q in enumerate(actual):
                    if abs(q)+math.radians(0.1) < progress_reference[i]:
                        progress_reference[i],progress_times[i] = abs(q),now
                close = all(abs(q) <= math.radians(1) for q in actual)
                stable = previous is not None and all(abs(q-p) <= math.radians(0.1)
                                                     for q,p in zip(actual,previous))
                in_band_since = (in_band_since if in_band_since is not None else now) if close else None
                stable_since = (stable_since if stable_since is not None else now) if close and stable else None
                if stable_since is not None and now-stable_since >= 0.5:
                    if status_callback is not None:
                        feedback.publish_status(status_callback, force=True)
                    metrics = dict(target_recoveries=sender.recoveries,
                        max_target_gap_ms=1000*max(sender.max_gap.values(),default=0.0),
                        buses=[dict(label=b['label'],queries=b['queries'],
                                    received=b['received'],rejected=b['rejected'])
                               for b in feedback.buses])
                    log(f'回零通信统计：目标最大间隔{metrics["max_target_gap_ms"]:.2f} ms，'
                        f'目标拥塞恢复{sender.recoveries}次；到位反馈已逐轴更新核验。')
                    return dict(axes=len(axes),max_error_deg=max(abs(math.degrees(q))
                        for q in actual),communication=metrics)
                deviations = [f'{label}={math.degrees(q):+.2f}°' for label,q in zip(labels,actual)
                              if abs(q)>math.radians(1)]
                moving = [f'{label} Δ={math.degrees(q-p):+.2f}°'
                          for label,q,p in zip(labels,actual,previous or actual)
                          if abs(q-p)>math.radians(0.1)]
                detail = '；'.join(filter(None,[
                    '距零超限：'+'、'.join(deviations) if deviations else '',
                    '位置尚未稳定：'+'、'.join(moving) if moving else '']))
                if now-last_log >= 1:
                    log(f'到位等待{now-settle_start:.1f}秒；'+(detail or '各轴已进入1°范围，正在确认持续稳定'))
                    last_log = now
                waiting = now-settle_start
                stalled = [labels[i] for i,q in enumerate(actual) if abs(q)>math.radians(1)
                           and now-progress_times[i]>=settle_timeout]
                unstable = close and now-in_band_since>=settle_timeout
                if waiting>settle_timeout and (stalled or unstable or waiting>hard_limit):
                    raise RuntimeError('回零到位校验超时，未达到各轴1°以内且稳定的要求；'+
                        (detail or '连续稳定时间不足0.5秒')+'；未自动提高增益或限流。')
                if waiting>settle_timeout and not extended:
                    log('基础等待已到，各未到位轴仍在持续收敛，自动继续完成回零。')
                    extended = True
                previous = actual
        sleep(0.0005)
