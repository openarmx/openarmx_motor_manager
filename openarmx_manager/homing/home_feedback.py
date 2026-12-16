"""Nonblocking per-bus status scheduler for the exclusive homing motion phase.

Parameter transactions must finish before this collector starts. Target
encoding and feedback decoding stay in the SDK. No second receiver is started.
"""
import math
import time
from openarmx_arm_driver import (
    decode_fresh_status_frame,
    send_readonly_status_request,
)
from openarmx_manager.homing.home_transport import is_backpressure


def read_fresh_status(arm, joint, *, timeout=0.05, clock=time.monotonic,
                      wall_clock=time.time, attempts=3, retry_delay=0.01,
                      sleep=time.sleep, on_retry=None):
    """Exclusive setup/stop read, rejecting feedback queued before this request."""
    if not isinstance(attempts, int) or attempts < 1:
        raise ValueError('状态查询重试次数必须是正整数')
    if not math.isfinite(timeout) or timeout <= 0:
        raise ValueError('状态查询等待时间必须大于0')
    if not math.isfinite(retry_delay) or retry_delay < 0:
        raise ValueError('状态查询重试间隔不能为负数')

    for attempt in range(1, attempts + 1):
        requested = wall_clock()
        deadline = clock() + timeout
        send_readonly_status_request(arm.bus, joint, timeout=0.0)
        while clock() < deadline:
            frame = arm.bus.recv(timeout=min(0.005, max(0.0, deadline - clock())))
            if frame is None:
                continue
            if frame.is_error_frame:
                raise RuntimeError(f'J{joint} CAN错误帧')
            if not (math.isfinite(frame.timestamp)
                    and requested <= frame.timestamp <= wall_clock() + 0.01):
                continue
            decoded = decode_fresh_status_frame(frame, valid_joints=(joint,))
            if decoded is None:
                continue
            _rx_joint, status = decoded
            if not status or not math.isfinite(status.get('angle', float('nan'))):
                raise RuntimeError(f'J{joint}反馈解码无效')
            direction = arm.direction_multipliers.get(joint, 1.0)
            for name in ('angle', 'velocity', 'torque'):
                if name in status:
                    status[name] *= direction
            status['feedback_timestamp'] = float(frame.timestamp)
            return status
        if attempt < attempts:
            if on_retry is not None:
                on_retry(attempt, timeout, retry_delay)
            if retry_delay:
                sleep(retry_delay)
    raise TimeoutError(
        f'J{joint}没有请求后的新鲜状态反馈（已请求{attempts}次，'
        f'每次等待{timeout * 1000:g} ms）')


class HomeFeedback:
    QUERY_PERIOD = 0.1
    SOFT_AGE = 0.12
    HARD_AGE = 0.15
    RX_LIMIT = 32

    def __init__(self, robot, *, clock=time.monotonic, wall_clock=time.time,
                 running=lambda: True, log=lambda text: None):
        self.clock, self.wall_clock = clock, wall_clock
        self.running, self.log = running, log
        self.started, self.wall_started = clock(), wall_clock()
        self.buses, self.axes, self.cache = [], [], {}
        self._last_status_publish = -float('inf')
        self._published_sequences = {}
        self.recovered = False
        seen = set()
        for side, arm in enumerate((robot.right_arm, robot.left_arm)):
            joints = list(arm.motor_ids)
            if not joints:
                continue
            if len(set(joints)) != len(joints) or any(not 1 <= j <= 8 for j in joints):
                raise ValueError('回零电机列表必须是互不重复的J1–J8')
            if id(arm.bus) in seen:
                raise ValueError('左右臂不能共享同一个CAN接收对象')
            seen.add(id(arm.bus))
            label = '右臂' if side == 0 else '左臂'
            self.buses.append(dict(arm=arm, joints=joints, label=label, side=side,
                cursor=0, next_query=self.started, retry_at=self.started,
                blocked_since=None, queries=0, received=0, rejected=0))
            self.axes.extend((arm, j, f'{label}J{j}') for j in joints)
        if not self.axes:
            raise ValueError('没有可调度的回零电机')

    def _receive(self, state):
        arm = state['arm']
        began = self.clock()
        for _ in range(self.RX_LIMIT):
            if self.clock() - began >= 0.0005:
                break
            frame = arm.bus.recv(timeout=0.0)
            if frame is None:
                break
            if frame.is_error_frame:
                raise RuntimeError(f'{state["label"]} CAN错误帧，停止回零')
            decoded = decode_fresh_status_frame(frame, valid_joints=state['joints'])
            if decoded is None:
                state['rejected'] += 1
                continue
            joint, status = decoded
            stamp = float(frame.timestamp)
            age = self.wall_clock() - stamp
            key = (id(arm), joint)
            previous = self.cache.get(key)
            if (not math.isfinite(stamp) or stamp <= self.wall_started
                    or age > self.HARD_AGE or age < -0.01
                    or previous is not None and stamp <= previous['timestamp']):
                state['rejected'] += 1
                continue
            if not status or not math.isfinite(status.get('angle', float('nan'))):
                raise RuntimeError(f'{state["label"]}J{joint}反馈解码无效')
            if status.get('fault_code', 0):
                raise RuntimeError(f'{state["label"]}J{joint}回零反馈故障：{status["fault_code"]}')
            if 'Motor模式' not in status.get('mode_status', ''):
                raise RuntimeError(f'{state["label"]}J{joint}不在运行态，停止回零')
            direction = arm.direction_multipliers.get(joint, 1.0)
            for name in ('angle', 'velocity', 'torque'):
                if name in status:
                    status[name] *= direction
            self.cache[key] = dict(status=status, timestamp=stamp,
                received=self.clock() - max(0.0, age),
                sequence=1 if previous is None else previous['sequence'] + 1)
            state['received'] += 1

    def service(self, *, allow_query=lambda arm: True, query_sent=lambda arm: None):
        if not self.running():
            raise RuntimeError('回零任务已取消')
        for state in self.buses:
            self._receive(state)
        for state in self.buses:
            now = self.clock()
            if (now < state['next_query'] or now < state['retry_at']
                    or not allow_query(state['arm'])):
                continue
            joint = state['joints'][state['cursor']]
            try:
                send_readonly_status_request(state['arm'].bus, joint, timeout=0.0)
            except Exception as exc:
                if not is_backpressure(exc):
                    raise
                if state['blocked_since'] is None:
                    state['blocked_since'] = now
                    self.log(f'{state["label"]}状态查询队列暂满，错峰退避，继续接收两臂反馈。')
                if now - state['blocked_since'] >= 0.06:
                    raise RuntimeError(f'{state["label"]}状态查询持续拥塞，停止回零') from exc
                state['retry_at'] = now + 0.005
                continue
            if state['blocked_since'] is not None:
                self.recovered = True
                state['blocked_since'] = None
            state['queries'] += 1
            query_sent(state['arm'])
            state['cursor'] = (state['cursor'] + 1) % len(state['joints'])
            slot = self.QUERY_PERIOD / len(state['joints'])
            state['next_query'] += slot
            if state['next_query'] <= now:
                state['next_query'] = now + slot

    def positions(self):
        now = self.clock()
        result = []
        for arm, joint, label in self.axes:
            sample = self.cache.get((id(arm), joint))
            age = now - (self.started if sample is None else sample['received'])
            if age > self.HARD_AGE:
                raise RuntimeError(f'{label}反馈超时（{age * 1000:.1f} ms），停止回零')
            result.append(None if sample is None else sample['status']['angle'])
        return result

    @property
    def hold(self):
        now = self.clock()
        return (any(state['blocked_since'] is not None for state in self.buses)
            or any((sample := self.cache.get((id(arm), joint))) is None
                   or now - sample['received'] > self.SOFT_AGE
                   for arm, joint, _label in self.axes))

    def sequences(self):
        return tuple(self.cache.get((id(arm), j), {}).get('sequence', 0)
                     for arm, j, _label in self.axes)

    def publish_status(self, callback, *, force=False):
        now = self.clock()
        if not force and now - self._last_status_publish < 0.1:
            return
        self._last_status_publish = now
        for state in self.buses:
            arm, side = state['arm'], state['side']
            for joint in arm.motor_ids:
                key = (id(arm), joint)
                sample = self.cache.get(key)
                if (sample is None or now - sample['received'] > self.SOFT_AGE
                        or not force and sample['sequence'] == self._published_sequences.get(key)):
                    continue
                status = dict(sample['status'])
                status.update(available=True, feedback_timestamp=sample['timestamp'])
                callback(side, joint, status)
                self._published_sequences[key] = sample['sequence']
