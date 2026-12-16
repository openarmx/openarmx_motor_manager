"""Bounded observation records. No ROS publishers or parameter writes. SI units."""
from collections import defaultdict, deque
import math
import time


def finite(value):
    try:
        return float(value) if math.isfinite(float(value)) else None
    except (ValueError, TypeError):
        return None


def joint_names(side):
    return ['openarmx_' + side + '_joint' + str(i) for i in range(1, 8)]


def named_state(names, positions, velocities):
    indices = {name: i for i, name in enumerate(names)}
    def mapped(values, side):
        return [finite(values[indices[n]]) if n in indices and indices[n] < len(values) else None
                for n in joint_names(side)]
    return {side: dict(q=mapped(positions, side), dq=mapped(velocities, side))
            for side in ('left', 'right')}


def decode_state(data):
    if len(data) not in (72, 96) or data[0] != 1:
        return dict(error='未知 FPC 状态版本或长度：' + str(len(data)))
    if any(finite(x) is None for x in data):
        return dict(error='FPC 状态包含非有限数值')
    return dict(mode={0: 'MIT', 1: 'CSP', 2: 'Speed'}.get(data[1], '未知'),
        active=bool(data[2]), input={0: '无', 1: 'q-only/速度数组', 2: 'Q/DQ/DDQ', 3: 'MIT full'}.get(data[3], '未知'),
        sequence=data[4], command_age=data[5], rejected=data[6], scale=data[7],
        q=data[8:15], dq=data[15:22], ddq=data[22:29], tau_raw=data[29:36],
        measured_q=data[36:43], kp=data[43:50], kd=data[50:57], dt=data[58],
        tau=data[64:71], outgoing_dq=data[72:79] if len(data) == 96 else [None]*7,
        ff_limit=bool(data[94]) if len(data) == 96 else None,
        ff_slew=bool(data[95]) if len(data) == 96 else None)


def decode_ik(data):
    if len(data) != 21 or data[0] != 1 or any(finite(x) is None for x in data):
        return dict(error='未知或无效 IK diagnostics 格式')
    keys = ('version', 'rate', 'dt', 'solve_ms', 'feedback_age', 'rejected', 'relative',
            'left_engaged', 'right_engaged', 'left_position_error', 'right_position_error',
            'left_rotation_error', 'right_rotation_error', 'iterations', 'shape_flags',
            'limit_events', 'bound_events', 'cartesian_flags', 'policy',
            'left_above_gate', 'right_above_gate')
    return dict(zip(keys, data))


def decode_qp(data):
    """Decode the QP backend diagnostics layout without changing the DLS layout."""
    if len(data) != 34 or data[0] != 1 or any(finite(x) is None for x in data):
        return dict(error='未知或无效 QP IK diagnostics 格式')
    keys = ('version', 'rate', 'left_solve_ms', 'right_solve_ms',
            'left_status', 'right_status', 'left_fallback_cycles',
            'right_fallback_cycles', 'left_iterations', 'right_iterations',
            'left_qdot_norm', 'right_qdot_norm', 'left_pose_fresh',
            'right_pose_fresh', 'left_session', 'right_session',
            'control_dt', 'left_input_dt', 'right_input_dt',
            'left_input_sample_age', 'right_input_sample_age',
            'left_residual', 'right_residual', 'left_raw_cartesian_norm',
            'right_raw_cartesian_norm', 'left_cartesian_norm',
            'right_cartesian_norm', 'output_shaping_enable',
            'velocity_limit_enable', 'acceleration_limit_enable',
            'jerk_limit_enable', 'nonconverged_policy',
            'shaping_limit_events', 'shaping_bound_events')
    return dict(zip(keys, data))


def decode_fd(data):
    """Decode FD gate and KDL diagnostics."""
    if len(data) != 19 or data[0] != 1 or any(finite(x) is None for x in data):
        return dict(error='未知或无效 FD IK diagnostics 格式')
    keys = ('version', 'rate', 'model_ready',
            'left_fresh_pose', 'left_fresh_grip', 'left_fresh_joint_state',
            'left_active', 'left_solver_status', 'left_acceleration_finite',
            'right_fresh_pose', 'right_fresh_grip', 'right_fresh_joint_state',
            'right_active', 'right_solver_status', 'right_acceleration_finite',
            'rejected_inputs', 'control_dt', 'left_grip', 'right_grip')
    return dict(zip(keys, data))


def decode_trace(data):
    if len(data) != 117 or data[0] != 1 or any(finite(x) is None for x in data):
        return dict(error='未知或无效 reference_trace 格式；未按旧布局解析')
    result = dict(sequence=data[1], stamp=data[2], fast=bool(data[3]),
                  left_active=bool(data[5]), right_active=bool(data[6]),
                  step_enabled=bool(data[115]), dt=data[116])
    for offset, key in ((10, 'measured_q'), (38, 'raw_q'), (52, 'shaped_q'), (66, 'dq'), (80, 'ddq')):
        for side, start in (('left', offset), ('right', offset+7)):
            result.setdefault(side, {})[key] = data[start:start+7]
    return result


class Monitor:
    def __init__(self, horizon=30., max_samples=8000):
        self.horizon, self.max_samples = horizon, max_samples
        self.clear()

    def clear(self):
        self.records = defaultdict(lambda: deque(maxlen=self.max_samples))
        self.dropped = 0

    def ingest(self, batch):
        for event in batch:
            if event.get('reset'):
                self.clear()
                continue
            if 'dropped' in event:
                self.dropped += event['dropped']
                continue
            key, at, value = event['key'], event['at'], event['value']
            entries = self.records[key]
            entries.append(dict(at=at, value=value))
            while entries and at - entries[0]['at'] > self.horizon:
                entries.popleft()

    def latest(self, key, now=None, max_age=1.):
        now = time.monotonic() if now is None else now
        entries = self.records.get(key, ())
        if not entries:
            return None
        event = entries[-1]
        if now - event['at'] > max_age or 'error' in event['value']:
            return None
        return event['value']

    def stats(self, key, now=None, window=3.):
        now = time.monotonic() if now is None else now
        entries = self.records.get(key, ())
        if not entries:
            return dict(age=None, hz=0.)
        count = 0
        newest_at = oldest_at = entries[-1]['at']
        for e in reversed(entries):
            if now - e['at'] > window:
                break
            oldest_at = e['at']
            count += 1
        return dict(age=now - entries[-1]['at'],
                    hz=(count - 1) / (newest_at - oldest_at)
                    if count > 1 and newest_at > oldest_at else 0.)

    def snapshot(self, now=None):
        now = time.monotonic() if now is None else now
        return dict(schema=1, host_monotonic=now, horizon_s=self.horizon, dropped=self.dropped,
                    clock='at is observer host monotonic arrival; streams are not synchronized',
                    records={key: [e for e in entries if now-e['at'] <= self.horizon]
                             for key, entries in self.records.items()})
