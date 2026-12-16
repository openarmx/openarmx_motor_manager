"""Paced homing targets and short, bounded SocketCAN backpressure recovery."""
import errno
import time


def is_backpressure(exc):
    """Recognize only queue pressure, including older drivers' wrapped errors."""
    seen = set()
    while exc is not None and id(exc) not in seen:
        seen.add(id(exc))
        if getattr(exc, 'errno', None) in (errno.ENOBUFS, errno.EAGAIN):
            return True
        message = str(exc).lower()
        if any(text in message for text in ('error code 105', 'error code 11',
               'enobufs', 'no buffer space', 'transmit buffer full',
               '没有可用的缓冲区空间')):
            return True
        exc = exc.__cause__ or exc.__context__
    return False


def retry_backpressure(operation, *, running=lambda: True, log=lambda text: None,
                       clock=time.monotonic, sleep=time.sleep, budget=0.06):
    """Retry the SAME unsent command; never reset CAN or enable a motor here."""
    started = clock()
    retry = 0
    while True:
        if not running():
            raise RuntimeError('回零任务已取消')
        try:
            value = operation()
            if retry:
                log(f'CAN短暂拥塞已恢复（{retry}次重试）；继续校验反馈。')
            return value, bool(retry)
        except Exception as exc:
            if not is_backpressure(exc):
                raise
            remaining = budget - (clock() - started)
            if remaining <= 0:
                raise RuntimeError('CAN发送持续拥塞，自动恢复超时；停止推进回零目标。') from exc
            if not retry:
                log('CAN发送队列暂满，冻结当前目标并自动退避重试。')
            sleep(min(0.005, remaining))
            retry += 1


class HomeTargets:
    """At most one target per axis per 20 ms, including during feedback scans.

    A small gap also spreads each eight-frame bus burst over time. Missed
    deadlines are skipped, never replayed. No receive frames are discarded.
    """
    def __init__(self, *, running=lambda: True, log=lambda text: None,
                 clock=time.monotonic, sleep=time.sleep):
        self.running, self.log, self.clock, self.sleep = running, log, clock, sleep
        self.last_sent = {}
        self.recovered = False

    def send(self, arm, joint, operation):
        if not self.running():
            raise RuntimeError('回零任务已取消')
        key = (id(arm), joint)
        if self.clock() - self.last_sent.get(key, -float('inf')) < 0.02 - 1e-9:
            return
        state, recovered = retry_backpressure(operation, running=self.running,
            log=self.log, clock=self.clock, sleep=self.sleep)
        if state != 0:
            raise RuntimeError(f'J{joint} 回零指令发送失败：{state}')
        self.last_sent[key] = self.clock()
        self.recovered |= recovered
        self.sleep(0.0005)


class ScheduledHomeTargets:
    """Cooperative target TX: one timing owner per bus, without blocking retries.

    Call send() repeatedly from the motion event loop, in round-robin axis
    order. A failed target remains due; the caller freezes reference progress
    while waiting. Queries share the bus pacing through query_allowed/sent.
    """
    PERIOD = 0.02
    FRAME_GAP = 0.0005
    BACKOFF = 0.005
    RECOVERY_LIMIT = 0.06

    def __init__(self, axes, *, running=lambda: True, log=lambda text: None,
                 clock=time.monotonic):
        self.axes = list(axes)
        self.running, self.log, self.clock = running, log, clock
        self.started = clock()
        self.last_sent = {}
        self.last_bus_tx = {}
        self.blocked = {}
        self.retry_at = {}
        self.recovered = False
        self.recoveries = 0
        self.sent_count = {}
        self.max_gap = {}

    def _bus_key(self, arm):
        return id(arm.bus)

    def send(self, arm, joint, operation):
        if not self.running():
            raise RuntimeError('回零任务已取消')
        now = self.clock()
        key, bus = (id(arm), joint), self._bus_key(arm)
        if bus in self.blocked and now-self.blocked[bus] >= self.RECOVERY_LIMIT:
            raise RuntimeError(f'J{joint}所在CAN发送持续拥塞，自动恢复超时')
        if (now-self.last_sent.get(key, -float('inf')) < self.PERIOD-1e-9
                or now-self.last_bus_tx.get(bus, -float('inf')) < self.FRAME_GAP-1e-9
                or now < self.retry_at.get(bus, -float('inf'))):
            return False
        try:
            state = operation()
        except Exception as exc:
            if not is_backpressure(exc):
                raise
            if bus not in self.blocked:
                self.blocked[bus] = now
                self.log(f'J{joint}所在CAN队列暂满，保持参考并错峰重试，继续服务另一条总线。')
            self.retry_at[bus] = self.clock()+self.BACKOFF
            return False
        if state != 0:
            raise RuntimeError(f'J{joint}回零指令发送失败：{state}')
        finished = self.clock()
        previous = self.last_sent.get(key)
        if previous is not None:
            self.max_gap[key] = max(self.max_gap.get(key, 0.0), finished-previous)
        self.last_sent[key] = finished
        self.last_bus_tx[bus] = finished
        self.sent_count[key] = self.sent_count.get(key, 0)+1
        if bus in self.blocked:
            del self.blocked[bus]
            self.recovered = True
            self.recoveries += 1
            self.log('CAN目标发送已恢复，等待各轴新反馈后继续推进参考。')
        return True

    def query_allowed(self, arm):
        now, bus = self.clock(), self._bus_key(arm)
        if (bus in self.blocked or
                now-self.last_bus_tx.get(bus, -float('inf')) < self.FRAME_GAP-1e-9):
            return False
        # Motor references take priority over optional status requests.
        return not any(a is arm and now-self.last_sent.get((id(a), j),
                       -float('inf')) >= self.PERIOD-1e-9 for a, j in self.axes)

    def query_sent(self, arm):
        self.last_bus_tx[self._bus_key(arm)] = self.clock()

    def check_deadlines(self):
        now = self.clock()
        for arm, joint in self.axes:
            last = self.last_sent.get((id(arm), joint), self.started)
            if now-last > 0.12:
                raise RuntimeError(f'J{joint}目标下发间隔超过120 ms，停止推进回零')
