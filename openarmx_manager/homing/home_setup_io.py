"""Keep stationary CSP targets alive during exclusive setup transactions.

The synchronous SDK caller remains the sole receiver. This proxy only slices
its receive waits to service target TX on both buses; it never reads in the
background. Every send still passes through the original interlocked bus.
"""
import time


class SetupBus:
    def __init__(self, session, original):
        self.session, self.original = session, original
        self.last_tx = -float('inf')

    def send(self, message, timeout=None):
        remaining = 0.0005 - (self.session.clock()-self.last_tx)
        if remaining > 0:
            self.session.raw_sleep(remaining)
        result = self.original.send(message, timeout=0.0)
        self.last_tx = self.session.clock()
        return result

    def recv(self, timeout=None):
        if timeout == 0:
            return self.original.recv(timeout=0.0)
        deadline = None if timeout is None else self.session.clock()+timeout
        while True:
            self.session.pump()
            remaining = 0.005 if deadline is None else deadline-self.session.clock()
            if 0 >= remaining:
                return None
            frame = self.original.recv(timeout=min(0.005, remaining))
            if frame is not None:
                return frame

    def __getattr__(self, name):
        return getattr(self.original, name)


class HomeSetupIO:
    def __init__(self, robot, *, clock=time.monotonic, sleep=time.sleep):
        self.robot, self.clock, self.raw_sleep = robot, clock, sleep
        self.callback = None
        self.pumping = False
        self.bindings = []

    def __enter__(self):
        for arm in (self.robot.right_arm, self.robot.left_arm):
            original = arm.bus
            wrapper = SetupBus(self, original)
            self.bindings.append((arm, original, wrapper))
            arm.bus = wrapper
        return self

    def pump(self):
        if self.callback is None or self.pumping:
            return
        self.pumping = True
        try:
            self.callback()
        finally:
            self.pumping = False

    def sleep(self, duration):
        deadline = self.clock()+duration
        while deadline > self.clock():
            self.pump()
            remaining = deadline-self.clock()
            if remaining > 0:
                self.raw_sleep(min(0.005, remaining))

    def stop_pumping(self):
        self.callback = None

    def restore(self):
        self.stop_pumping()
        for arm, original, wrapper in self.bindings:
            if arm.bus is wrapper:
                arm.bus = original

    def wrap_motion(self, trajectory):
        def run(*args, **kwargs):
            # The motion phase owns RX itself and must not inherit setup TX.
            self.restore()
            return trajectory(*args, **kwargs)
        return run

    def __exit__(self, *_exc):
        self.restore()
