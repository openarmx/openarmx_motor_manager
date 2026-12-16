"""GUI home trajectory in joint coordinates; no mechanical zero writes."""
import math
import time


HOME_SPEED_DEG_S = 10.0
HOME_ACCEL_DEG_S2 = 5.0


def home_duration(positions, speed_deg_s=HOME_SPEED_DEG_S, accel_deg_s2=HOME_ACCEL_DEG_S2):
    if not math.isfinite(speed_deg_s) or speed_deg_s <= 0:
        raise ValueError('回零参考速度必须为正数')
    if not math.isfinite(accel_deg_s2) or accel_deg_s2 <= 0:
        raise ValueError('回零参考加速度必须为正数')
    positions = list(positions)
    if any(not math.isfinite(q) for q in positions):
        raise ValueError('回零起点无效')
    distance = max((abs(q) for q in positions), default=0.0)
    return max(2.0, 1.875 * distance / math.radians(speed_deg_s),
               math.sqrt((10 / math.sqrt(3)) * distance / math.radians(accel_deg_s2)))


def home_reference(start, elapsed, duration):
    u = min(1.0, max(0.0, elapsed / duration))
    blend = 10*u**3 - 15*u**4 + 6*u**5
    derivative = (30*u**2 - 60*u**3 + 30*u**4) / duration
    return start * (1-blend), -start * derivative



from openarmx_manager.homing.home_motion import run_scheduled_home as slow_home
