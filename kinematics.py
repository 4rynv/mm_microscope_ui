"""Horn angles for a place of the stage, the same as delta.c and smooth.h in the firmware. mm and degrees."""
import math

ROD = 70.45 + 2 * 0.66  # ball centre to ball centre
ARM, RAISE = 15.0, 0.30
REACH = 72.54 - RAISE
_r = REACH - RAISE
ZERO = (math.sqrt(_r * _r - 3 * (_r * _r - ROD * ROD)) - _r) / 3


def horns(stage):
    """The three horn angles, or None when the place cannot be reached."""
    arm, raised, found = math.hypot(ARM, RAISE), math.atan2(RAISE, ARM), []
    for i in range(3):
        x, y, z = stage[i] + ZERO + REACH, stage[(i + 1) % 3] + ZERO + ARM, stage[(i + 2) % 3] + ZERO
        far = math.hypot(x, y)
        cosine = (far * far + arm * arm + z * z - ROD * ROD) / (2 * arm * far)
        if not abs(cosine) <= 1:
            return None
        found.append(math.degrees(math.atan2(x, y) - math.acos(cosine) - raised))
    return found


def tilt(stage, horn):
    """The rod that leans most against its ball plate."""
    straightest = 1.0
    for i in range(3):
        a = math.radians(horn[i])
        s, c = math.sin(a), math.cos(a)
        d = (stage[i] + ZERO + REACH - ARM * s - RAISE * c, stage[(i + 1) % 3] + ZERO + ARM - ARM * c + RAISE * s, stage[(i + 2) % 3] + ZERO)
        length = math.hypot(*d)
        straightest = min(straightest, (d[0] * c - d[1] * s) / length, d[0] / length)
    return math.degrees(math.acos(straightest))


def smooth_step(at, velocity, target, speed, accel, dt):
    left = target - at
    if abs(left) < 1e-5 and abs(velocity) <= accel * dt:
        return target, 0.0
    a = accel * dt / 2
    want = math.copysign(min(speed, math.sqrt(a * a + 2 * accel * abs(left)) - a), left)
    velocity += max(-accel * dt, min(accel * dt, want - velocity))
    if abs(velocity * dt) >= abs(left) and velocity * left > 0:
        return target, 0.0
    return at + velocity * dt, velocity
