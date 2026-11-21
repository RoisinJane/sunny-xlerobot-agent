"""Deterministic local task primitives. No ROS, device access or simulated robot."""

from bisect import bisect_right
import math

from .control import finite
from .model import JOINTS, SafetyError


def vector(values, length, label):
    if not isinstance(values, (list, tuple)) or len(values) != length:
        raise SafetyError(f"{label} requires {length} numbers")
    return tuple(finite(value, label) for value in values)


class JointPath:
    """Validate the whole locally taught path before sending the first target."""

    def __init__(self, start, names, points, times, limits):
        if (not names or len(set(names)) != len(names) or set(names) - set(JOINTS)
                or not points or len(points) != len(times) or len(points) > 100):
            raise SafetyError("Invalid taught path names/points/times")
        self.names = tuple(names)
        self.points = [tuple(finite(start[n], n) for n in names)]
        if any(not limits.bounds(n)[0] <= v <= limits.bounds(n)[1]
               for n, v in zip(names, self.points[0])):
            raise SafetyError('Trajectory start outside local bounds')
        self.times = [0.]
        for point, end in zip(points, times):
            target = vector(point, len(names), "taught position")
            end = finite(end, "time_from_start")
            dt = end - self.times[-1]
            if dt < .05 or end > 120.:
                raise SafetyError("Path times must increase by >=0.05 s and end within 120 s")
            for n, old, new in zip(names, self.points[-1], target):
                low, high = limits.bounds(n)
                if not low <= new <= high:
                    raise SafetyError(f"Taught target outside local bounds: {n}")
                if 1.875 * abs(new - old) / dt > limits.max_joint_speed:
                    raise SafetyError(f"Taught segment exceeds local joint speed: {n}")
            if any(5.774 * abs(new-old) / dt**2 > 10. for old, new in zip(self.points[-1], target)):
                raise SafetyError('Taught segment exceeds 10 normalized units/s^2 acceleration')
            self.points.append(target)
            self.times.append(end)
        self.duration = self.times[-1]
        self.goal = dict(zip(self.names, self.points[-1]))

    def sample(self, elapsed):
        elapsed = max(0., min(float(elapsed), self.duration))
        segment = min(bisect_right(self.times, elapsed), len(self.times) - 1)
        begin, end = self.times[segment - 1], self.times[segment]
        ratio = (elapsed - begin) / (end - begin)
        ratio = 10*ratio**3 - 15*ratio**4 + 6*ratio**5
        return dict(zip(self.names, (
            a + (b - a) * ratio for a, b in zip(self.points[segment - 1], self.points[segment]))))


class PlanarOdometry:
    """Integrate measured body velocity on SE(2); a feedback gap invalidates pose.

    The origin is the first valid sample, NOT a map pose. Wheel slip is unobserved.
    Restart/relocalize after a gap; never integrate the last velocity through it.
    """

    def __init__(self, max_gap=.25):
        self.max_gap = max_gap
        self.x = self.y = self.yaw = 0.
        self.last_time = None
        self.last_velocity = None
        self.lost = False

    def update(self, stamp, velocity):
        stamp = finite(stamp, "odometry time")
        velocity = vector(velocity, 3, "body velocity")
        if self.lost:
            return False
        if self.last_time is None:
            self.last_time, self.last_velocity = stamp, velocity
            return True
        dt = stamp - self.last_time
        if not 0 < dt <= self.max_gap:
            self.lost = True
            return False
        vx, vy, w = ((a + b) / 2 for a, b in zip(self.last_velocity, velocity))
        angle = w * dt
        if abs(w) < 1e-8:
            dx, dy = vx * dt, vy * dt
        else:
            a, b = math.sin(angle) / w, (1 - math.cos(angle)) / w
            dx, dy = a * vx - b * vy, b * vx + a * vy
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += c * dx - s * dy
        self.y += s * dx + c * dy
        self.yaw = math.atan2(math.sin(self.yaw + angle), math.cos(self.yaw + angle))
        self.last_time, self.last_velocity = stamp, velocity
        return True


def near_pose(actual, expected, tolerance):
    return bool(expected) and all(n in actual and abs(actual[n] - target) <= tolerance
                                  for n, target in expected.items())


def validate_pose(pose, limits, *, complete=False):
    if not isinstance(pose, dict) or not pose or set(pose) - set(JOINTS):
        raise SafetyError("Pose must use known motor names")
    if complete and set(pose) != set(JOINTS):
        raise SafetyError("A complete 14-motor pose is required")
    for name, value in pose.items():
        low, high = limits.bounds(name)
        if not low <= finite(value, name) <= high:
            raise SafetyError(f"Pose outside local limits: {name}")
