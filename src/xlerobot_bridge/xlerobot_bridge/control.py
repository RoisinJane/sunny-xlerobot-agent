"""Single-writer, monotonic, bounded control independent of ROS."""

from dataclasses import asdict, dataclass
from collections import deque
import math
import time
import uuid

from .model import Backend, JOINTS, LEFT, RIGHT, SafetyError

IO_ERRORS = (OSError, RuntimeError, ValueError)


def finite(value, label):
    if type(value) not in (float, int) or not math.isfinite(value):
        raise SafetyError(f"{label} must be a finite number")
    return float(value)


@dataclass(frozen=True)
class Limits:
    joint_min: float = -90.0
    joint_max: float = 90.0
    gripper_min: float = 0.0
    gripper_max: float = 100.0
    max_joint_delta: float = 5.0
    max_joint_speed: float = 5.0
    joint_tolerance: float = 1.0
    tracking_error: float = 10.0
    max_linear_speed: float = 0.03
    max_yaw_speed: float = 0.10
    max_base_duration: float = 1.0
    max_joint_duration: float = 5.0
    loop_timeout: float = 0.25
    idle_timeout: float = 30.0
    allow_base: bool = False

    def __post_init__(self):
        for name, value in asdict(self).items():
            if name != "allow_base":
                finite(value, name)
        if type(self.allow_base) is not bool:
            raise SafetyError("allow_base must be boolean")
        if not (-100 <= self.joint_min < self.joint_max <= 100):
            raise SafetyError("Joint bounds must be within normalized [-100,100]")
        if not (0 <= self.gripper_min < self.gripper_max <= 100):
            raise SafetyError("Gripper bounds must be within normalized [0,100]")
        # Hard ceilings prevent a configuration typo from removing the guardrails.
        ceilings = {
            "max_joint_delta": 10, "max_joint_speed": 10,
            "joint_tolerance": 2, "tracking_error": 15,
            "max_linear_speed": .05, "max_yaw_speed": .2,
            "max_base_duration": 2, "max_joint_duration": 10,
            "loop_timeout": .5, "idle_timeout": 60,
        }
        for name, ceiling in ceilings.items():
            if not 0 < getattr(self, name) <= ceiling:
                raise SafetyError(f"{name} must be positive and <= {ceiling}")
        if self.max_joint_duration < .2 or self.max_base_duration < .1:
            raise SafetyError("Configured command durations are too short")

    def bounds(self, name):
        if name.endswith("gripper"):
            return self.gripper_min, self.gripper_max
        return self.joint_min, self.joint_max


class Controller:
    def __init__(self, backend: Backend, limits: Limits, *, writable=False, clock=time.monotonic):
        self.backend = backend
        self.controlled_joints = tuple(getattr(backend, "controlled_joints", JOINTS))
        self.limits = limits
        self.writable = writable
        self.clock = clock
        self.mode = "disconnected"
        self.fault = ""
        self.observation = None
        self.observed_at = None
        self.session_id = ""
        self.active = None
        self.last_result = None
        self.used_ids = set()
        self.last_tick = self.clock()
        self.last_activity = self.last_tick
        self.anchor = {}
        self.last_target = {}
        self.feedback_error = ""
        self.last_stop = None
        self.stop_generation = 0
        self.instance_id = uuid.uuid4().hex
        self.single_motion_consumed = False
        self._base_samples = deque(maxlen=5)

    def _read(self, *, diagnostic=False):
        reader = getattr(self.backend, "read_diagnostics_observation", self.backend.read) if diagnostic else self.backend.read
        observation = reader()
        if set(observation.joints) != set(self.controlled_joints):
            raise SafetyError("Feedback must contain exactly all controlled position motors")
        for name, value in observation.joints.items():
            value = finite(value, name)
            low = 0 if name.endswith("gripper") else -100
            if (getattr(self.backend, "scope", "all") != "selective"
                    and not low <= value <= 100):
                raise SafetyError(f"Feedback outside normalized calibration: {name}")
        if len(observation.base_velocity) != 3:
            raise SafetyError("Incomplete base feedback")
        for value in observation.base_velocity:
            finite(value, "base feedback")
        self.observation = observation
        self.observed_at = self.clock()
        self._base_samples.append((self.observed_at, tuple(observation.base_velocity)))
        self.feedback_error = ""
        return observation

    def _filtered_base_velocity(self):
        # Single-joint commissioning: five recent samples avoid rejecting a
        # stationary, unpowered base on one quantized +/-0.01023 rad/s sample.
        if len(self._base_samples)<5 or self.clock()-self._base_samples[0][0]>.5:
            return None
        return tuple(sum(v[i] for _,v in self._base_samples)/5 for i in range(3))

    def prepare_right_hold(self):
        if self.mode != "enabled" or not self.writable or self.active is not None:
            raise SafetyError("Hold requires idle enabled session")
        try:
            began = self.clock()
            self._read()
            if any(abs(v) > .01 for v in self.observation.base_velocity):
                raise SafetyError("Base must be stationary")
            result = self.backend.prepare_right_hold()
            self._read()
            if self.clock() - began > self.limits.loop_timeout:
                raise SafetyError("Hold preparation exceeded deadline")
            self.anchor = dict(self.observation.joints)
            self.last_activity = self.last_tick = self.clock()
            return result
        except IO_ERRORS as exc:
            self.trip(str(exc))
            raise SafetyError(self.fault) from exc

    def connect(self):
        if self.mode != "disconnected":
            raise SafetyError("Already connected")
        try:
            self.backend.connect()
            self._read()
            self.mode = "disabled"
            self.last_tick = self.clock()
        except IO_ERRORS as exc:
            self.trip(str(exc))
            try:
                self.backend.close()
            except IO_ERRORS as cleanup:
                self.fault += f"; close failed: {cleanup}"
            raise SafetyError(self.fault) from exc

    def enable(self):
        if not self.writable or self.mode != "disabled":
            raise SafetyError("Enable requires writable local mode and disabled, nonfaulted state")
        try:
            began = self.clock()
            observation = self._read()
            if self.clock() - began > self.limits.loop_timeout:
                raise SafetyError("Enable feedback exceeded control deadline")
            for name, value in (observation.joints.items()
                                if getattr(self.backend, "scope", "all") != "selective" else ()):
                low, high = self.limits.bounds(name)
                if not low <= value <= high:
                    raise SafetyError(
                        f"{name} starts outside configured bounds; reposition manually")
            base = self._filtered_base_velocity() if (getattr(self.backend,'single_joint',None) or getattr(self.backend,'agent_control',False)) else observation.base_velocity
            if base is None or any(abs(value) > .01 for value in base):
                raise SafetyError("Base must be stationary before enable")
            self.backend.enable()
            if self.clock() - began > self.limits.loop_timeout:
                raise SafetyError("Enable read/write exceeded control deadline")
            self.anchor = dict(observation.joints)
            self.last_target = {}
            self.session_id = uuid.uuid4().hex
            self.mode = "enabled"
            self.active = None
            self.single_motion_consumed = False
            self.last_activity = self.last_tick = self.clock()
        except IO_ERRORS as exc:
            self.trip(str(exc))
            raise SafetyError(self.fault) from exc
        return self.session_id

    def _request(self, session_id, request_id):
        if self.mode != "enabled" or not session_id or session_id != self.session_id:
            raise SafetyError("Motion disabled or stale session_id; fetch status after enable")
        if self.active is not None:
            raise SafetyError("A command is active; wait for completion or stop")
        if not isinstance(request_id, str) or not 1 <= len(request_id) <= 80:
            raise SafetyError("request_id must be 1..80 characters")
        if not all(c.isascii() and (c.isalnum() or c in "_-") for c in request_id):
            raise SafetyError("request_id accepts ASCII letters, digits, underscore, hyphen")
        if request_id in self.used_ids or len(self.used_ids) >= 10000:
            raise SafetyError("Duplicate request_id or session process command limit reached")
        now = self.clock()
        if now - self.last_tick > self.limits.loop_timeout:
            self.trip("Control loop deadline exceeded")
            raise SafetyError(self.fault)
        if now - self.last_activity > self.limits.idle_timeout:
            self.stop("idle timeout")
            raise SafetyError("Enable expired due to idle timeout")
        try:
            observation = self._read()
            if self.clock() - self.last_tick > self.limits.loop_timeout:
                raise SafetyError("Request feedback exceeded control deadline")
            if self.clock() - self.last_activity > self.limits.idle_timeout:
                self.stop("idle timeout")
                raise SafetyError("Enable expired during request feedback")
            return observation
        except IO_ERRORS as exc:
            self.trip(str(exc))
            raise SafetyError(self.fault) from exc

    def move_joints(self, session_id, request_id, names, positions, duration):
        if getattr(self.backend, 'single_joint', None) and self.single_motion_consumed:
            raise SafetyError('Single motion budget consumed; stop required')
        if not self.controlled_joints:
            raise SafetyError("Joint commands unavailable in base-only mode")
        observation = self._request(session_id, request_id)
        duration = finite(duration, "duration_sec")
        if not .2 <= duration <= self.limits.max_joint_duration:
            raise SafetyError("Joint duration outside configured bounds")
        if (not isinstance(names, (list, tuple)) or not isinstance(positions, (list, tuple))
                or not names or any(not isinstance(name, str) for name in names)
                or len(names) != len(positions) or len(set(names)) != len(names)):
            raise SafetyError("Provide equally sized nonempty names/positions without duplicates")
        goals = {}
        for name, value in zip(names, positions):
            if name not in JOINTS:
                raise SafetyError(f"Unknown joint: {name}")
            value = finite(value, name)
            low, high = self.limits.bounds(name)
            if not low <= value <= high:
                raise SafetyError(f"Target outside configured normalized limits: {name}")
            delta = abs(value - observation.joints[name])
            if (delta > self.limits.max_joint_delta
                    or abs(value - self.anchor[name]) > self.limits.max_joint_delta):
                raise SafetyError(f"{name}: target exceeds per-command or enable-session envelope")
            if delta / duration > self.limits.max_joint_speed:
                raise SafetyError(f"{name}: requested speed exceeds configured limit")
            goals[name] = value
        if getattr(self.backend, "scope", "all") == "selective":
            self.backend.check_joint_targets(goals)
        self._accept(request_id, "joints", duration, goals=goals,
                     start={name: (min(100., max(0. if name.endswith("gripper") else -100., observation.joints[name]))
                                  if getattr(self.backend, "feedback_tolerance_counts", 0) else
                                  observation.joints[name]) for name in goals})
        if getattr(self.backend, 'single_joint', None):
            self.single_motion_consumed = True

    def move_base(self, session_id, request_id, x, y, yaw, duration):
        self._request(session_id, request_id)
        if not self.limits.allow_base:
            raise SafetyError("Base motion is disabled in local configuration")
        velocity = tuple(finite(v, label) for v, label in zip((x, y, yaw), ("x", "y", "yaw")))
        duration = finite(duration, "duration_sec")
        if not .1 <= duration <= self.limits.max_base_duration:
            raise SafetyError("Base duration outside configured bounds")
        if math.hypot(x, y) > self.limits.max_linear_speed or abs(yaw) > self.limits.max_yaw_speed:
            raise SafetyError("Base velocity outside configured SI limits")
        self._accept(request_id, "base", duration, velocity=velocity)

    def execute_taught_path(self, session_id, request_id, names, points, times):
        if not self.controlled_joints:
            raise SafetyError("Taught paths unavailable in base-only mode")
        # Only locally configured, validated recipes may call this from ROS.
        from .autonomy import JointPath
        observation = self._request(session_id, request_id)
        if tuple(names) not in (LEFT, RIGHT):
            raise SafetyError('Trajectory must name one complete arm including its gripper')
        if getattr(self.backend, 'scope', 'all') == 'selective':
            self.backend.check_joint_targets(names)
        start = {n: max(0. if n.endswith('gripper') else -100., min(100., observation.joints[n])) for n in names}
        path = JointPath(start, names, points, times, self.limits)
        self._accept(request_id, "taught_path", path.duration, path=path)

    def start_navigation(self, session_id, request_id, duration):
        if not self.controlled_joints:
            raise SafetyError("Base-only commissioning supports short move_base commands, not navigation")
        self._request(session_id, request_id)
        if not self.limits.allow_base:
            raise SafetyError("Base motion is disabled in local configuration")
        duration = finite(duration, "navigation deadline")
        if not 1 <= duration <= 300:
            raise SafetyError("Navigation deadline must be 1..300 seconds")
        self._accept(request_id, "navigation", duration, velocity=(0., 0., 0.),
                     velocity_at=None)

    def update_navigation_velocity(self, velocity):
        if self.mode != "enabled" or not self.active or self.active["kind"] != "navigation":
            return False
        try:
            if len(velocity) != 3:
                raise SafetyError("Navigation velocity needs three components")
            x, y, yaw = (finite(v, "navigation velocity") for v in velocity)
            if math.hypot(x, y) > self.limits.max_linear_speed or abs(yaw) > self.limits.max_yaw_speed:
                raise SafetyError("Navigation velocity exceeds local limits")
            self.active.update(velocity=(x, y, yaw), velocity_at=self.clock())
            return True
        except IO_ERRORS as exc:
            self.trip(str(exc))
            return False

    def finish_navigation(self, success, message):
        if self.mode != "enabled" or not self.active or self.active["kind"] != "navigation":
            raise SafetyError("No active navigation command")
        try:
            self.backend.apply({}, (0., 0., 0.))
            self._finish("completed" if success else "failed", message)
        except IO_ERRORS as exc:
            self.trip(str(exc))

    def _accept(self, request_id, kind, duration, **values):
        self.used_ids.add(request_id)
        self.last_activity = self.clock()
        self.active = dict(request_id=request_id, kind=kind, duration=duration,
                           began=self.last_activity, **values)
        self.last_result = dict(request_id=request_id, outcome="running", message="accepted")

    def _finish(self, outcome, message):
        if self.active:
            self.last_result = dict(request_id=self.active["request_id"],
                                    outcome=outcome, message=message)
        self.active = None
        self.last_target = {}
        self.last_activity = self.clock()

    def tick(self):
        if self.mode in ("closed", "disconnected"):
            return
        if self.mode == "fault":
            try:
                self._read(diagnostic=True)
            except IO_ERRORS as exc:
                self.feedback_error = str(exc)
            return  # No apply, re-enable, stop retry, or fault reset.
        now = self.clock()
        if self.mode == "enabled" and now - self.last_tick > self.limits.loop_timeout:
            self.trip("Control loop deadline exceeded; stop attempted")
            return
        self.last_tick = now
        try:
            observation = self._read()
            if self.mode != "enabled":
                return
            if getattr(self.backend,'single_joint',None) or (getattr(self.backend,'agent_control',False) and self.active and self.active['kind']=='joints'):
                base=self._filtered_base_velocity()
                if base is None or any(abs(v)>.01 for v in base):
                    raise SafetyError('Base moved during single-joint test')
            if self.clock() - now > self.limits.loop_timeout:
                raise SafetyError("Feedback exceeded control deadline")
            if any(abs(observation.joints[name] - value) > self.limits.tracking_error
                   for name, value in self.last_target.items()):
                raise SafetyError("Joint tracking error exceeded limit")
            if self.active is None:
                if now - self.last_activity > self.limits.idle_timeout:
                    self.stop("idle timeout")
                return
            task = self.active
            elapsed = self.clock() - task["began"]
            if task["kind"] == "navigation":
                if elapsed >= task["duration"]:
                    raise SafetyError("Navigation deadline exceeded")
                received = task["velocity_at"]
                if received is not None and self.clock() - received > self.limits.loop_timeout:
                    raise SafetyError("Navigation velocity watchdog expired")
                self.backend.apply({}, task["velocity"])
                if self.clock() - now > self.limits.loop_timeout:
                    raise SafetyError("Navigation read/write exceeded deadline")
            elif task["kind"] == "taught_path":
                if any(abs(v) > .01 for v in observation.base_velocity):
                    raise SafetyError('Base moved during whole-arm trajectory')
                path = task["path"]
                if elapsed > path.duration + 1.:
                    raise SafetyError("Taught path failed to settle")
                target = path.sample(elapsed)
                self.backend.apply(target, (0., 0., 0.))
                if self.clock() - now > self.limits.loop_timeout:
                    raise SafetyError("Taught path read/write exceeded deadline")
                self.last_target = target
                if elapsed >= path.duration and all(
                        abs(observation.joints[n] - v) <= self.limits.joint_tolerance
                        for n, v in path.goal.items()):
                    self._finish("completed", "Taught path reached joint tolerance; verify object separately")
            elif task["kind"] == "base":
                velocity = task["velocity"] if elapsed < task["duration"] else (0., 0., 0.)
                self.backend.apply({}, velocity)
                if self.clock() - now > self.limits.loop_timeout:
                    raise SafetyError("Read/write exceeded control deadline")
                if self.clock() - task["began"] >= task["duration"]:
                    if elapsed < task["duration"]:
                        self.backend.apply({}, (0., 0., 0.))
                        if self.clock() - now > self.limits.loop_timeout:
                            raise SafetyError("Read/write exceeded control deadline")
                    self._finish(
                        "completed", "Timed base command ended; zero velocity sent, not odometry")
            else:
                if elapsed > task["duration"] + 1.:
                    raise SafetyError("Joint command expired before completion")
                fraction = min(elapsed / task["duration"], 1.)
                target = {
                    name: task["start"][name] + (goal - task["start"][name]) * fraction
                    for name, goal in task["goals"].items()
                }
                self.backend.apply(target, (0., 0., 0.))
                if self.clock() - now > self.limits.loop_timeout:
                    raise SafetyError("Read/write exceeded control deadline")
                self.last_target = target
                if elapsed >= task["duration"]:
                    if all(abs(observation.joints[n] - v) <= self.limits.joint_tolerance
                           for n, v in task["goals"].items()):
                        self._finish("completed", "Joint feedback within normalized tolerance")
                    elif elapsed > task["duration"] + 1.:
                        raise SafetyError("Joint goal did not settle within timeout")
        except IO_ERRORS as exc:
            self.trip(str(exc))

    def stop(self, reason="operator stop"):
        self.stop_generation += 1
        self._finish("cancelled", reason)
        self.session_id = ""
        faulted = self.mode == "fault"
        self.mode = "fault" if faulted else "disabled"
        try:
            self.backend.stop()
            self.last_stop = {"success": True, "reason": reason, "torque_unloaded": False}
        except IO_ERRORS as exc:
            self.last_stop = {"success": False, "reason": str(exc), "torque_unloaded": False}
            self.mode = "fault"
            self.fault = f"{self.fault}; stop failed: {exc}".lstrip("; ")
            raise SafetyError(self.fault) from exc

    def trip(self, reason):
        self.stop_generation += 1
        self.fault = reason
        self.mode = "fault"
        self._finish("failed", reason)
        self.session_id = ""
        try:
            self.backend.stop()
            self.last_stop = {"success": True, "reason": reason, "torque_unloaded": False}
        except IO_ERRORS as exc:
            self.last_stop = {"success": False, "reason": str(exc), "torque_unloaded": False}
            self.fault += f"; stop failed: {exc}"

    def status(self):
        return {
            "agent_control": getattr(self.backend, 'agent_control', False),
            "stop_generation": self.stop_generation,
            "bridge_instance": self.instance_id,
            "single_joint": getattr(self.backend, 'single_joint', None),
            "base_velocity_filtered_si": self._filtered_base_velocity(),
            "feedback_error": self.feedback_error,
            "last_stop": self.last_stop,
            "control_scope": getattr(self.backend, "scope", "all"),
            "joint_commands_allowed": self.writable and bool(self.controlled_joints),
            "feedback_tolerance_counts": getattr(self.backend, "feedback_tolerance_counts", 0),
            "calibration_warnings": [
                {"joint": n, "raw": v["raw"], "range_min": v["range_min"],
                 "range_max": v["range_max"], "outside_counts": v["outside_counts"],
                 "within_feedback_tolerance": v["motion_eligible"],
                 "message": "Outside recorded calibration; mechanical safety is not determined by this comparison"}
                for n, v in getattr(self.backend, "joint_diagnostics", {}).items()
                if not v["within_calibration"]],
            "joint_diagnostics": getattr(self.backend, "joint_diagnostics", {}),
            "uncontrolled_joint_diagnostics": {n: v for n, v in getattr(self.backend, "joint_diagnostics", {}).items() if not v["controlled"]},
            "simulated": self.backend.simulated, "state": self.mode,
            "session_id": self.session_id, "fault": self.fault,
            "feedback_age_sec": (
                None if self.observed_at is None else self.clock() - self.observed_at),
            "joints_normalized": None if self.observation is None else self.observation.joints,
            "joint_units": "grippers:0..100; arm/head:-100..100; NOT radians",
            "base_velocity_si": (
                None if self.observation is None else self.observation.base_velocity),
            "active_request_id": None if self.active is None else self.active["request_id"],
            "last_result": self.last_result, "limits": asdict(self.limits),
        }

    def close(self):
        try:
            self.stop("shutdown")
        finally:
            self.session_id = ""
            self.mode = "closed"
            self.backend.close()
