"""Low-level backends; no robot configuration or calibration restoration.

The real backend is single-threaded and never unloads arms on shutdown. A stop
requires working serial communication: neither a killed process nor a blocked
kernel/serial write permits a real-time stop guarantee. Use a physical emergency
stop and support the arms before changing hardware ownership.
"""

import fcntl
import json
import math
import os
from pathlib import Path
import stat
import subprocess
import termios

from .model import BUS1, BUS2, JOINTS, RIGHT, WHEELS, Observation, SafetyError


_IO_ERRORS = (OSError, RuntimeError, ValueError)
_FIELDS = {"id", "drive_mode", "homing_offset", "range_min", "range_max"}
_ANGLES = tuple(math.radians(angle - 90) for angle in (240, 0, 120))


class BackendError(SafetyError):
    """An operation failed, possibly with additional cleanup failures."""

    def __init__(self, operation, failures):
        self.failures = tuple(failures)
        super().__init__(
            operation + ": " + "; ".join(f"{label}: {error}" for label, error in failures)
        )


def _raise_failures(operation, failures):
    if failures:
        raise BackendError(operation, failures) from failures[0][1]


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise SafetyError(f"Duplicate calibration key: {key}")
        result[key] = value
    return result


def _check_ports(ports, *, allow_self=False):
    """Reject aliases and existing users, including an old teleop process."""
    identities = []
    for port in ports:
        info = os.stat(port)
        if not stat.S_ISCHR(info.st_mode):
            raise SafetyError(f"Not a serial character device: {port}")
        identities.append(info.st_rdev)
        try:
            result = subprocess.run(
                # Ubuntu psmisc fuser does not accept a GNU-style "--" here.
                # An absolute path cannot be interpreted as a command option.
                ["fuser", os.path.abspath(port)], capture_output=True, text=True, timeout=2, check=False
            )
        except subprocess.TimeoutExpired as error:
            raise SafetyError(f"Port ownership check timed out: {port}") from error
        if result.returncode not in (0, 1) or (
            result.returncode == 1 and (result.stdout.strip() or result.stderr.strip())
        ):
            raise SafetyError(f"Cannot establish port ownership: {port}: {result.stderr}")
        users = {int(pid) for pid in result.stdout.split()}
        if result.returncode == 0 and not users:
            raise SafetyError(f"Unparseable fuser result: {port}")
        if allow_self:
            users.discard(os.getpid())
        if users:
            raise SafetyError(f"Serial port already in use: {port} (PIDs {sorted(users)})")
    if len(set(identities)) != len(identities):
        raise SafetyError("Both ports refer to the same device")


def _validate_command(joints, velocity):
    if not isinstance(joints, dict) or set(joints) - set(JOINTS):
        raise SafetyError("Unknown joint targets")
    for name, value in joints.items():
        low = 0 if name.endswith("gripper") else -100
        if (
            isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value) or not low <= value <= 100
        ):
            raise SafetyError(f"Invalid normalized target for {name}: {value}")
    if not isinstance(velocity, (tuple, list)) or len(velocity) != 3:
        raise SafetyError("Base velocity must contain x, y, yaw in SI units")
    if any(
        isinstance(value, bool) or not isinstance(value, (int, float))
        or not math.isfinite(value) for value in velocity
    ):
        raise SafetyError("Base velocity must be finite")


class FeetechBackend:
    """STS3215 transport with exclusive ports and explicit actuation ownership.

    First enable requires every motor's torque to be OFF. Stop holds fresh joint
    positions without disabling torque; subsequent enable requires torque ON.
    Any I/O fault latches out further actuation; construct a new backend after
    operator recovery. ``allow_motion`` is permission, not an automatic enable.
    Factory/guard keyword arguments are trusted test seams, not runtime config.
    """

    simulated = False

    def __init__(
        self,
        calibration_path: str,
        port1: str,
        port2: str,
        allow_motion: bool = False,
        wheel_radius: float = .05,
        base_radius: float = .125,
        *,
        scope="all",
        feedback_tolerance_counts=0,
        adopt_right_hold=False,
        single_joint=None,
        agent_control=False,
        bus_factory=None,
        serial_factory=None,
        port_guard=None,
    ):
        if type(allow_motion) is not bool:
            raise SafetyError("allow_motion must be a bool")
        for radius in (wheel_radius, base_radius):
            if (
                isinstance(radius, bool) or not isinstance(radius, (float, int))
                or not math.isfinite(radius) or radius <= 0
            ):
                raise SafetyError("Wheel and base radii must be positive and finite")
        self._ports = (os.path.realpath(port1), os.path.realpath(port2))
        if self._ports[0] == self._ports[1]:
            raise SafetyError("Both ports refer to the same device")
        if scope not in ("all", "base", "selective"):
            raise SafetyError("Invalid hardware scope")
        if type(feedback_tolerance_counts) is not int or not 0 <= feedback_tolerance_counts <= 8:
            raise SafetyError("Feedback tolerance must be an integer in 0..8 encoder counts")
        if feedback_tolerance_counts and scope != "selective":
            raise SafetyError("Feedback tolerance is supported only in selective scope")
        self.feedback_tolerance_counts = feedback_tolerance_counts
        if type(adopt_right_hold) is not bool or (adopt_right_hold and (scope != "selective" or not allow_motion)):
            raise SafetyError("Adoption requires explicit writable selective scope")
        self.adopt_right_hold = adopt_right_hold
        if single_joint is not None and (single_joint not in JOINTS or
                not single_joint.startswith(('left_arm_', 'right_arm_')) or single_joint.endswith('gripper')
                or single_joint == 'right_arm_elbow_flex' or scope != 'selective' or adopt_right_hold):
            raise SafetyError("Single joint must be one arm motion axis, excluding right elbow")
        self.single_joint = single_joint
        if type(agent_control) is not bool or (agent_control and (scope != 'selective' or single_joint or adopt_right_hold)):
            raise SafetyError('Agent requires selective scope without commissioning modes')
        self.agent_control = agent_control
        self._passive_torque = {}
        self._single_anchor_raw = None
        self._passive_positions = {}
        self.scope = scope
        self.controlled_joints = () if scope == "base" else JOINTS
        self.joint_diagnostics = {}
        self._base_torque_expected = 0
        self._owned_joints = set()
        self._owned_wheels = False
        self.allow_motion = allow_motion
        self.wheel_radius = wheel_radius
        self.base_radius = base_radius
        self._serial_factory = serial_factory
        self._port_guard = port_guard or _check_ports
        self._connected = False
        self._attempted = False
        self._enabled = False
        self._faulted = False
        self._may_have_written = False
        self._stopped = True
        self._opened = []

        try:
            with Path(calibration_path).open(encoding="utf-8") as stream:
                calibration = json.load(stream, object_pairs_hook=_unique_object)
        except (OSError, ValueError) as error:
            raise SafetyError(f"Cannot load calibration: {calibration_path}") from error
        if not isinstance(calibration, dict) or set(calibration) != set(BUS1 + BUS2):
            raise SafetyError("Calibration must contain exactly the 17 model motor names")
        for names in (BUS1, BUS2):
            for motor_id, name in enumerate(names, 1):
                entry = calibration[name]
                if (
                    not isinstance(entry, dict) or set(entry) != _FIELDS
                    or any(type(value) is not int for value in entry.values())
                    or entry["id"] != motor_id or entry["drive_mode"] != 0
                    or not -2047 <= entry["homing_offset"] <= 2047
                    or not 0 <= entry["range_min"] < entry["range_max"] <= 4095
                ):
                    raise SafetyError(f"Invalid calibration for {name}")

        # Import motor dependencies only when constructing a hardware backend.
        from lerobot.motors import Motor, MotorCalibration, MotorNormMode
        if bus_factory is None:
            from lerobot.motors.feetech import FeetechMotorsBus
            bus_factory = FeetechMotorsBus

        self._calibration = {
            name: MotorCalibration(**entry) for name, entry in calibration.items()
        }
        buses = []
        for port, names in zip(self._ports, (BUS1, BUS2)):
            motors = {
                name: Motor(
                    index, "sts3215",
                    MotorNormMode.RANGE_0_100 if name.endswith("gripper")
                    else MotorNormMode.RANGE_M100_100,
                )
                for index, name in enumerate(names, 1)
            }
            buses.append(bus_factory(
                port=port, motors=motors,
                calibration={name: MotorCalibration(**calibration[name]) for name in names},
            ))
        self.bus1, self.bus2 = buses
        self._buses = tuple(buses)

    def _exclusive_open(self, bus):
        # SDK setupPort otherwise opens non-exclusively and has no write timeout.
        # Install our serial object before open(), so partial opens can be closed.
        factory = self._serial_factory
        if factory is None:
            from serial import Serial
            factory = Serial
        handler = bus.port_handler
        handler.ser = factory(
            port=None, baudrate=bus.default_baudrate, timeout=0,
            write_timeout=.2, exclusive=True,
        )
        handler.ser.port = bus.port
        handler.ser.open()
        fcntl.ioctl(handler.ser.fileno(), termios.TIOCEXCL)
        self._port_guard(self._ports, allow_self=True)
        handler.baudrate = bus.default_baudrate
        handler.tx_time_per_byte = 10000.0 / handler.baudrate
        handler.is_open = True
        handler.ser.reset_input_buffer()
        bus.set_timeout(200)
        return True

    def connect(self) -> None:
        if self._attempted:
            raise SafetyError("Connection already attempted; automatic reconnect is forbidden")
        self._attempted = True
        try:
            self._port_guard(self._ports)
            for bus in self._buses:
                self._opened.append(bus)
                original_open = bus.port_handler.openPort
                bus.port_handler.openPort = lambda bus=bus: self._exclusive_open(bus)
                try:
                    bus.connect(handshake=True)
                    bus.set_timeout(200)
                finally:
                    bus.port_handler.openPort = original_open
            self._verify_calibration()
            self._verify_register("Operating_Mode", lambda name: int(name in WHEELS))
            self._connected = True
            if self.single_joint or self.agent_control:
                for bus in self._buses:
                    torque = self._read_register(bus, "Torque_Enable", bus.motors)
                    if any(v not in (0, 1) or (n in WHEELS and v) for n,v in torque.items()):
                        raise SafetyError("Invalid torque baseline or enabled wheels")
                    self._passive_torque.update({n:v for n,v in torque.items() if n != self.single_joint})
                    if torque.get(self.single_joint):
                        self._owned_joints.add(self.single_joint)
            if self.adopt_right_hold:
                self._adopt_right_hold()
        except _IO_ERRORS as error:
            self._faulted = True
            failures = [("connect", error)]
            failures.extend(self._release_ports())
            _raise_failures("Connection failed", failures)

    def _require_connection(self):
        if not self._connected:
            raise SafetyError("Not connected")

    def _verify_calibration(self):
        for bus in self._buses:
            actual = bus.read_calibration()
            expected = {name: self._calibration[name] for name in bus.motors}
            if actual != expected:
                raise SafetyError(
                    f"Motor calibration differs from local calibration on {bus.port}")

    def _read_register(self, bus, register, names):
        values = bus.sync_read(register, list(names), normalize=False, num_retry=0)
        if set(values) != set(names) or any(type(value) is not int for value in values.values()):
            raise SafetyError(f"Incomplete or invalid {register} feedback on {bus.port}")
        return values

    def _verify_register(self, register, expected):
        for bus in self._buses:
            values = self._read_register(bus, register, bus.motors)
            for name, value in values.items():
                if value != expected(name):
                    raise SafetyError(f"Unexpected {register} for {name}: {value}")

    def _positions(self, bus):
        names = [name for name in bus.motors if name in JOINTS]
        values = self._read_register(bus, "Present_Position", names)
        for name, value in values.items():
            cal = self._calibration[name]
            if not cal.range_min <= value <= cal.range_max:
                raise SafetyError(
                    f"Raw position outside calibrated range for {name}: {value} "
                    f"not in [{cal.range_min}, {cal.range_max}]")
        return values

    def _adopt_right_hold(self):
        """Explicit restart handoff, reads only; never turns a motor on or off."""
        owned = set()
        for bus in self._buses:
            torque = self._read_register(bus, "Torque_Enable", bus.motors)
            for name, value in torque.items():
                if value not in (0, 1) or (value and name not in RIGHT[:-1]):
                    raise SafetyError(f"Cannot adopt non-right-arm torque: {name}")
                if value:
                    raw = self._read_register(bus, "Present_Position", [name])[name]
                    goal = self._read_register(bus, "Goal_Position", [name])[name]
                    cal = self._calibration[name]
                    if not (cal.range_min <= raw <= cal.range_max and
                            cal.range_min <= goal <= cal.range_max and abs(goal-raw) <= 2):
                        raise SafetyError(f"Existing hold is not settled: {name}")
                    owned.add(name)
        self._owned_joints = owned

    def read(self, *, diagnostic=False) -> Observation:
        diagnostic = diagnostic or (not self.allow_motion and self.scope == "selective")
        self._require_connection()
        try:
            joints = {}
            if self.scope in ("base", "selective"):
                # Observe excluded motors honestly; never clip, command or enable them.
                diagnostics = {}
                for bus in self._buses:
                    names = [n for n in bus.motors if n in JOINTS]
                    positions = self._read_register(bus, "Present_Position", names)
                    torque = self._read_register(bus, "Torque_Enable", names)
                    goals = self._read_register(bus, "Goal_Position", names)
                    for name, value in positions.items():
                        cal = self._calibration[name]
                        diagnostics[name] = {
                            "raw": value, "range_min": cal.range_min,
                            "goal_raw": goals[name],
                            "range_max": cal.range_max,
                            "within_calibration": cal.range_min <= value <= cal.range_max,
                            "torque_enabled": torque[name], "controlled": name in self._owned_joints,
                            "outside_counts": max(cal.range_min - value, value - cal.range_max, 0),
                            "feedback_tolerance_counts": self.feedback_tolerance_counts,
                            "motion_eligible": (cal.range_min - self.feedback_tolerance_counts
                                                <= value <= cal.range_max + self.feedback_tolerance_counts),
                        }
                        expected_torque = self._expected_torque(name)
                        if not diagnostic and torque[name] != expected_torque:
                            raise SafetyError(f"Unexpected arm/head torque ownership: {name}")
                        if not 0 <= value <= 4095:
                            raise SafetyError(f"Invalid position register: {name}: {value}")
                        if self.scope == "selective":
                            fraction = (value - cal.range_min) / (cal.range_max - cal.range_min)
                            joints[name] = fraction * 100 if name.endswith("gripper") else fraction * 200 - 100
                            if not diagnostic and name in self._owned_joints and not diagnostics[name]["motion_eligible"]:
                                raise SafetyError(f"Active joint outside recorded calibration and feedback tolerance: {name}")
                self.joint_diagnostics = diagnostics
                if not diagnostic and (self.single_joint or self.agent_control) and self._enabled:
                    for name, before in self._passive_positions.items():
                        after=diagnostics[name]
                        if abs(after['raw']-before['raw'])>4 or after['goal_raw']!=before['goal_raw']:
                            raise SafetyError(f"Unselected joint changed during single-joint test: {name}")
                if not diagnostic:
                    self._verify_register("Operating_Mode", lambda name: int(name in WHEELS))
                    self._verify_wheel_torque()
            for bus in self._buses if self.scope == "all" else ():
                for name, value in self._positions(bus).items():
                    cal = self._calibration[name]
                    fraction = (value - cal.range_min) / (cal.range_max - cal.range_min)
                    joints[name] = (
                        fraction * 100 if name.endswith("gripper") else fraction * 200 - 100
                    )
            raw = self._read_register(self.bus2, "Present_Velocity", WHEELS)
            if any(abs(value) > 32767 for value in raw.values()):
                raise SafetyError("Invalid signed wheel velocity feedback")
            speeds = [raw[name] * math.tau / 4096 * self.wheel_radius for name in WHEELS]
            x = 2 / 3 * sum(math.cos(a) * v for a, v in zip(_ANGLES, speeds))
            y = 2 / 3 * sum(math.sin(a) * v for a, v in zip(_ANGLES, speeds))
            yaw = sum(speeds) / (3 * self.base_radius)
            return Observation(joints, (x, y, yaw))
        except _IO_ERRORS as error:
            if diagnostic:
                raise  # Telemetry must never trigger cleanup writes.
            self._fail_motion("Feedback failed", error)

    def read_diagnostics_observation(self):
        return self.read(diagnostic=True)

    def motor_diagnostics(self):
        """Read right-arm registers through the existing exclusive owner; no writes."""
        self._require_connection()
        names = RIGHT[:-1]
        registers = ("Present_Position", "Goal_Position", "Torque_Enable", "Operating_Mode",
                     "P_Coefficient", "I_Coefficient", "D_Coefficient", "CW_Dead_Zone",
                     "CCW_Dead_Zone", "Torque_Limit", "Max_Torque_Limit", "Present_Load",
                     "Present_Current", "Present_Voltage", "Present_Temperature")
        return {register: self._read_register(self.bus2, register, names) for register in registers}

    def prepare_right_hold(self):
        """Explicit physical operation: hold the five arm axes, excluding gripper."""
        self._require_motion()
        if self.single_joint or self.agent_control:
            raise SafetyError("Whole-arm hold forbidden in single-joint scope")
        if not self._enabled or self.scope != "selective":
            raise SafetyError("Right hold requires enabled selective scope")
        if self._owned_joints - set(RIGHT[:-1]) or self._owned_wheels:
            raise SafetyError("Right hold cannot take over another actuator group")
        values = self._read_register(self.bus2, "Present_Position", RIGHT[:-1])
        for name, raw in values.items():
            cal = self._calibration[name]
            if not cal.range_min <= raw <= cal.range_max:
                raise SafetyError(f"Cannot establish hold outside original calibration: {name}")
        # Update targets of already-owned axes too; no stale goal on re-enable.
        self._verified_stop_write(self.bus2, "Goal_Position", values)
        if self._read_register(self.bus2, "Present_Position", values) != values:
            raise SafetyError("Right arm changed during hold preparation")
        self._prepare_selected(values, dict.fromkeys(WHEELS, 0))
        return values

    def _write(self, bus, register, values):
        self._may_have_written = True
        self._stopped = False
        bus.sync_write(register, values, normalize=False, num_retry=0)

    def _verified_stop_write(self, bus, register, values):
        failures = []
        for attempt in range(2):
            try:
                bus.port_handler.is_using = False
                self._write(bus, register, values)
                if self._read_register(bus, register, values) != values:
                    raise SafetyError(f"{register} stop goals were not accepted")
            except _IO_ERRORS as error:
                failures.append((f"attempt {attempt + 1}", error))
            else:
                break
        # A recovered dropped packet still latches a fault, never successful completion.
        _raise_failures(f"Verify {register}", failures)

    def _require_motion(self):
        self._require_connection()
        if not self.allow_motion or self._faulted:
            raise SafetyError("Motion forbidden or backend faulted")

    def _verify_wheel_torque(self):
        values = self._read_register(self.bus2, "Torque_Enable", WHEELS)
        expected = self._base_torque_expected
        if any(value != expected for value in values.values()):
            raise SafetyError("Unexpected wheel Torque_Enable; restart requires wheels torque OFF")

    def _enable_base(self):
        try:
            self._verify_calibration()
            self.read()  # Checks modes, stationary feedback in controller, and torque ownership.
            self._verified_stop_write(self.bus2, "Goal_Velocity", dict.fromkeys(WHEELS, 0))
            for name in WHEELS:
                self._may_have_written = True
                self._stopped = False
                self.bus2.write("Torque_Enable", name, 1, normalize=False, num_retry=0)
            self._verify_register("Torque_Enable", lambda name: int(name in WHEELS))
            self._base_torque_expected = 1
            self._enabled = True
        except _IO_ERRORS as error:
            self._fail_motion("Base enable failed", error)

    def enable(self) -> None:
        self._require_motion()
        if self._enabled:
            return
        if self.scope == "selective":
            # Session enable itself never changes torque. Actuate requested motors only.
            self._verify_calibration()
            self.read()
            if self.single_joint:
                info = self.joint_diagnostics[self.single_joint]
                if not info['within_calibration']:
                    raise SafetyError("Selected joint outside calibration")
                self._single_anchor_raw = info['raw']
                self._passive_positions = {n:dict(v) for n,v in self.joint_diagnostics.items() if n != self.single_joint}
            self._enabled = True
            return
        if self.scope == "base":
            self._enable_base()
            return
        try:
            self._verify_calibration()
            self._verify_register("Operating_Mode", lambda name: int(name in WHEELS))
            expected_torque = int(self._may_have_written)
            self._verify_register("Torque_Enable", lambda name: expected_torque)
            positions = [self._positions(bus) for bus in self._buses]
            for bus, values in zip(self._buses, positions):
                self._write(bus, "Goal_Position", values)
            self._write(self.bus2, "Goal_Velocity", dict.fromkeys(WHEELS, 0))
            # Broadcast writes have no acknowledgement; read back before torque.
            for bus, values in zip(self._buses, positions):
                if self._read_register(bus, "Goal_Position", values) != values:
                    raise SafetyError("Position preload was not accepted")
            if any(self._read_register(self.bus2, "Goal_Velocity", WHEELS).values()):
                raise SafetyError("Zero wheel preload was not accepted")
            self._verify_register("Operating_Mode", lambda name: int(name in WHEELS))
            self._verify_register("Torque_Enable", lambda name: expected_torque)
            for bus, values in zip(self._buses, positions):
                if self._positions(bus) != values:
                    raise SafetyError("Pose changed during enable; support the arms and retry")
            for bus in self._buses:
                for name in bus.motors:
                    self._may_have_written = True
                    self._stopped = False
                    bus.write("Torque_Enable", name, 1, normalize=False, num_retry=0)
            self._verify_register("Torque_Enable", lambda name: 1)
            self._enabled = True
        except _IO_ERRORS as error:
            self._fail_motion("Enable failed", error)

    def check_joint_targets(self, names):
        if self.agent_control and (any(n not in JOINTS for n in names)):
            raise SafetyError('Unknown position actuator; wheels use base velocity control')
        if self.single_joint and set(names) != {self.single_joint}:
            raise SafetyError("Only the selected single joint may receive targets")
        if self.scope != "selective":
            return
        # This check is also called before accepting a ROS request, so a blocked
        # joint does not fault unrelated idle actuators. apply rechecks before writes.
        for name in names:
            info = self.joint_diagnostics.get(name)
            if self.agent_control and (info is None or not info['within_calibration']):
                raise SafetyError('Agent rejects out-of-calibration feedback; no recovery')
            if info is None or not info["motion_eligible"]:
                raise SafetyError(f"Joint unavailable: {name}; inspect joint_diagnostics; "
                                  "raw feedback is outside calibration and configured feedback tolerance")

    def _preload_positions(self, bus, names, *, with_raw=False):
        values = self._read_register(bus, "Present_Position", names)
        result = {}
        for name, raw in values.items():
            cal = self._calibration[name]
            margin = 0 if self.agent_control else self.feedback_tolerance_counts
            if not (0 <= raw <= 4095 and cal.range_min - margin <= raw <= cal.range_max + margin):
                raise SafetyError(f"Cannot enable/hold joint outside calibration and feedback tolerance: {name}")
            # Feedback stays raw. Only the motor goal is constrained to recorded travel.
            # Explicitly configured margin bounds this first correction to <=8 counts.
            result[name] = min(cal.range_max, max(cal.range_min, raw))
        return (result, values) if with_raw else result

    def _prepare_selected(self, targets, wheels):
        self.check_joint_targets(targets)
        preloads = []
        for bus in self._buses:
            names = [n for n in targets if n in bus.motors and n not in self._owned_joints]
            if names:
                goals, raw = self._preload_positions(bus, names, with_raw=True)
                preloads.append((bus, goals, raw))
        # Validate every requested joint before changing any motor.
        for bus, values, raw in preloads:
            self._verified_stop_write(bus, "Goal_Position", values)
            actual = self._read_register(bus, "Present_Position", values)
            if actual != raw:
                raise SafetyError("Pose changed during selective enable")
        for bus, values, raw in preloads:
            for name in values:
                # Track attempted enables too, so fault cleanup can hold them.
                self._owned_joints.add(name)
                self._passive_torque.pop(name, None)
                self._may_have_written = True
                self._stopped = False
                bus.write("Torque_Enable", name, 1, normalize=False, num_retry=0)
        if any(wheels.values()) and not self._owned_wheels:
            self._verified_stop_write(self.bus2, "Goal_Velocity", dict.fromkeys(WHEELS, 0))
            self._owned_wheels = True
            for name in WHEELS:
                self._passive_torque.pop(name, None)
                self.bus2.write("Torque_Enable", name, 1, normalize=False, num_retry=0)
            self._base_torque_expected = 1
        self._verify_register("Torque_Enable", self._expected_torque)

    def _expected_torque(self, name):
        return self._passive_torque.get(name, int(
            name in self._owned_joints or (name in WHEELS and self._owned_wheels)))

    def _wheel_targets(self, velocity):
        x, y, yaw = velocity
        values = {}
        for name, angle in zip(WHEELS, _ANGLES):
            speed = (
                math.cos(angle) * x + math.sin(angle) * y + self.base_radius * yaw
            ) / self.wheel_radius * 4096 / math.tau
            if not math.isfinite(speed) or abs(speed) > 3000:
                raise SafetyError("Requested wheel speed exceeds 3000 steps/s")
            values[name] = round(speed)
        return values

    def apply(self, joints: dict[str, float], velocity: tuple[float, float, float]) -> None:
        self._require_motion()
        if not self._enabled:
            raise SafetyError("Motion is not enabled")
        _validate_command(joints, velocity)
        if self.agent_control:
            self.check_joint_targets(joints)
        if self.single_joint and (set(joints) != {self.single_joint} or any(velocity)):
            raise SafetyError("Single-joint scope excludes all other motors and base")
        if self.scope == "base" and joints:
            raise SafetyError("Joint commands unavailable in base-only mode")
        wheels = self._wheel_targets(velocity)
        targets = {}
        for name, value in joints.items():
            cal = self._calibration[name]
            fraction = value / 100 if name.endswith("gripper") else (value + 100) / 200
            targets[name] = int(cal.range_min + fraction * (cal.range_max - cal.range_min))
            if self.agent_control:
                if not cal.range_min <= targets[name] <= cal.range_max:
                    raise SafetyError('Agent target exceeds authoritative calibration')
        if self.single_joint and (self._single_anchor_raw is None or
                abs(targets[self.single_joint]-self._single_anchor_raw) > 48):
            raise SafetyError("Single-joint session limited to 48 raw counts")
        try:
            if self.scope == "selective":
                self._prepare_selected(targets, wheels)
            for bus in self._buses:
                values = {name: value for name, value in targets.items() if name in bus.motors}
                if values:
                    self._write(bus, "Goal_Position", values)
            if any(wheels.values()):
                self._write(self.bus2, "Goal_Velocity", wheels)
            elif self.scope != "selective" or self._owned_wheels:
                self._verified_stop_write(self.bus2, "Goal_Velocity", wheels)
        except _IO_ERRORS as error:
            self._fail_motion("Command failed", error)

    def _fail_motion(self, operation, error):
        self._faulted = True
        self._enabled = False
        failures = [(operation, error)]
        try:
            self.stop()
        except _IO_ERRORS as cleanup:
            failures.append(("stop", cleanup))
        _raise_failures(operation, failures)

    def stop(self) -> None:
        self._enabled = False
        if not self._may_have_written or self._stopped:
            return
        failures = []
        try:
            # SDK exceptions can leave an abandoned transaction marked busy.
            # This backend is single-threaded; no transaction is still running.
            if self.scope != "selective" or self._owned_wheels:
                self.bus2.port_handler.is_using = False
                self._verified_stop_write(self.bus2, "Goal_Velocity", dict.fromkeys(WHEELS, 0))
        except _IO_ERRORS as error:
            failures.append(("zero wheels", error))
        if self.scope == "base" or (self.scope == "selective" and self._owned_wheels):
            # Release wheel torque only, so restart/re-enable never requires an arm write.
            # Attempt this even if the zero-velocity write failed.
            for name in WHEELS:
                try:
                    self.bus2.port_handler.is_using = False
                    self.bus2.write("Torque_Enable", name, 0, normalize=False, num_retry=0)
                except _IO_ERRORS as error:
                    failures.append((f"disable {name}", error))
            try:
                torque = self._read_register(self.bus2, "Torque_Enable", WHEELS)
                if any(torque.values()):
                    raise SafetyError("Wheel torque disable not accepted")
                self._base_torque_expected = 0
                self._owned_wheels = False
            except _IO_ERRORS as error:
                failures.append(("verify wheel torque OFF", error))
        for bus in self._buses if self.scope != "base" else ():
            try:
                bus.port_handler.is_using = False
                names = [name for name in bus.motors if name in JOINTS
                         and (self.scope == "all" or name in self._owned_joints)]
                if not names:
                    continue
                if any(self._read_register(bus, "Operating_Mode", names).values()):
                    raise SafetyError("Cannot hold joints outside position mode")
                positions = (self._positions(bus) if self.scope == "all"
                             else self._preload_positions(bus, names))
                self._verified_stop_write(bus, "Goal_Position", positions)
            except _IO_ERRORS as error:
                failures.append((f"hold joints on {bus.port}", error))
        if failures:
            self._faulted = True
        else:
            self._stopped = True
        _raise_failures("Stop failed", failures)

    def _release_ports(self):
        failures = []
        remaining = []
        for bus in reversed(self._opened):
            handler = bus.port_handler
            try:
                if bus.is_connected:
                    bus.disconnect(False)
            except _IO_ERRORS as error:
                failures.append((f"disconnect {bus.port}", error))
            try:
                # A failed open/handshake need not have set SDK is_open.
                if handler.ser is not None and handler.ser.is_open:
                    handler.ser.close()
                handler.is_open = False
            except _IO_ERRORS as error:
                remaining.append(bus)
                failures.append((f"release {bus.port}", error))
        self._opened = remaining
        self._connected = False
        return failures

    def close(self) -> None:
        failures = []
        try:
            self.stop()
        except _IO_ERRORS as error:
            failures.append(("stop", error))
        failures.extend(self._release_ports())
        self._stopped = not self._opened
        _raise_failures("Close failed", failures)
