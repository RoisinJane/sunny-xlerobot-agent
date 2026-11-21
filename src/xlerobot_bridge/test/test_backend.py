"""Backend tests use in-memory calibration, buses and serial ports only."""

import copy
import io
import json
import math
from types import SimpleNamespace

import pytest

from xlerobot_bridge import backend
from xlerobot_bridge.backend import BackendError, FeetechBackend
from fake_backend import FakeBackend
from xlerobot_bridge.control import Controller, Limits
from xlerobot_bridge.model import BUS1, BUS2, JOINTS, WHEELS, SafetyError


def calibration_data():
    return {
        name: {
            "id": index, "drive_mode": 0, "homing_offset": 0,
            "range_min": 100 if name in JOINTS else 0,
            "range_max": 3900 if name in JOINTS else 4095,
        }
        for names in (BUS1, BUS2) for index, name in enumerate(names, 1)
    }


class FakeSerial:
    def __init__(self, events, **kwargs):
        assert kwargs == {
            "port": None, "baudrate": 1000000, "timeout": 0,
            "write_timeout": .2, "exclusive": True,
        }
        self.events = events
        self.port = None
        self.is_open = False

    def open(self):
        self.is_open = True
        self.events.append(("serial-open", self.port))

    def fileno(self):
        return 100

    def reset_input_buffer(self):
        self.events.append(("reset", self.port))

    def close(self):
        self.events.append(("serial-close", self.port))
        self.is_open = False


class FakeBus:
    default_baudrate = 1000000

    def __init__(self, events, *, port, motors, calibration):
        self.events = events
        self.port, self.motors, self.calibration = port, motors, calibration
        self.port_handler = SimpleNamespace(
            is_open=False, ser=None, is_using=False, openPort=self.forbidden_open,
        )
        self.failure = None
        self.handshake_failure = False
        self.disconnect_failure = False
        self.regs = {
            "Present_Position": dict.fromkeys(motors, 2000),
            "Present_Velocity": dict.fromkeys(motors, 0),
            "Goal_Position": dict.fromkeys(motors, 999),
            "Goal_Velocity": dict.fromkeys(motors, 999),
            "Operating_Mode": {name: int(name in WHEELS) for name in motors},
            "Torque_Enable": dict.fromkeys(motors, 0),
        }

    def forbidden_open(self):
        raise AssertionError("Must replace the SDK's nonexclusive open")

    @property
    def is_connected(self):
        return self.port_handler.is_open

    def connect(self, handshake=True):
        assert handshake
        assert self.port_handler.openPort()
        assert self.events[-1] == ("timeout", self.port, 200)
        self.events.append(("handshake", self.port))
        if self.handshake_failure:
            raise ConnectionError("handshake failed")

    def set_timeout(self, milliseconds):
        self.events.append(("timeout", self.port, milliseconds))

    def disconnect(self, disable_torque=True):
        assert disable_torque is False
        self.events.append(("disconnect", self.port, disable_torque))
        if self.disconnect_failure:
            raise OSError("disconnect failed")
        self.port_handler.ser.close()
        self.port_handler.is_open = False

    def read_calibration(self):
        self.events.append(("calibration", self.port))
        return copy.deepcopy(self.calibration)

    def _io(self, action, register, values):
        if self.port_handler.is_using:
            raise ConnectionError("COMM_PORT_BUSY")
        self.events.append((action, self.port, register, dict(values)))
        if self.failure is not None:
            self.failure(action, register, values)

    def sync_read(self, register, motors, *, normalize=True, num_retry=0):
        assert normalize is False and num_retry == 0
        values = {
            name: self.regs[register][name] for name in motors if name in self.regs[register]}
        self._io("read", register, values)
        return values

    def sync_write(self, register, values, *, normalize=True, num_retry=0):
        assert normalize is False and num_retry == 0
        assert register in ("Goal_Position", "Goal_Velocity")
        self._io("write", register, values)
        self.regs[register].update(values)

    def write(self, register, motor, value, *, normalize=True, num_retry=0):
        assert normalize is False and num_retry == 0
        assert register == "Torque_Enable" and value in (0, 1)
        self._io("write", register, {motor: value})
        self.regs[register][motor] = value


@pytest.fixture
def rig(monkeypatch):
    data = calibration_data()
    events = []
    buses = []
    original_open = backend.Path.open
    monkeypatch.setattr(
        backend.Path, "open", lambda path, *args, **kwargs: (
            io.StringIO(json.dumps(data)) if str(path) == "not-a-real-calibration.json"
            else original_open(path, *args, **kwargs)))
    monkeypatch.setattr(
        backend.fcntl, "ioctl", lambda fd, op: events.append(("exclusive", fd, op)))

    def factory(**kwargs):
        bus = FakeBus(events, **kwargs)
        buses.append(bus)
        return bus

    def guard(ports, *, allow_self=False):
        events.append(("guard", ports, allow_self))

    def make(**kwargs):
        return FeetechBackend(
            "not-a-real-calibration.json", "fake-port1", "fake-port2",
            bus_factory=factory, serial_factory=lambda **kw: FakeSerial(events, **kw),
            port_guard=guard, **kwargs,
        )

    return SimpleNamespace(data=data, events=events, buses=buses, make=make)


def writes(events, register=None):
    return [
        event for event in events
        if event[0] == "write" and (register is None or event[2] == register)
    ]


def test_mock_immediate_simulation_and_copies():
    robot = FakeBackend()
    assert robot.simulated
    with pytest.raises(SafetyError):
        robot.read()
    robot.connect()
    with pytest.raises(SafetyError):
        robot.apply({}, (1, 0, 0))
    robot.enable()
    robot.apply({JOINTS[0]: 25, "left_arm_gripper": 80}, (.1, -.2, .3))
    observed = robot.read()
    assert set(observed.joints) == set(JOINTS)
    assert observed.joints[JOINTS[0]] == 25
    assert observed.base_velocity == (.1, -.2, .3)
    observed.joints[JOINTS[0]] = -20
    assert robot.read().joints[JOINTS[0]] == 25
    robot.stop()
    assert robot.read().base_velocity == (0, 0, 0)
    assert robot.read().joints[JOINTS[0]] == 25
    robot.close()
    robot.close()


def test_readonly_connect_read_close_never_write(rig):
    robot = rig.make()
    assert not robot.simulated and not rig.events
    assert [m.id for m in robot.bus1.motors.values()] == list(range(1, 9))
    assert [m.id for m in robot.bus2.motors.values()] == list(range(1, 10))
    for bus in rig.buses:
        for name, motor in bus.motors.items():
            assert motor.model == "sts3215"
            assert motor.norm_mode.value == (
                "range_0_100" if name.endswith("gripper") else "range_m100_100"
            )
    robot.connect()
    observed = robot.read()
    assert observed.joints[JOINTS[0]] == 0
    assert observed.joints["left_arm_gripper"] == 50
    assert observed.base_velocity == (0, 0, 0)
    with pytest.raises(SafetyError):
        robot.enable()
    with pytest.raises(SafetyError):
        robot.apply({}, (0, 0, 0))
    before = len(rig.events)
    robot.stop()
    robot.close()
    robot.close()
    assert not writes(rig.events)
    assert all(event[0] not in ("read", "calibration") for event in rig.events[before:])
    assert all(not bus.is_connected and not bus.port_handler.ser.is_open for bus in rig.buses)


def test_exclusive_and_timeout_precede_protocol(rig):
    robot = rig.make()
    robot.connect()
    assert rig.events[0][0] == "guard" and rig.events[0][2] is False
    for bus in rig.buses:
        opening = rig.events.index(("serial-open", bus.port))
        handshake = rig.events.index(("handshake", bus.port))
        assert rig.events[opening + 1] == ("exclusive", 100, backend.termios.TIOCEXCL)
        assert rig.events[opening + 2][0] == "guard"
        assert rig.events[opening + 2][2] is True
        assert opening < handshake
    robot.close()


@pytest.mark.parametrize("change", [
    lambda data: data.pop(JOINTS[0]),
    lambda data: data.update(unknown=data[JOINTS[0]]),
    lambda data: data[JOINTS[0]].update(id=9),
    lambda data: data[JOINTS[0]].update(id=True),
    lambda data: data[JOINTS[0]].update(drive_mode=1),
    lambda data: data[JOINTS[0]].update(range_min=-1),
    lambda data: data[JOINTS[0]].update(range_min=3900),
    lambda data: data[JOINTS[0]].update(range_max=4096),
    lambda data: data[JOINTS[0]].update(homing_offset=2048),
    lambda data: data[JOINTS[0]].update(extra=1),
    lambda data: data[WHEELS[0]].update(id=1),
])
def test_bad_local_calibration_rejected_before_open(rig, change):
    change(rig.data)
    with pytest.raises(SafetyError):
        rig.make()
    assert not rig.events


def test_duplicate_calibration_key_rejected(rig, monkeypatch):
    monkeypatch.setattr(backend.Path, "open", lambda *a, **kw: io.StringIO('{"x":1,"x":2}'))
    with pytest.raises(SafetyError, match="Duplicate"):
        rig.make()
    assert not rig.events


@pytest.mark.parametrize("field,value", [
    ("homing_offset", 1), ("range_min", 101), ("range_max", 3899), ("drive_mode", 1),
])
def test_motor_calibration_mismatch_closes_without_restoration(rig, field, value):
    robot = rig.make()
    setattr(robot.bus2.calibration[BUS2[0]], field, value)
    with pytest.raises(BackendError, match="calibration differs"):
        robot.connect()
    assert not writes(rig.events)
    assert all(not bus.is_connected for bus in rig.buses)
    with pytest.raises(SafetyError, match="reconnect"):
        robot.connect()


@pytest.mark.parametrize("bus_index", [0, 1])
def test_failed_handshake_closes_even_partially_connected_bus(rig, bus_index):
    robot = rig.make()
    rig.buses[bus_index].handshake_failure = True
    with pytest.raises(BackendError, match="handshake failed"):
        robot.connect()
    assert not writes(rig.events)
    for bus in rig.buses[:bus_index + 1]:
        assert not bus.is_connected and not bus.port_handler.ser.is_open


def test_exclusive_failure_releases_serial_before_sdk_open_flag(rig, monkeypatch):
    robot = rig.make()

    def fail(*args):
        raise OSError("exclusive failed")

    monkeypatch.setattr(backend.fcntl, "ioctl", fail)
    with pytest.raises(BackendError, match="exclusive failed"):
        robot.connect()
    assert not robot.bus1.port_handler.ser.is_open
    assert not any(event[0] == "handshake" for event in rig.events)


@pytest.mark.parametrize("name,mode", [(BUS1[0], 1), (WHEELS[0], 0)])
def test_wrong_operating_mode_rejected_without_writes(rig, name, mode):
    robot = rig.make()
    bus = robot.bus1 if name in BUS1 else robot.bus2
    bus.regs["Operating_Mode"][name] = mode
    with pytest.raises(BackendError, match="Operating_Mode"):
        robot.connect()
    assert not writes(rig.events)
    assert all(not bus.is_connected for bus in rig.buses)


@pytest.mark.parametrize("bad", [99, 3901, -1, float("nan"), None])
def test_raw_feedback_is_never_clipped_or_fabricated(rig, bad):
    robot = rig.make()
    robot.connect()
    robot.bus1.regs["Present_Position"][JOINTS[0]] = bad
    with pytest.raises(BackendError):
        robot.read()
    assert not writes(rig.events)
    robot.close()


def test_missing_feedback_rejected(rig):
    robot = rig.make()
    robot.connect()
    del robot.bus2.regs["Present_Velocity"][WHEELS[0]]
    with pytest.raises(BackendError, match="Incomplete"):
        robot.read()
    robot.close()


@pytest.mark.parametrize("velocity", [(0, 0, .4), (.1, 0, 0), (0, -.1, 0), (.03, -.07, -.2)])
def test_signed_wheel_kinematics_round_trip_in_si(rig, velocity):
    robot = rig.make(allow_motion=True)
    robot.connect()
    robot.enable()
    robot.apply({}, velocity)
    raw = robot.bus2.regs["Goal_Velocity"]
    robot.bus2.regs["Present_Velocity"].update(raw)
    assert robot.read().base_velocity == pytest.approx(velocity, abs=.001)
    if velocity[0] == velocity[1] == 0:
        assert raw[WHEELS[0]] == round(.4 * .125 / .05 * 4096 / math.tau)
    robot.close()


def test_enable_preloads_all_goals_before_any_torque(rig):
    robot = rig.make(allow_motion=True)
    robot.connect()
    robot.bus1.regs["Present_Position"][BUS1[0]] = 1234
    robot.enable()
    operations = writes(rig.events)
    assert [event[2] for event in operations[:3]] == [
        "Goal_Position", "Goal_Position", "Goal_Velocity",
    ]
    assert operations[0][3][BUS1[0]] == 1234
    assert operations[2][3] == dict.fromkeys(WHEELS, 0)
    assert len(operations[3:]) == 17
    assert all(event[2] == "Torque_Enable" for event in operations[3:])
    robot.close()


@pytest.mark.parametrize("torque", [1, 2, -1, None])
def test_first_enable_requires_all_torque_off(rig, torque):
    robot = rig.make(allow_motion=True)
    robot.connect()
    robot.bus2.regs["Torque_Enable"][WHEELS[-1]] = torque
    with pytest.raises(BackendError, match="Torque_Enable"):
        robot.enable()
    assert not writes(rig.events)
    robot.close()


def test_enable_rechecks_calibration_and_mode(rig):
    robot = rig.make(allow_motion=True)
    robot.connect()
    robot.bus1.regs["Operating_Mode"][BUS1[0]] = 1
    with pytest.raises(BackendError, match="Operating_Mode"):
        robot.enable()
    assert not writes(rig.events)
    robot.close()


def test_pose_change_during_preload_prevents_torque(rig):
    robot = rig.make(allow_motion=True)
    robot.connect()

    def move_pose(action, register, values):
        if action == "write" and register == "Goal_Position":
            robot.bus1.regs["Present_Position"][BUS1[0]] += 1

    robot.bus1.failure = move_pose
    with pytest.raises(BackendError, match="Pose changed"):
        robot.enable()
    assert not writes(rig.events, "Torque_Enable")
    robot.close()


def test_preload_loss_prevents_torque(rig, monkeypatch):
    robot = rig.make(allow_motion=True)
    robot.connect()
    monkeypatch.setattr(robot.bus1, "sync_write", lambda *args, **kwargs: None)
    with pytest.raises(BackendError, match="preload"):
        robot.enable()
    assert not writes(rig.events, "Torque_Enable")
    with pytest.raises(BackendError, match="stop goals were not accepted"):
        robot.close()
    assert all(not bus.is_connected for bus in rig.buses)


def test_first_write_failure_still_triggers_cleanup(rig):
    robot = rig.make(allow_motion=True)
    robot.connect()
    failed = False

    def fail_once(action, register, values):
        nonlocal failed
        if action == "write" and not failed:
            failed = True
            raise OSError("partial first write")

    robot.bus1.failure = fail_once
    with pytest.raises(BackendError, match="partial first write"):
        robot.enable()
    assert writes(rig.events, "Goal_Velocity")[-1][3] == dict.fromkeys(WHEELS, 0)
    assert {event[1] for event in writes(rig.events, "Goal_Position")} == set(robot._ports)
    assert not writes(rig.events, "Torque_Enable")
    with pytest.raises(SafetyError, match="faulted"):
        robot.enable()
    robot.close()


def test_stop_uses_fresh_hold_and_is_idempotent(rig):
    robot = rig.make(allow_motion=True)
    robot.connect()
    robot.enable()
    robot.apply({BUS1[0]: 50}, (.1, 0, 0))
    robot.bus1.regs["Present_Position"][BUS1[0]] = 1700
    robot.stop()
    assert robot.bus1.regs["Goal_Position"][BUS1[0]] == 1700
    before = len(rig.events)
    robot.stop()
    assert len(rig.events) == before
    robot.enable()
    robot.close()
    assert all(value == 1 for bus in rig.buses for value in bus.regs["Torque_Enable"].values())


@pytest.mark.parametrize("operation", ["stop", "expiry"])
def test_dropped_zero_write_is_retried_and_latches_fault(rig, monkeypatch, operation):
    robot = rig.make(allow_motion=True)
    robot.connect()
    robot.enable()
    robot.apply({}, (.01, 0, 0))
    original = robot.bus2.sync_write
    dropped = []

    def drop_once(register, values, **kwargs):
        if register == "Goal_Velocity" and not any(values.values()) and not dropped:
            dropped.append(True)
            return
        original(register, values, **kwargs)

    monkeypatch.setattr(robot.bus2, "sync_write", drop_once)
    with pytest.raises(BackendError, match="stop goals were not accepted"):
        if operation == "stop":
            robot.stop()
        else:
            robot.apply({}, (0., 0., 0.))
    assert dropped
    assert all(robot.bus2.regs["Goal_Velocity"][name] == 0 for name in WHEELS)
    assert robot._faulted and not robot._enabled
    with pytest.raises(SafetyError, match="faulted"):
        robot.enable()
    robot.close()


def test_persistent_dropped_zero_cannot_mark_stopped(rig, monkeypatch):
    robot = rig.make(allow_motion=True)
    robot.connect()
    robot.enable()
    robot.apply({}, (.01, 0, 0))
    original = robot.bus2.sync_write
    attempts = []

    def drop_zero(register, values, **kwargs):
        if register == "Goal_Velocity" and not any(values.values()):
            attempts.append(True)
            return
        original(register, values, **kwargs)

    with monkeypatch.context() as patch:
        patch.setattr(robot.bus2, "sync_write", drop_zero)
        with pytest.raises(BackendError, match="stop goals were not accepted"):
            robot.stop()
        assert len(attempts) == 2
        assert not robot._stopped and robot._faulted
        with pytest.raises(BackendError):
            robot.stop()
        assert len(attempts) == 4
    robot.close()


def test_dropped_hold_write_retries_without_claiming_stop(rig, monkeypatch):
    robot = rig.make(allow_motion=True)
    robot.connect()
    robot.enable()
    robot.apply({BUS1[0]: 5.}, (0., 0., 0.))
    original = robot.bus1.sync_write
    dropped = []

    def drop_once(register, values, **kwargs):
        if register == "Goal_Position" and not dropped:
            dropped.append(True)
            return
        original(register, values, **kwargs)

    monkeypatch.setattr(robot.bus1, "sync_write", drop_once)
    with pytest.raises(BackendError, match="stop goals were not accepted"):
        robot.stop()
    assert robot.bus1.regs["Goal_Position"][BUS1[0]] == 2000
    assert robot._faulted and not robot._stopped
    robot.close()


def test_controller_expiry_cannot_complete_after_dropped_stop(rig, monkeypatch):
    robot = rig.make(allow_motion=True)
    now = [0.]
    controller = Controller(
        robot, Limits(allow_base=True), writable=True, clock=lambda: now[0])
    controller.connect()
    controller.enable()
    controller.move_base(controller.session_id, "expiry", .01, 0., 0., .2)
    now[0] = .05
    controller.tick()
    original = robot.bus2.sync_write
    dropped = []

    def drop_once(register, values, **kwargs):
        if register == "Goal_Velocity" and not any(values.values()) and not dropped:
            dropped.append(True)
            return
        original(register, values, **kwargs)

    monkeypatch.setattr(robot.bus2, "sync_write", drop_once)
    now[0] = .21
    controller.tick()
    assert dropped and controller.mode == "fault" and not controller.session_id
    assert controller.last_result["request_id"] == "expiry"
    assert controller.last_result["outcome"] == "failed"
    assert all(robot.bus2.regs["Goal_Velocity"][name] == 0 for name in WHEELS)
    controller.close()


def test_stop_attempts_wheels_and_both_joint_buses_despite_failures(rig):
    robot = rig.make(allow_motion=True)
    robot.connect()
    robot.enable()
    rig.events.clear()

    def fail_wheels(action, register, values):
        if action == "write" and register == "Goal_Velocity":
            raise OSError("wheel write failed")

    def fail_left(action, register, values):
        if action == "read" and register == "Present_Position":
            raise OSError("left feedback failed")

    robot.bus2.failure = fail_wheels
    robot.bus1.failure = fail_left
    with pytest.raises(BackendError) as caught:
        robot.stop()
    assert len(caught.value.failures) == 2
    assert "wheel write failed" in str(caught.value)
    assert "left feedback failed" in str(caught.value)
    assert writes(rig.events, "Goal_Velocity")
    holds = writes(rig.events, "Goal_Position")
    assert len(holds) == 1 and holds[0][1] == robot.bus2.port
    with pytest.raises(BackendError):
        robot.close()
    assert all(not bus.port_handler.ser.is_open for bus in rig.buses)
    robot.close()


def test_failed_torque_write_never_unloads_arms_and_cleanup_errors_preserved(rig):
    robot = rig.make(allow_motion=True)
    robot.connect()

    def fail(action, register, values):
        if action == "write" and register == "Torque_Enable":
            raise OSError("partial torque write")
        if action == "write" and register == "Goal_Velocity" and robot._faulted:
            raise OSError("cleanup write failed")

    robot.bus2.failure = fail
    with pytest.raises(BackendError) as caught:
        robot.enable()
    assert caught.value.__cause__ is not None
    assert "partial torque write" in str(caught.value)
    assert "cleanup write failed" in str(caught.value)
    assert all(value == 1 for value in robot.bus1.regs["Torque_Enable"].values())
    with pytest.raises(BackendError):
        robot.close()
    assert all(not bus.is_connected for bus in rig.buses)


def test_serial_exception_busy_latch_does_not_block_safety_cleanup(rig):
    from scservo_sdk.protocol_packet_handler import protocol_packet_handler
    from scservo_sdk.scservo_def import COMM_PORT_BUSY

    robot = rig.make(allow_motion=True)
    robot.connect()
    robot.enable()
    failed = False

    def fail_once(action, register, values):
        nonlocal failed
        if action == "write" and not failed:
            failed = True
            handler = robot.bus2.port_handler
            handler.clearPort = lambda: None

            def failed_write(packet):
                raise OSError("serial write failed")

            handler.writePort = failed_write
            packet_handler = protocol_packet_handler()
            try:
                packet_handler.txPacket(handler, [0, 0, 254, 2, 5, 0])
            except OSError:
                assert handler.is_using
                assert packet_handler.txPacket(
                    handler, [0, 0, 254, 2, 5, 0]
                ) == COMM_PORT_BUSY
                raise

    robot.bus2.failure = fail_once
    rig.events.clear()
    with pytest.raises(BackendError, match="serial write failed"):
        robot.apply({}, (.1, 0, 0))
    assert writes(rig.events, "Goal_Velocity")[-1][3] == dict.fromkeys(WHEELS, 0)
    assert writes(rig.events, "Goal_Position")[-1][1] == robot.bus2.port
    assert not robot.bus2.port_handler.is_using
    robot.close()


def test_disconnect_failure_falls_back_to_serial_close_and_attempts_other_bus(rig):
    robot = rig.make()
    robot.connect()
    robot.bus2.disconnect_failure = True
    with pytest.raises(BackendError, match="disconnect failed"):
        robot.close()
    assert all(not bus.is_connected and not bus.port_handler.ser.is_open for bus in rig.buses)
    assert not writes(rig.events)


@pytest.mark.parametrize("joints,velocity", [
    ({"unknown": 1}, (0, 0, 0)),
    ({JOINTS[0]: 101}, (0, 0, 0)),
    ({"left_arm_gripper": -1}, (0, 0, 0)),
    ({JOINTS[0]: float("nan")}, (0, 0, 0)),
    ({}, (0, float("inf"), 0)),
    ({}, (0, 0)),
    ({}, (100, 0, 0)),
])
def test_invalid_commands_rejected_before_any_write(rig, joints, velocity):
    robot = rig.make(allow_motion=True)
    robot.connect()
    robot.enable()
    before = len(rig.events)
    with pytest.raises(SafetyError):
        robot.apply(joints, velocity)
    assert len(rig.events) == before
    robot.close()


def test_real_guard_rejects_busy_port_and_same_device_aliases(monkeypatch):
    monkeypatch.setattr(
        backend.os, "stat", lambda p: SimpleNamespace(st_mode=backend.stat.S_IFCHR, st_rdev=7),
    )
    result = SimpleNamespace(returncode=0, stdout="999999", stderr="fake:")
    monkeypatch.setattr(backend.subprocess, "run", lambda *a, **kw: result)
    with pytest.raises(SafetyError, match="already in use"):
        backend._check_ports(("fake1", "fake2"))
    result.returncode, result.stdout, result.stderr = 1, "", ""
    with pytest.raises(SafetyError, match="same device"):
        backend._check_ports(("fake1", "fake2"))


def test_real_guard_rejects_own_process_on_initial_check(monkeypatch):
    monkeypatch.setattr(
        backend.os, "stat", lambda p: SimpleNamespace(st_mode=backend.stat.S_IFCHR, st_rdev=7),
    )
    result = SimpleNamespace(returncode=0, stdout=str(backend.os.getpid()), stderr="fake:")
    monkeypatch.setattr(backend.subprocess, "run", lambda *a, **kw: result)
    with pytest.raises(SafetyError, match="already in use"):
        backend._check_ports(("fake1",))
    backend._check_ports(("fake1",), allow_self=True)


@pytest.mark.parametrize("returncode,stderr", [(2, "failed"), (1, "permission denied")])
def test_real_guard_fails_closed_on_fuser_error(monkeypatch, returncode, stderr):
    monkeypatch.setattr(
        backend.os, "stat", lambda p: SimpleNamespace(st_mode=backend.stat.S_IFCHR, st_rdev=7),
    )
    monkeypatch.setattr(
        backend.subprocess, "run",
        lambda *a, **kw: SimpleNamespace(returncode=returncode, stdout="", stderr=stderr),
    )
    with pytest.raises(SafetyError, match="Cannot establish"):
        backend._check_ports(("fake1",))


def test_duplicate_paths_rejected_before_open(rig):
    with pytest.raises(SafetyError, match="same device"):
        FeetechBackend("not-read.json", "fake1", "./fake1")
    assert not rig.events


def test_partial_serial_open_failure_releases_descriptor(rig):
    robot = rig.make()

    class FailedOpen(FakeSerial):
        def open(self):
            super().open()
            raise OSError("failed after opening serial")

    robot._serial_factory = lambda **kw: FailedOpen(rig.events, **kw)
    with pytest.raises(BackendError, match="failed after opening serial"):
        robot.connect()
    assert not robot.bus1.port_handler.ser.is_open
    assert not any(event[0] == "handshake" for event in rig.events)


def test_post_open_ownership_race_fails_before_handshake(rig):
    robot = rig.make()

    def guard(ports, *, allow_self=False):
        if allow_self:
            raise SafetyError("teleop raced with open")

    robot._port_guard = guard
    with pytest.raises(BackendError, match="teleop raced"):
        robot.connect()
    assert not robot.bus1.port_handler.ser.is_open
    assert not any(event[0] == "handshake" for event in rig.events)


def test_read_failure_stops_owned_actuators_and_never_reuses_stale_pose(rig):
    robot = rig.make(allow_motion=True)
    robot.connect()
    robot.enable()
    robot.apply({BUS1[0]: 90}, (.1, 0, 0))
    robot.read()
    robot.bus1.regs["Present_Position"][BUS1[0]] = 4000
    robot.bus2.regs["Present_Position"][BUS2[0]] = 1500
    rig.events.clear()
    with pytest.raises(BackendError, match="outside calibrated"):
        robot.read()
    assert not [
        event for event in writes(rig.events, "Goal_Position") if event[1] == robot.bus1.port
    ]
    assert robot.bus2.regs["Goal_Position"][BUS2[0]] == 1500
    assert all(robot.bus2.regs["Goal_Velocity"][name] == 0 for name in WHEELS)
    with pytest.raises(BackendError):
        robot.close()
    assert all(not bus.is_connected for bus in rig.buses)


def test_enable_rechecks_hardware_calibration(rig):
    robot = rig.make(allow_motion=True)
    robot.connect()
    robot.bus1.calibration[BUS1[0]].homing_offset = 1
    with pytest.raises(BackendError, match="calibration differs"):
        robot.enable()
    assert not writes(rig.events)
    robot.close()


def test_partial_connect_and_cleanup_failure_both_reported(rig):
    robot = rig.make()
    robot.bus2.handshake_failure = True
    robot.bus1.disconnect_failure = True
    with pytest.raises(BackendError) as caught:
        robot.connect()
    assert "handshake failed" in str(caught.value)
    assert "disconnect failed" in str(caught.value)
    assert all(not bus.port_handler.ser.is_open for bus in rig.buses)


def test_stop_clears_busy_latch_between_independent_bus2_operations(rig):
    robot = rig.make(allow_motion=True)
    robot.connect()
    robot.enable()

    def fail_wheel_write(action, register, values):
        if action == "write" and register == "Goal_Velocity":
            robot.bus2.port_handler.is_using = True
            raise OSError("wheel transport failed")

    robot.bus2.failure = fail_wheel_write
    rig.events.clear()
    with pytest.raises(BackendError, match="wheel transport failed"):
        robot.stop()
    assert {event[1] for event in writes(rig.events, "Goal_Position")} == set(robot._ports)
    robot.bus2.failure = None
    robot.close()


@pytest.mark.parametrize("radii", [
    {"wheel_radius": 0}, {"base_radius": -1}, {"wheel_radius": float("nan")},
    {"base_radius": float("inf")},
])
def test_invalid_geometry_rejected_before_open(rig, radii):
    with pytest.raises(SafetyError, match="radii"):
        rig.make(**radii)
    assert not rig.events


def test_installed_fuser_with_pseudoterminal():
    # Exercise the actual Ubuntu CLI parser and occupancy behavior, not a mocked
    # subprocess. This terminal has no robot attached and receives no writes.
    import os
    master, slave = os.openpty()
    try:
        port = os.ttyname(slave)
        with pytest.raises(SafetyError, match="already in use"):
            backend._check_ports((port,))
        backend._check_ports((port,), allow_self=True)
        os.close(slave)
        slave = None
        backend._check_ports((port,))
    finally:
        if slave is not None:
            os.close(slave)
        os.close(master)


@pytest.mark.parametrize("raw", [95, 4000])
def test_base_scope_reports_out_of_range_arms_without_writing_them(rig, raw):
    robot = rig.make(scope="base", allow_motion=True)
    robot.bus1.regs["Present_Position"][JOINTS[0]] = raw
    before = [copy.deepcopy(b.regs) for b in rig.buses]
    robot.connect()
    observation = robot.read()
    assert observation.joints == {}
    assert robot.joint_diagnostics[JOINTS[0]]["raw"] == raw
    assert not robot.joint_diagnostics[JOINTS[0]]["within_calibration"]
    robot.enable()
    assert all(robot.bus2.regs["Torque_Enable"][n] == 1 for n in WHEELS)
    robot.apply({}, (-.01, 0., 0.))
    assert any(robot.bus2.regs["Goal_Velocity"][n] for n in WHEELS)
    with pytest.raises(SafetyError, match="base-only"):
        robot.apply({JOINTS[0]: 0}, (0., 0., 0.))
    robot.stop()
    assert all(robot.bus2.regs["Goal_Velocity"][n] == 0 for n in WHEELS)
    assert all(robot.bus2.regs["Torque_Enable"][n] == 0 for n in WHEELS)
    robot.read()
    robot.enable()
    robot.close()
    assert all(set(event[3]) <= set(WHEELS) for event in writes(rig.events))
    assert not writes(rig.events, "Goal_Position")
    for bus, initial in zip(rig.buses, before):
        for reg in bus.regs:
            for name in bus.motors:
                if name in JOINTS:
                    assert bus.regs[reg][name] == initial[reg][name]


def test_base_scope_readonly_never_writes_even_with_joint_outlier(rig):
    robot = rig.make(scope="base")
    robot.bus1.regs["Present_Position"][JOINTS[0]] = 4000
    robot.connect()
    robot.read()
    with pytest.raises(SafetyError):
        robot.enable()
    robot.close()
    assert not writes(rig.events)


@pytest.mark.parametrize("name", [JOINTS[0], JOINTS[6], WHEELS[0]])
def test_base_scope_rejects_preexisting_torque_without_unloading_arms(rig, name):
    robot = rig.make(scope="base", allow_motion=True)
    bus = robot.bus1 if name in BUS1 else robot.bus2
    bus.regs["Torque_Enable"][name] = 1
    robot.connect()
    with pytest.raises(BackendError, match="torque|Torque"):
        robot.enable()
    robot.close()
    assert not writes(rig.events)


@pytest.mark.parametrize("problem", ["velocity_missing", "arm_torque", "wheel_mode"])
def test_base_scope_runtime_fault_stops_only_wheels(rig, problem):
    robot = rig.make(scope="base", allow_motion=True)
    robot.connect()
    robot.enable()
    robot.apply({}, (-.01, 0., 0.))
    if problem == "velocity_missing":
        del robot.bus2.regs["Present_Velocity"][WHEELS[0]]
    elif problem == "arm_torque":
        robot.bus1.regs["Torque_Enable"][JOINTS[0]] = 1
    else:
        robot.bus2.regs["Operating_Mode"][WHEELS[0]] = 0
    with pytest.raises(BackendError):
        robot.read()
    assert robot._faulted
    robot.close()
    assert all(robot.bus2.regs["Torque_Enable"][n] == 0 for n in WHEELS)
    assert all(set(e[3]) <= set(WHEELS) for e in writes(rig.events))


def test_base_controller_session_expiry_stop_and_joint_rejection(rig):
    robot = rig.make(scope="base", allow_motion=True)
    robot.bus1.regs["Present_Position"][JOINTS[0]] = 4000
    now = [0.]
    c = Controller(robot, Limits(allow_base=True), writable=True, clock=lambda: now[0])
    c.connect()
    session = c.enable()
    with pytest.raises(SafetyError, match="base-only"):
        c.move_joints(session, "arm", [JOINTS[0]], [0.], 1.)
    with pytest.raises(SafetyError, match="base-only"):
        c.execute_taught_path(session, "path", [], [], [])
    with pytest.raises(SafetyError, match="commissioning"):
        c.start_navigation(session, "nav", 10.)
    with pytest.raises(SafetyError, match="limits"):
        c.move_base(session, "fast", .1, 0., 0., .2)
    c.move_base(session, "backward", -.01, 0., 0., .2)
    for t in [.05, .10, .15, .21]:
        now[0] = t
        c.tick()
    assert c.last_result["outcome"] == "completed"
    assert all(robot.bus2.regs["Goal_Velocity"][n] == 0 for n in WHEELS)
    assert c.status()["control_scope"] == "base"
    assert not c.status()["joint_commands_allowed"]
    c.stop()
    with pytest.raises(SafetyError, match="stale session"):
        c.move_base(session, "stale", -.01, 0., 0., .2)
    c.enable()
    now[0] += .3
    c.tick()
    assert c.mode == "fault"
    assert all(robot.bus2.regs["Torque_Enable"][n] == 0 for n in WHEELS)
    c.close()
    assert all(set(e[3]) <= set(WHEELS) for e in writes(rig.events))


def test_base_scope_dropped_stop_faults_and_disables_wheels(rig, monkeypatch):
    robot = rig.make(scope="base", allow_motion=True)
    robot.connect()
    robot.enable()
    robot.apply({}, (.01, 0., 0.))
    original = robot.bus2.sync_write
    def drop_zero(register, values, **kwargs):
        if register == "Goal_Velocity" and not any(values.values()):
            return
        original(register, values, **kwargs)
    monkeypatch.setattr(robot.bus2, "sync_write", drop_zero)
    with pytest.raises(BackendError):
        robot.stop()
    assert robot._faulted
    assert all(robot.bus2.regs["Torque_Enable"][n] == 0 for n in WHEELS)
    monkeypatch.setattr(robot.bus2, "sync_write", original)
    robot.close()
    assert all(set(e[3]) <= set(WHEELS) for e in writes(rig.events))


@pytest.mark.parametrize("joint", ["left_arm_wrist_flex", "head_motor_1", "left_arm_gripper"])
def test_selective_moves_requested_joint_without_enabling_other_motors(rig, joint):
    robot = rig.make(scope="selective", allow_motion=True)
    robot.bus1.regs["Present_Position"]["left_arm_elbow_flex"] = 4000
    now = [0.]
    c = Controller(robot, Limits(allow_base=True), writable=True, clock=lambda: now[0])
    c.connect()
    session = c.enable()
    assert not writes(rig.events), "Session enable must not turn on all motors"
    goal = c.observation.joints[joint] + 2.
    c.move_joints(session, "lift", [joint], [goal], 1.)
    for i in range(1, 23):
        now[0] = i * .05
        c.tick()
        robot.bus1.regs["Present_Position"][joint] = robot.bus1.regs["Goal_Position"][joint]
    assert c.mode == "enabled", c.fault
    assert c.last_result["outcome"] == "completed"
    assert all(set(e[3]) <= {joint} for e in writes(rig.events))
    assert robot.joint_diagnostics["left_arm_elbow_flex"]["raw"] == 4000
    c.stop()
    c.enable()
    c.close()
    assert all(set(e[3]) <= {joint} for e in writes(rig.events))
    assert robot.bus1.regs["Torque_Enable"][joint] == 1


@pytest.mark.parametrize("raw", [99, 3901, 3920])
def test_selective_even_small_joint_outlier_rejected_without_blocking_base(rig, raw):
    robot = rig.make(scope="selective", allow_motion=True)
    elbow = "left_arm_elbow_flex"
    robot.bus1.regs["Present_Position"][elbow] = raw
    now = [0.]
    c = Controller(robot, Limits(allow_base=True), writable=True, clock=lambda: now[0])
    c.connect()
    session = c.enable()
    with pytest.raises(SafetyError, match="Joint unavailable"):
        robot.check_joint_targets([elbow])
    with pytest.raises(SafetyError):
        c.move_joints(session, "bad_joint", [elbow], [89.], 1.)
    assert c.mode == "enabled" and not writes(rig.events)
    c.move_base(session, "base", -.01, 0., 0., .2)
    for t in [.05, .10, .15, .21]:
        now[0] = t
        c.tick()
    assert c.last_result["outcome"] == "completed", c.fault
    c.stop()
    c.close()
    assert all(set(e[3]) <= set(WHEELS) for e in writes(rig.events))
    assert all(robot.bus2.regs["Torque_Enable"][n] == 0 for n in WHEELS)


def test_selective_checks_all_joint_preloads_before_any_write(rig):
    robot = rig.make(scope="selective", allow_motion=True)
    robot.connect()
    robot.enable()
    robot.bus2.regs["Present_Position"]["right_arm_shoulder_lift"] = 4000
    with pytest.raises(BackendError):
        robot.apply({"left_arm_shoulder_lift": 2., "right_arm_shoulder_lift": 2.}, (0., 0., 0.))
    assert not writes(rig.events)
    robot.close()


def test_selective_active_joint_fault_stops_wheels_and_reports_failure(rig):
    robot = rig.make(scope="selective", allow_motion=True)
    joint = "left_arm_shoulder_lift"
    robot.connect()
    robot.enable()
    robot.apply({joint: 2.}, (0., 0., 0.))
    robot.apply({}, (.01, 0., 0.))
    robot.bus1.regs["Present_Position"][joint] = 4000
    with pytest.raises(BackendError):
        robot.read()
    assert robot._faulted
    assert all(robot.bus2.regs["Torque_Enable"][n] == 0 for n in WHEELS)
    with pytest.raises(BackendError):
        robot.close()
    assert all(set(e[3]) <= {joint, *WHEELS} for e in writes(rig.events))


def test_selective_readonly_reports_true_outliers_without_writes(rig):
    robot = rig.make(scope="selective")
    robot.bus1.regs["Present_Position"][JOINTS[0]] = 4000
    robot.connect()
    assert robot.read().joints[JOINTS[0]] > 100.
    with pytest.raises(SafetyError):
        robot.enable()
    robot.close()
    assert not writes(rig.events)


@pytest.mark.parametrize('joint,raw,target', [
    ('left_arm_shoulder_lift', 95, -98.),
    ('left_arm_shoulder_lift', 92, -98.),
    ('head_motor_2', 3903, 98.),
    ('head_motor_2', 3908, 98.),
    ('left_arm_gripper', 95, 2.),
    ('left_arm_gripper', 3908, 98.),
])
def test_authorized_feedback_margin_warns_and_targets_stay_in_calibration(rig, joint, raw, target):
    robot = rig.make(scope='selective', allow_motion=True, feedback_tolerance_counts=8)
    robot.bus1.regs['Present_Position'][joint] = raw
    now = [0.]
    c = Controller(robot, Limits(allow_base=True, joint_min=-100., joint_max=100.),
                   writable=True, clock=lambda: now[0])
    c.connect()
    measured = c.observation.joints[joint]
    warning = next(w for w in c.status()['calibration_warnings'] if w['joint'] == joint)
    assert warning['raw'] == raw and warning['within_feedback_tolerance']
    assert warning['outside_counts'] in (3, 5, 8)
    session = c.enable()
    assert not writes(rig.events)
    c.move_joints(session, 'recover', [joint], [target], 1.)
    # The observed value and session anchor are not overwritten by a bounded goal.
    assert c.observation.joints[joint] == measured and c.anchor[joint] == measured
    for i in range(1, 23):
        now[0] = i * .05
        c.tick()
        robot.bus1.regs['Present_Position'][joint] = robot.bus1.regs['Goal_Position'][joint]
    assert c.mode == 'enabled', c.fault
    assert c.last_result['outcome'] == 'completed'
    c.stop()
    c.close()
    goals = [e[3][joint] for e in writes(rig.events, 'Goal_Position')]
    assert abs(goals[0] - raw) <= 8
    assert all(100 <= v <= 3900 for v in goals)
    assert all(set(e[3]) <= {joint} for e in writes(rig.events))


@pytest.mark.parametrize('raw', [91, 3909, 4000])
def test_feedback_margin_never_admits_larger_outlier(rig, raw):
    robot = rig.make(scope='selective', allow_motion=True, feedback_tolerance_counts=8)
    robot.bus1.regs['Present_Position'][JOINTS[0]] = raw
    robot.connect()
    robot.enable()
    assert not robot.joint_diagnostics[JOINTS[0]]['motion_eligible']
    with pytest.raises(SafetyError):
        robot.check_joint_targets([JOINTS[0]])
    with pytest.raises(SafetyError):
        robot.apply({JOINTS[0]: 99.}, (0., 0., 0.))
    assert not writes(rig.events)
    robot.close()


@pytest.mark.parametrize('margin', [-1, 9, 100, True, 1.5, '8'])
def test_invalid_feedback_margin_rejected_before_hardware(rig, margin):
    with pytest.raises(SafetyError, match='tolerance'):
        rig.make(scope='selective', feedback_tolerance_counts=margin)
    assert not rig.events


def test_margin_does_not_allow_targets_outside_calibration(rig):
    robot = rig.make(scope='selective', allow_motion=True, feedback_tolerance_counts=8)
    robot.bus1.regs['Present_Position'][JOINTS[0]] = 95
    c = Controller(robot, Limits(joint_min=-100., joint_max=100.), writable=True)
    c.connect()
    session = c.enable()
    with pytest.raises(SafetyError, match='Target outside'):
        c.move_joints(session, 'outwards', [JOINTS[0]], [-101.], 1.)
    assert not writes(rig.events)
    c.close()


def test_pose_change_during_tolerant_preload_still_prevents_enable(rig):
    robot = rig.make(scope='selective', allow_motion=True, feedback_tolerance_counts=8)
    joint = JOINTS[0]
    robot.bus1.regs['Present_Position'][joint] = 95
    robot.connect()
    robot.enable()
    def move(action, register, values):
        if action == 'write' and register == 'Goal_Position':
            robot.bus1.regs['Present_Position'][joint] = 94
    robot.bus1.failure = move
    with pytest.raises(BackendError, match='Pose changed'):
        robot.apply({joint: -98.}, (0., 0., 0.))
    assert not writes(rig.events, 'Torque_Enable')
    robot.close()


def test_readonly_torque_diagnostics_never_write(rig):
    b=rig.make(scope='selective',allow_motion=False)
    b.connect()
    b.bus2.regs['Torque_Enable']['right_arm_elbow_flex']=1
    b.read()
    assert b.joint_diagnostics['right_arm_elbow_flex']['torque_enabled']==1
    assert not writes(rig.events)
    b.close()
    assert not writes(rig.events)


def test_prepare_right_hold_excludes_gripper_left_and_wheels(rig):
    from xlerobot_bridge.model import RIGHT
    b=rig.make(scope='selective',allow_motion=True)
    b.connect();b.enable();b.prepare_right_hold()
    for event in writes(rig.events):
        assert set(event[3]) <= set(RIGHT[:-1])
        assert event[2] in ('Goal_Position','Torque_Enable')
    assert b._owned_joints==set(RIGHT[:-1])
    b.stop()
    assert all(b.bus2.regs['Torque_Enable'][n]==1 for n in RIGHT[:-1])


def test_adopt_settled_right_torque_reads_only(rig):
    b=rig.make(scope='selective',allow_motion=True,adopt_right_hold=True)
    n='right_arm_elbow_flex'
    b.bus2.regs['Torque_Enable'][n]=1
    b.bus2.regs['Goal_Position'][n]=2000
    b.connect();b.read()
    assert b._owned_joints=={n}
    b.close()
    assert not writes(rig.events)


def test_adoption_rejects_unsettled_goal_and_other_actuators(rig):
    b=rig.make(scope='selective',allow_motion=True,adopt_right_hold=True)
    b.bus2.regs['Torque_Enable']['right_arm_elbow_flex']=1
    with pytest.raises(SafetyError,match='not settled'): b.connect()
    assert not writes(rig.events)


def test_diagnostic_read_failure_does_not_retry_stop(rig):
    b=rig.make(scope='selective',allow_motion=True)
    b.connect();b.enable();b.prepare_right_hold();b.stop()
    before=len(writes(rig.events))
    b.bus2.failure=lambda *args: (_ for _ in ()).throw(OSError('lost serial'))
    with pytest.raises(OSError): b.read_diagnostics_observation()
    assert len(writes(rig.events))==before


def test_single_wrist_preserves_excluded_boundary_elbow_and_all_other_registers(rig):
    name='right_arm_wrist_roll';excluded='right_arm_elbow_flex'
    b=rig.make(scope='selective',allow_motion=True,single_joint=name,feedback_tolerance_counts=8)
    b.bus2.regs['Torque_Enable'][excluded]=1
    b.bus2.regs['Present_Position'][excluded]=3950
    b.bus2.regs['Goal_Position'][excluded]=3900
    b.connect();b.read();b.enable()
    target=2048
    normalized=200*(target+.25-100)/3800-100
    b.apply({name:normalized},(0,0,0));b.stop()
    assert writes(rig.events)
    assert all(set(e[3])=={name} for e in writes(rig.events))
    assert b.bus2.regs['Goal_Position'][excluded]==3900
    assert b.bus2.regs['Torque_Enable'][excluded]==1
    b.close()


def test_single_joint_rejects_other_motor_base_and_large_target_before_write(rig):
    b=rig.make(scope='selective',allow_motion=True,single_joint='right_arm_wrist_roll')
    b.connect();b.read();b.enable()
    for joints,velocity in [({'right_arm_elbow_flex':0.},(0,0,0)),
                            ({'right_arm_wrist_roll':0.},(.001,0,0)),
                            ({'right_arm_wrist_roll':50.},(0,0,0))]:
        with pytest.raises(SafetyError):b.apply(joints,velocity)
    with pytest.raises(SafetyError):b.prepare_right_hold()
    assert not writes(rig.events)


def test_agent_all_joint_groups_reuse_selected_writes_and_existing_torque(rig):
    b=rig.make(scope='selective',allow_motion=True,agent_control=True)
    b.bus2.regs['Torque_Enable']['right_arm_elbow_flex']=1
    b.bus2.regs['Present_Position']['right_arm_elbow_flex']=3950
    b.connect();b.read();b.enable()
    assert not writes(rig.events)
    targets={'left_arm_shoulder_pan':1.,'right_arm_shoulder_pan':1.,'head_motor_1':1.,
             'left_arm_gripper':51.,'right_arm_gripper':51.}
    b.apply(targets,(0,0,0));b.read();b.stop()
    assert all(set(e[3])<=set(targets) for e in writes(rig.events))
    assert b.bus2.regs['Torque_Enable']['right_arm_elbow_flex']==1
    before=len(writes(rig.events));b.enable()
    with pytest.raises(SafetyError):b.apply({'right_arm_elbow_flex':0.},(0,0,0))
    assert len(writes(rig.events))==before
    b.close()


def test_agent_base_uses_existing_timed_velocity_path_and_preserves_arms(rig):
    b=rig.make(scope='selective',allow_motion=True,agent_control=True)
    b.bus1.regs['Torque_Enable']['left_arm_shoulder_lift']=1
    b.connect();b.read();b.enable()
    b.apply({},(.01,0,0));b.read()
    assert all(b.bus2.regs['Torque_Enable'][n]==1 for n in WHEELS)
    b.stop()
    assert all(b.bus2.regs['Torque_Enable'][n]==0 for n in WHEELS)
    assert all(b.bus2.regs['Goal_Velocity'][n]==0 for n in WHEELS)
    assert all(set(e[3])<=set(WHEELS) for e in writes(rig.events))
    b.enable();b.apply({},(0,.01,0));b.stop();b.close()
