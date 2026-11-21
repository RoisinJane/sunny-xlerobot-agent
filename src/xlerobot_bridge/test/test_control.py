"""Deterministic clocks and in-memory backend only."""

from dataclasses import replace

import pytest

from fake_backend import FakeBackend
from xlerobot_bridge.control import Controller, Limits
from xlerobot_bridge.model import SafetyError


class Clock:
    def __init__(self):
        self.now = 0.

    def __call__(self):
        return self.now

    def advance(self, seconds=.05):
        self.now += seconds


@pytest.fixture
def rig():
    clock = Clock()
    backend = FakeBackend()
    controller = Controller(backend, Limits(allow_base=True), writable=True, clock=clock)
    controller.connect()
    controller.enable()
    yield controller, backend, clock
    controller.close()


def goal(controller, request="head", **kwargs):
    values = dict(session_id=controller.session_id, request_id=request,
                  names=["head_motor_1"], positions=[1.], duration=.4)
    values.update(kwargs)
    controller.move_joints(**values)


def test_joint_completion_and_envelope(rig):
    c, b, clock = rig
    goal(c)
    assert c.last_result["outcome"] == "running"
    with pytest.raises(SafetyError, match="active"):
        goal(c, "overlap")
    for _ in range(12):
        clock.advance()
        c.tick()
    assert c.last_result == {
        "request_id": "head", "outcome": "completed",
        "message": "Joint feedback within normalized tolerance",
    }
    assert b.read().joints["head_motor_1"] == 1.
    with pytest.raises(SafetyError, match="Duplicate"):
        goal(c)
    with pytest.raises(SafetyError, match="envelope"):
        goal(c, "chain", positions=[5.5], duration=2.)


@pytest.mark.parametrize("kwargs", [
    {"positions": [float("nan")]}, {"positions": [float("inf")]},
    {"positions": [True]}, {"positions": ["1"]}, {"positions": [91.]},
    {"positions": [6.]}, {"duration": .1}, {"duration": 6.},
    {"duration": True}, {"duration": float("nan")},
    {"names": []}, {"names": ["bad"]}, {"names": [["head_motor_1"]]},
    {"names": ["head_motor_1", "head_motor_1"], "positions": [1., 1.]},
    {"positions": []}, {"positions": None}, {"names": None},
    {"request_id": ""}, {"request_id": "x" * 81}, {"request_id": "é"},
    {"request_id": "with space"}, {"session_id": "old"},
    {"positions": [4.], "duration": .2},
    {"names": ["left_arm_gripper"], "positions": [-1.]},
])
def test_invalid_joint_requests(rig, kwargs):
    c, b, _ = rig
    with pytest.raises(SafetyError):
        goal(c, **kwargs)
    assert c.active is None
    assert not c.used_ids
    assert b.read().joints["head_motor_1"] == 0


@pytest.mark.parametrize("values", [
    (.04, 0., 0., .2), (.025, .025, 0., .2), (0., 0., .11, .2),
    (0., 0., 0., .01), (0., 0., 0., 2.), (float("nan"), 0., 0., .2),
    (True, 0., 0., .2), ("0", 0., 0., .2),
])
def test_invalid_base_requests(rig, values):
    c, _, _ = rig
    with pytest.raises(SafetyError):
        c.move_base(c.session_id, "base", *values)
    assert c.active is None


def test_base_zero_on_expiry_and_session_revocation(rig):
    c, b, clock = rig
    session = c.session_id
    c.move_base(session, "base", .01, 0., 0., .2)
    clock.advance()
    c.tick()
    assert b.read().base_velocity == (.01, 0., 0.)
    for _ in range(5):
        clock.advance()
        c.tick()
    assert b.read().base_velocity == (0., 0., 0.)
    assert c.last_result["outcome"] == "completed"
    c.stop()
    assert c.session_id == ""
    c.enable()
    assert c.session_id != session
    with pytest.raises(SafetyError):
        c.move_base(session, "stale", .01, 0., 0., .2)
    with pytest.raises(SafetyError, match="Duplicate"):
        c.move_base(c.session_id, "base", .01, 0., 0., .2)


@pytest.mark.parametrize("kind", ["base", "joints"])
def test_loop_stall_faults_and_zeros(rig, kind):
    c, b, clock = rig
    if kind == "base":
        c.move_base(c.session_id, "request", .01, 0., 0., .5)
    else:
        goal(c)
    clock.advance()
    c.tick()
    clock.advance(.3)
    c.tick()
    assert c.mode == "fault" and c.session_id == ""
    assert c.last_result["outcome"] == "failed"
    assert b.read().base_velocity == (0., 0., 0.)
    with pytest.raises(SafetyError):
        c.enable()
    c.stop()
    assert c.mode == "fault"


@pytest.mark.parametrize("operation", ["read", "apply", "combined"])
def test_io_deadline_fault_and_zero(rig, monkeypatch, operation):
    c, b, clock = rig
    c.move_base(c.session_id, "slow", .01, 0., 0., 1.)
    read, apply = b.read, b.apply

    def slow_read():
        clock.advance(.3 if operation == "read" else .15)
        return read()

    def slow_apply(*args):
        apply(*args)
        clock.advance(.3 if operation == "apply" else .15)

    if operation in ("read", "combined"):
        monkeypatch.setattr(b, "read", slow_read)
    if operation in ("apply", "combined"):
        monkeypatch.setattr(b, "apply", slow_apply)
    clock.advance()
    c.tick()
    assert c.mode == "fault"
    assert "deadline" in c.fault
    assert read().base_velocity == (0., 0., 0.)
    assert c.last_result["outcome"] == "failed"


def test_write_crossing_base_expiry_zeros_immediately(rig, monkeypatch):
    c, b, clock = rig
    c.move_base(c.session_id, "cross", .01, 0., 0., .2)
    apply = b.apply

    def slow_apply(joints, velocity):
        apply(joints, velocity)
        if any(velocity):
            clock.advance(.16)

    monkeypatch.setattr(b, "apply", slow_apply)
    clock.advance()
    c.tick()
    assert b.read().base_velocity == (0., 0., 0.)
    assert c.last_result["outcome"] == "completed"


def test_request_read_cannot_refresh_stale_command(rig, monkeypatch):
    c, b, clock = rig
    read = b.read

    def slow_read():
        clock.advance(.3)
        return read()

    monkeypatch.setattr(b, "read", slow_read)
    with pytest.raises(SafetyError, match="deadline"):
        goal(c)
    assert c.mode == "fault" and c.active is None and not c.used_ids


@pytest.mark.parametrize("operation", ["read", "enable"])
def test_enable_deadline_faults_without_session(rig, monkeypatch, operation):
    c, b, clock = rig
    c.stop()
    original = getattr(b, operation)

    def slow_operation():
        result = original()
        clock.advance(.3)
        return result

    monkeypatch.setattr(b, operation, slow_operation)
    with pytest.raises(SafetyError, match="deadline"):
        c.enable()
    assert c.mode == "fault" and not c.session_id and not b._enabled


def test_idle_disarm_and_readonly(rig):
    c, _, clock = rig
    c.limits = replace(c.limits, idle_timeout=.1)
    for _ in range(3):
        clock.advance()
        c.tick()
    assert c.mode == "disabled" and c.session_id == ""
    c.writable = False
    with pytest.raises(SafetyError):
        c.enable()


def test_base_disabled(rig):
    c, _, _ = rig
    c.limits = Limits()
    with pytest.raises(SafetyError, match="Base motion is disabled"):
        c.move_base(c.session_id, "base", .01, 0., 0., .2)


def test_tracking_error_latches(rig):
    c, b, clock = rig
    goal(c)
    clock.advance()
    c.tick()
    b._joints["head_motor_1"] = -20.
    clock.advance()
    c.tick()
    assert c.mode == "fault" and "tracking" in c.fault


def test_expired_joint_never_writes_again(rig, monkeypatch):
    c, b, clock = rig
    goal(c)
    clock.advance(1.5)
    c.last_tick = clock()
    monkeypatch.setattr(b, "apply", lambda *args: pytest.fail("Expired command wrote goals"))
    c.tick()
    assert c.mode == "fault" and "expired" in c.fault


def test_bad_feedback_and_stop_failure(rig, monkeypatch):
    c, b, clock = rig
    b._joints.pop("head_motor_1")

    def fail_stop():
        raise OSError("stop failed")

    with monkeypatch.context() as patch:
        patch.setattr(b, "stop", fail_stop)
        clock.advance()
        c.tick()
        assert c.mode == "fault" and "stop failed" in c.fault
        assert c.session_id == ""


@pytest.mark.parametrize("values", [
    {"allow_base": 1}, {"joint_min": -101}, {"joint_max": 101},
    {"joint_min": 90, "joint_max": -90}, {"gripper_min": -1},
    {"max_joint_speed": 11}, {"max_linear_speed": float("nan")},
    {"loop_timeout": 0}, {"idle_timeout": True}, {"max_joint_duration": .1},
])
def test_limits_fail_closed(values):
    with pytest.raises(SafetyError):
        Limits(**values)


def test_fault_keeps_reading_without_applying_or_repeated_stop(rig):
    c,b,clock=rig
    c.trip('tracking failure')
    calls=[]
    original=b.read
    b.read=lambda: calls.append('read') or original()
    b.stop=lambda: calls.append('stop')
    b.apply=lambda *args: calls.append('apply')
    clock.advance()
    c.tick()
    assert calls==['read']
    assert c.observed_at==clock.now and c.mode=='fault' and not c.session_id
    b.read=lambda: (_ for _ in ()).throw(OSError('unplugged'))
    clock.advance();c.tick()
    assert c.feedback_error=='unplugged'
    assert c.observed_at < clock.now
    assert c.fault=='tracking failure'


def test_single_joint_filters_idle_quantization_but_stops_sustained_base_motion(rig):
    c,b,clock=rig
    c.stop();b.single_joint='right_arm_wrist_roll';c._base_samples.clear()
    for yaw in (.010226,-.010226,.0,.010226,-.010226):
        b._velocity=(0,0,yaw);clock.advance();c.tick()
    c.enable()
    assert c.mode=='enabled'
    for _ in range(5):
        b._velocity=(0,0,.025);clock.advance();c.tick()
    assert c.mode=='fault' and 'Base moved' in c.fault
