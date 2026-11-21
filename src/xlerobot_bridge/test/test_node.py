"""ROS API tests use an isolated domain and only test-local fake hardware."""

import json
from pathlib import Path

import pytest
import rclpy
from rclpy.clock import ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_srvs.srv import SetBool, Trigger
import yaml

from xlerobot_bridge import camera, node
from fake_backend import FakeBackend
from xlerobot_bridge.control import Controller, Limits
from xlerobot_bridge.model import SafetyError
from xlerobot_interfaces.srv import MoveBase, MoveJoints


CONFIG = Path(__file__).resolve().parents[1] / "config"


@pytest.fixture
def ros():
    rclpy.init(args=[])
    yield
    if rclpy.ok():
        rclpy.shutdown()


@pytest.fixture
def bridge(ros):
    controller = Controller(FakeBackend(), Limits(allow_base=True), writable=True)
    bridge = node.BridgeNode(controller, CONFIG / "sunnyxlerobot.yaml", "real")
    yield bridge
    bridge.destroy_node()


def test_spec_status_enable_stop_callbacks(bridge):
    spec = yaml.safe_load(bridge.get_spec(Trigger.Request(), Trigger.Response()).message)
    assert spec["type"] == "sim" and spec["runtime"]["mode"] == "real"
    assert spec["runtime"]["simulated"] is True and "prompts" in spec
    response = bridge.enable(SetBool.Request(data=True), SetBool.Response())
    assert response.success and json.loads(response.message)["session_id"]
    status = json.loads(bridge.get_status(Trigger.Request(), Trigger.Response()).message)
    assert status["simulated"] is True and status["runtime_mode"] == "real"
    assert status["state"] == "enabled" and len(status["joints_normalized"]) == 14
    invalid = bridge.move_joints(MoveJoints.Request(
        session_id=status["session_id"], request_id="bad",
        names=["head_motor_1"], positions=[float("nan")], duration_sec=.5,
    ), MoveJoints.Response())
    assert not invalid.accepted
    accepted = bridge.move_base(MoveBase.Request(
        session_id=status["session_id"], request_id="base", x_m_s=.01, duration_sec=.2,
    ), MoveBase.Response())
    assert accepted.accepted and "NOT completed" in accepted.message
    assert bridge.stop(Trigger.Request(), Trigger.Response()).success
    assert not bridge.controller.session_id
    assert bridge.controller.last_result["outcome"] == "cancelled"


def test_ros_services_types_and_actual_client(bridge):
    client_node = Node("xlerobot_test_client")
    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    executor.add_node(client_node)
    try:
        services = dict(bridge.get_service_names_and_types())
        assert services["/xlerobot/move_joints"] == ["xlerobot_interfaces/srv/MoveJoints"]
        client = client_node.create_client(Trigger, "/xlerobot/get_robot_spec")
        assert client.wait_for_service(timeout_sec=5)
        future = client.call_async(Trigger.Request())
        executor.spin_until_future_complete(future, timeout_sec=5)
        assert future.done() and future.result().success
        assert yaml.safe_load(future.result().message)["runtime"]["simulated"]
    finally:
        executor.shutdown()
        client_node.destroy_node()


def test_use_sim_time_cannot_freeze_control_watchdog(bridge):
    assert bridge.set_parameters([Parameter("use_sim_time", value=True)])[0].successful
    assert bridge.timer.clock.clock_type == ClockType.STEADY_TIME
    bridge.tick()  # Zero ROS time must not break fresh telemetry or the steady watchdog.


def test_duplicate_writer_refuses_before_connect(bridge):
    controller = Controller(FakeBackend(), Limits(), writable=True)
    with pytest.raises(OSError):
        node.BridgeNode(controller, CONFIG / "sunnyxlerobot.yaml", "real")
    assert controller.mode == "closed"
    assert not controller.backend._connected
    assert bridge.controller.mode == "disabled"


def test_partial_construction_closes_backend_and_releases_lock(ros, monkeypatch):
    original = node.BridgeNode.create_service
    controller = Controller(FakeBackend(), Limits(), writable=True)

    def fail_service(self, srv_type, srv_name, *args, **kwargs):
        if srv_name == "get_status":
            raise RuntimeError("service creation failed")
        return original(self, srv_type, srv_name, *args, **kwargs)

    with monkeypatch.context() as patch:
        patch.setattr(node.BridgeNode, "create_service", fail_service)
        with pytest.raises(RuntimeError, match="service creation"):
            node.BridgeNode(controller, CONFIG / "sunnyxlerobot.yaml", "real")
    assert node.BridgeNode.create_service is original
    assert controller.mode == "closed" and not controller.backend._connected
    replacement = node.BridgeNode(
        Controller(FakeBackend(), Limits()), CONFIG / "sunnyxlerobot.yaml", "readonly")
    replacement.destroy_node()


def test_fault_is_reported_not_cleared(bridge):
    bridge.controller.trip("fake feedback failure")
    assert bridge.get_status(Trigger.Request(), Trigger.Response()).success
    assert bridge.stop(Trigger.Request(), Trigger.Response()).success
    assert not bridge.enable(SetBool.Request(data=True), SetBool.Response()).success
    assert bridge.controller.mode == "fault"


def test_readonly_fake_reports_simulation_and_refuses_enable(ros):
    controller = Controller(FakeBackend(), Limits(), writable=False)
    bridge = node.BridgeNode(controller, CONFIG / "sunnyxlerobot.yaml", "readonly")
    try:
        spec = yaml.safe_load(bridge.get_spec(Trigger.Request(), Trigger.Response()).message)
        status = json.loads(bridge.get_status(Trigger.Request(), Trigger.Response()).message)
        assert spec["type"] == "sim"
        assert spec["runtime"]["mode"] == status["runtime_mode"] == "readonly"
        assert spec["runtime"]["simulated"] is True
        assert status["simulated"] is True
        assert not bridge.enable(SetBool.Request(data=True), SetBool.Response()).success
        assert controller.mode == "disabled"
        assert not controller.backend._enabled
    finally:
        bridge.destroy_node()


@pytest.mark.parametrize("mode,arm", [
    ("real", False), ("real", True), ("readonly", True),
    ("mock", False), ("mock", True), ("bad", False),
])
def test_local_gates_fail_without_opening_any_bus(mode, arm):
    with pytest.raises(SafetyError):
        node.load_config(CONFIG / "robot.yaml", mode, arm)


def test_public_templates_never_approve_motion():
    for name in ('robot.yaml', 'robot_control.yaml', 'robot_base.yaml'):
        data = yaml.safe_load((CONFIG / name).read_text())
        assert data['real_hardware_approved'] is False
        assert data['calibration_sha256'] == 'REPLACE_WITH_YOUR_CALIBRATION_SHA256'
        with pytest.raises(SafetyError, match='Real actuation requires'):
            node.load_config(CONFIG / name, 'real', True)


def test_cli_explicit_args_keep_first_option(monkeypatch):
    def parsed_config(path, mode, arm):
        assert mode == "real", "First --mode was lost"
        raise SafetyError("parsed real")

    with monkeypatch.context() as patch:
        patch.setattr(node, "load_config", parsed_config)
        with pytest.raises(SafetyError, match="parsed real"):
            node.main(["--mode", "real"])


def test_camera_node_readonly_parameters_and_cleanup(ros, monkeypatch):
    class Group:
        closed = False

        def __init__(self, configs):
            self.configs = configs

        def close(self):
            self.closed = True

    monkeypatch.setattr(camera, "CameraGroup", Group)
    cam = camera.CameraNode()
    group = cam._cameras
    try:
        assert len(group.configs) == 3
        assert cam._image_publishers["head"].topic_name == "/camera/head/image_raw"
        result = cam.set_parameters([Parameter("head.fps", value=30.)])
        assert not result[0].successful
    finally:
        cam.destroy_node()
    assert group.closed


def test_camera_partial_construction_closes_group(ros, monkeypatch):
    groups = []

    class Group:
        closed = False

        def __init__(self, configs):
            groups.append(self)

        def close(self):
            self.closed = True

    def fail_timer(*args, **kwargs):
        raise RuntimeError("timer creation failed")

    monkeypatch.setattr(camera, "CameraGroup", Group)
    monkeypatch.setattr(camera.CameraNode, "create_timer", fail_timer)
    with pytest.raises(RuntimeError, match="timer creation"):
        camera.CameraNode()
    assert groups[0].closed


def test_feedback_topics_stop_publishing_velocity_after_fault(bridge):
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
    from geometry_msgs.msg import TwistStamped
    import time

    observer = Node("telemetry_test_observer")
    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    executor.add_node(observer)
    velocities, diagnostics = [], []
    observer.create_subscription(TwistStamped, "/xlerobot/base/velocity", velocities.append, 10)
    observer.create_subscription(DiagnosticArray, "/diagnostics", diagnostics.append, 10)
    try:
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and not (velocities and diagnostics):
            executor.spin_once(timeout_sec=.05)
        assert velocities and diagnostics
        assert velocities[-1].header.frame_id == "base_link"
        assert diagnostics[-1].status[0].level == DiagnosticStatus.WARN
        bridge.controller.trip("injected serial failure")
        # Drain samples already queued before the fault.
        for _ in range(10):
            executor.spin_once(timeout_sec=.02)
        count = len(velocities)
        bridge.publish_diagnostics()
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.05)
            if diagnostics[-1].status[0].level == DiagnosticStatus.ERROR:
                break
        assert len(velocities) == count
        assert diagnostics[-1].status[0].level == DiagnosticStatus.ERROR
        assert diagnostics[-1].status[0].message == "injected serial failure"
    finally:
        executor.shutdown()
        observer.destroy_node()


def test_startup_feedback_fault_keeps_diagnostics_available(ros):
    class BadFeedback(FakeBackend):
        def read(self):
            raise SafetyError("Position outside calibrated range")

    backend = BadFeedback()
    controller = Controller(backend, Limits(), writable=False)
    bridge = node.BridgeNode(controller, CONFIG / "sunnyxlerobot.yaml", "readonly")
    try:
        assert not backend._connected
        response = bridge.get_status(Trigger.Request(), Trigger.Response())
        assert response.success  # RPC success is independent of the latched robot fault.
        status = json.loads(response.message)
        assert status["state"] == "fault"
        assert "outside calibrated range" in status["fault"]
        assert bridge.get_spec(Trigger.Request(), Trigger.Response()).success
        assert not bridge.enable(SetBool.Request(data=True), SetBool.Response()).success
        bridge.tick()
        bridge.publish_diagnostics()
    finally:
        bridge.destroy_node()


def test_base_template_retains_bounded_base_profile():
    data = yaml.safe_load((CONFIG / 'robot_base.yaml').read_text())
    limits = Limits(**data['limits'])
    assert data['control_scope'] == 'base' and limits.allow_base
    assert limits.max_linear_speed == .03 and limits.max_base_duration == 1.
    assert data['real_hardware_approved'] is False


# The transport fixture never opens real serial ports.
from test_backend import rig, writes


def test_base_services_enable_move_complete_stop_with_arm_outlier(ros, rig):
    from xlerobot_bridge.model import JOINTS, WHEELS
    from xlerobot_interfaces.srv import MoveBase, MoveJoints
    robot = rig.make(scope="base", allow_motion=True)
    robot.bus1.regs["Present_Position"][JOINTS[0]] = 4000
    now = [0.]
    controller = Controller(robot, Limits(allow_base=True), writable=True, clock=lambda: now[0])
    bridge = node.BridgeNode(controller, CONFIG / "sunnyxlerobot.yaml", "real")
    try:
        spec = yaml.safe_load(bridge.get_spec(Trigger.Request(), Trigger.Response()).message)
        assert spec["runtime"]["control_scope"] == "base"
        assert spec["runtime"]["base_commands_allowed"]
        assert not spec["runtime"]["joint_commands_allowed"]
        enabled = bridge.enable(SetBool.Request(data=True), SetBool.Response())
        assert enabled.success, enabled.message
        session = json.loads(enabled.message)["session_id"]
        rejected = bridge.move_joints(MoveJoints.Request(
            session_id=session, request_id="joint", names=[JOINTS[0]],
            positions=[0.], duration_sec=1.), MoveJoints.Response())
        assert not rejected.accepted
        accepted = bridge.move_base(MoveBase.Request(
            session_id=session, request_id="reverse", x_m_s=-.01,
            y_m_s=0., yaw_rad_s=0., duration_sec=.2), MoveBase.Response())
        assert accepted.accepted, accepted.message
        for t in [.05, .10, .15, .21]:
            now[0] = t
            bridge.tick()
        status = json.loads(bridge.get_status(Trigger.Request(), Trigger.Response()).message)
        assert status["last_result"]["outcome"] == "completed"
        assert status["uncontrolled_joint_diagnostics"][JOINTS[0]]["raw"] == 4000
        stopped = bridge.stop(Trigger.Request(), Trigger.Response())
        assert stopped.success and "wheel torque OFF" in stopped.message
        assert all(robot.bus2.regs["Torque_Enable"][n] == 0 for n in WHEELS)
    finally:
        bridge.destroy_node()
    assert all(set(e[3]) <= set(WHEELS) for e in writes(rig.events))


def test_selective_ros_services_report_scope_and_move_only_requested_motor(ros, rig):
    from xlerobot_bridge.model import WHEELS
    from xlerobot_interfaces.srv import MoveJoints
    robot = rig.make(scope="selective", allow_motion=True)
    robot.bus1.regs["Present_Position"]["left_arm_shoulder_lift"] = 99
    now = [0.]
    controller = Controller(robot, Limits(allow_base=True), writable=True, clock=lambda: now[0])
    bridge = node.BridgeNode(controller, CONFIG / "sunnyxlerobot.yaml", "real")
    try:
        spec = yaml.safe_load(bridge.get_spec(Trigger.Request(), Trigger.Response()).message)
        assert spec["runtime"]["control_scope"] == "selective"
        assert spec["runtime"]["joint_commands_allowed"]
        enabled = bridge.enable(SetBool.Request(data=True), SetBool.Response())
        assert enabled.success, enabled.message
        assert not writes(rig.events)
        session = json.loads(enabled.message)["session_id"]
        joint = "head_motor_1"
        result = bridge.move_joints(MoveJoints.Request(
            session_id=session, request_id="head", names=[joint],
            positions=[2.], duration_sec=1.), MoveJoints.Response())
        assert result.accepted
        for i in range(1, 23):
            now[0] = i * .05
            bridge.tick()
            robot.bus1.regs["Present_Position"][joint] = robot.bus1.regs["Goal_Position"][joint]
        status = json.loads(bridge.get_status(Trigger.Request(), Trigger.Response()).message)
        assert status["last_result"]["outcome"] == "completed", status
        assert status["joint_diagnostics"]["left_arm_shoulder_lift"]["raw"] == 99
        assert bridge.stop(Trigger.Request(), Trigger.Response()).success
    finally:
        bridge.destroy_node()
    assert all(set(e[3]) <= {joint} for e in writes(rig.events))


def test_small_calibration_deviation_is_ros_warning_not_fault(ros, rig):
    robot = rig.make(scope='selective', allow_motion=True, feedback_tolerance_counts=8)
    robot.bus1.regs['Present_Position']['left_arm_shoulder_lift'] = 95
    controller = Controller(robot, Limits(joint_min=-100., joint_max=100.), writable=True)
    bridge = node.BridgeNode(controller, CONFIG / 'sunnyxlerobot.yaml', 'real')
    try:
        result = bridge.get_status(Trigger.Request(), Trigger.Response())
        status = json.loads(result.message)
        assert result.success and status['state'] == 'disabled' and not status['fault']
        assert status['feedback_tolerance_counts'] == 8
        assert status['calibration_warnings'][0]['raw'] == 95
        spec = yaml.safe_load(bridge.get_spec(Trigger.Request(), Trigger.Response()).message)
        assert spec['runtime']['feedback_tolerance_counts'] == 8
        assert bridge.enable(SetBool.Request(data=True), SetBool.Response()).success
        assert not writes(rig.events)
        bridge.publish_diagnostics()
    finally:
        bridge.destroy_node()


def test_fault_status_and_stop_rpc_are_successful_without_reset(bridge):
    bridge.controller.trip('tracking failure')
    response=bridge.get_status(Trigger.Request(),Trigger.Response())
    assert response.success and json.loads(response.message)['fault']=='tracking failure'
    response=bridge.stop(Trigger.Request(),Trigger.Response())
    assert response.success and bridge.controller.mode=='fault'
    assert bridge.controller.last_stop['success']


def test_setbool_disable_acknowledges_stop_with_latched_fault(bridge):
    bridge.controller.trip('tracking failure')
    response=bridge.enable(SetBool.Request(data=False),SetBool.Response())
    assert response.success and bridge.controller.mode=='fault'
