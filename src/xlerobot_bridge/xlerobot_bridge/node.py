"""ROS services for short, gated commands. Run --help before commissioning."""

import argparse
from dataclasses import asdict, replace
import fcntl
import hashlib
import json
import os
from pathlib import Path
import stat
import sys

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
import yaml

from xlerobot_interfaces.srv import MoveBase, MoveJoints
from .backend import FeetechBackend
from .control import Controller, IO_ERRORS, Limits
from .model import SafetyError


def load_config(path, mode, arm_real):
    if mode not in ("readonly", "real"):
        raise SafetyError("Invalid runtime mode")
    with Path(path).open(encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    expected = {
        "robot_id", "calibration_path", "calibration_sha256", "port1", "port2",
        "real_hardware_approved", "wheel_radius", "base_radius", "limits",
    }
    optional = {"control_scope", "feedback_tolerance_counts"}
    if (not isinstance(data, dict) or not expected <= set(data)
            or set(data) - expected - optional):
        raise SafetyError("Runtime config keys must match the installed robot.yaml")
    if data.get("control_scope", "all") not in ("all", "base", "selective"):
        raise SafetyError("Invalid configured control scope")
    margin = data.get("feedback_tolerance_counts", 0)
    if type(margin) is not int or not 0 <= margin <= 8:
        raise SafetyError("Feedback tolerance must be an integer in 0..8 encoder counts")
    if margin and data.get("control_scope", "all") != "selective":
        raise SafetyError("Feedback tolerance requires selective scope")
    if data["robot_id"] != "sunny_xlerobot_v1":
        raise SafetyError("Wrong robot_id")
    if type(data["real_hardware_approved"]) is not bool:
        raise SafetyError("real_hardware_approved must be boolean")
    if not isinstance(data["limits"], dict) or set(data["limits"]) != set(asdict(Limits())):
        raise SafetyError("Limits must specify exactly all fields in robot.yaml")
    limits = Limits(**data["limits"])
    if mode != "real" and arm_real:
        raise SafetyError("--arm-real is valid only with --mode real")
    if mode == "real" and not (arm_real and data["real_hardware_approved"]):
        raise SafetyError(
            "Real actuation requires local reviewed real_hardware_approved: true AND --arm-real. "
            "Use readonly first; no motor was opened."
        )
    path = Path(data["calibration_path"])
    if path.name != f"{data['robot_id']}.json":
        raise SafetyError("Calibration filename does not match robot_id")
    if hashlib.sha256(path.read_bytes()).hexdigest() != data["calibration_sha256"]:
        raise SafetyError("Calibration hash differs; review the file, never auto-restore it")
    for key in ("port1", "port2"):
        if not isinstance(data[key], str) or not data[key].startswith("/dev/serial/by-id/"):
            raise SafetyError("Use verified stable serial by-id paths")
    return data, limits


class BridgeNode(Node):
    def __init__(self, controller, spec_path, runtime_mode):
        super().__init__("xlerobot_bridge", namespace="/xlerobot")
        self.controller = controller
        self.runtime_mode = runtime_mode
        self._lock = None
        try:
            # Do not silently run duplicate controllers.
            lock_dir = Path(__file__).resolve().parents[3] / ".runtime"
            lock_dir.mkdir(mode=0o700, exist_ok=True)
            if (lock_dir.is_symlink() or lock_dir.stat().st_uid != os.getuid()
                    or stat.S_IMODE(lock_dir.stat().st_mode) != 0o700):
                raise SafetyError("Invalid controller lock directory")
            key = hashlib.sha256(
                (os.environ.get("ROS_DOMAIN_ID", "0") + self.get_namespace()).encode()
            ).hexdigest()
            fd = os.open(lock_dir / f"{key}.lock",
                         os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
            self._lock = os.fdopen(fd, "a")
            fcntl.flock(self._lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.spec = yaml.safe_load(Path(spec_path).read_text(encoding="utf-8"))
            if not isinstance(self.spec, dict) or "prompts" not in self.spec:
                raise SafetyError("Robot specification missing prompts")
            try:
                controller.connect()
            except SafetyError as exc:
                # Controller.connect already latches the fault and closes buses.
                # Keep introspection available so the MCP client can diagnose it.
                self.get_logger().error(f"Hardware unavailable; diagnostics only: {exc}")
            self.publisher = self.create_publisher(String, "state", QoSProfile(depth=1))
            self.velocity_publisher = self.create_publisher(
                TwistStamped, "base/velocity", QoSProfile(depth=1))
            self.diagnostics_publisher = self.create_publisher(
                DiagnosticArray, "/diagnostics", QoSProfile(depth=1))
            self.create_service(Trigger, "get_status", self.get_status)
            self.create_service(Trigger, "get_robot_spec", self.get_spec)
            self.create_service(Trigger, "stop", self.stop)
            self.create_service(Trigger, "get_motor_diagnostics", self.get_motor_diagnostics)
            self.create_service(Trigger, "prepare_right_hold", self.prepare_right_hold)
            self.create_service(SetBool, "enable", self.enable)
            self.create_service(MoveJoints, "move_joints", self.move_joints)
            self.create_service(MoveBase, "move_base", self.move_base)
            self.diagnostics_timer = self.create_timer(
                1., self.publish_diagnostics, clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.timer = self.create_timer(
                .05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.previous_fault = ""
            self.get_logger().info(
                f"{runtime_mode}: simulated={controller.backend.simulated}; "
                "motion DISABLED. Fetch get_robot_spec, then get_status."
            )
        finally:
            if not hasattr(self, "timer"):
                try:
                    controller.close()
                finally:
                    if self._lock:
                        self._lock.close()
                        self._lock = None
                    super().destroy_node()

    def get_status(self, request, response):
        response.success = True  # RPC succeeded; robot fault remains in the payload.
        response.message = json.dumps(
            {"runtime_mode": self.runtime_mode, **self.controller.status()}, allow_nan=False
        )
        return response

    def get_motor_diagnostics(self, request, response):
        try:
            if self.controller.mode == "enabled" or self.controller.active is not None:
                raise SafetyError("Register audit requires stopped controller")
            values = self.controller.backend.motor_diagnostics()
            response.success = True
            response.message = json.dumps(values, allow_nan=False)
        except IO_ERRORS as exc:
            response.success = False
            response.message = str(exc)
        return response

    def prepare_right_hold(self, request, response):
        try:
            response.message = json.dumps(self.controller.prepare_right_hold())
            response.success = True
        except IO_ERRORS as exc:
            response.success = False
            response.message = str(exc)
        return response

    def get_spec(self, request, response):
        response.success = True
        spec = dict(self.spec)
        spec["type"] = "sim" if self.controller.backend.simulated else "real"
        spec["runtime"] = {
            "feedback_tolerance_counts": getattr(self.controller.backend, "feedback_tolerance_counts", 0),
            "control_scope": getattr(self.controller.backend, "scope", "all"),
            "joint_commands_allowed": self.controller.writable and bool(self.controller.controlled_joints),
            "mode": self.runtime_mode, "simulated": self.controller.backend.simulated,
            "state": self.controller.mode, "namespace": self.get_namespace(),
            "limits": asdict(self.controller.limits),
            "ros_distro": os.environ.get("ROS_DISTRO", "unknown"),
            "motion_writable": self.controller.writable,
            "base_commands_allowed": self.controller.writable and self.controller.limits.allow_base,
        }
        response.message = yaml.safe_dump(spec, sort_keys=False, allow_unicode=True)
        return response

    def stop(self, request, response):
        try:
            self.controller.stop()
            response.success = True
            response.message = (
                ("Stopped; session revoked; fault remains latched: " + self.controller.fault) if self.controller.fault else (
                    "Stopped; session revoked; wheel torque OFF; arms/head untouched."
                    if not self.controller.controlled_joints else
                    "Stopped; owned wheels disabled; owned joints held; other motors untouched."
                    if getattr(self.controller.backend, "scope", "all") == "selective" else
                    "Stopped; session revoked. Torque is NOT unloaded.")
            )
        except SafetyError as exc:
            response.success = False
            response.message = str(exc)
            self.get_logger().error(response.message)
        return response

    def enable(self, request, response):
        try:
            if request.data:
                session = self.controller.enable()
                response.message = json.dumps({"session_id": session})
            else:
                self.controller.stop("disabled by operator")
                response.message = ("Disabled; session revoked; wheel torque OFF; arms/head untouched."
                                    if not self.controller.controlled_joints else
                                    "Disabled; owned wheels disabled; owned joints held; other motors untouched."
                                    if getattr(self.controller.backend, "scope", "all") == "selective" else
                                    "Disabled; session revoked. Torque is NOT unloaded.")
            response.success = not self.controller.fault if request.data else True
        except SafetyError as exc:
            response.success = False
            response.message = str(exc)
            self.get_logger().warning(f"Enable rejected: {exc}")
        return response

    def move_joints(self, request, response):
        try:
            self.controller.move_joints(
                request.session_id, request.request_id, list(request.names),
                list(request.positions), request.duration_sec,
            )
            response.accepted = True
            response.message = "Accepted, NOT completed. Poll get_status.last_result."
        except SafetyError as exc:
            response.accepted = False
            response.message = str(exc)
            self.get_logger().warning(f"Joint command rejected: {exc}")
        return response

    def move_base(self, request, response):
        try:
            self.controller.move_base(
                request.session_id, request.request_id, request.x_m_s,
                request.y_m_s, request.yaw_rad_s, request.duration_sec,
            )
            response.accepted = True
            response.message = "Accepted, NOT completed. Poll get_status.last_result."
        except SafetyError as exc:
            response.accepted = False
            response.message = str(exc)
            self.get_logger().warning(f"Base command rejected: {exc}")
        return response

    def tick(self):
        self.controller.tick()
        status = self.controller.status()
        status["runtime_mode"] = self.runtime_mode
        self.publisher.publish(String(data=json.dumps(status, allow_nan=False)))
        # Never turn stale feedback into a new velocity sample on a fault.
        age = status["feedback_age_sec"]
        if (status["state"] in ("disabled", "enabled") and age is not None
                and age <= self.controller.limits.loop_timeout):
            velocity = TwistStamped()
            # Stamp this fresh publication; ROS time may be zero before /clock.
            velocity.header.stamp = self.get_clock().now().to_msg()
            velocity.header.frame_id = "base_link"
            velocity.twist.linear.x, velocity.twist.linear.y, velocity.twist.angular.z = (
                float(value) for value in status["base_velocity_si"])
            self.velocity_publisher.publish(velocity)
        if self.controller.fault and self.controller.fault != self.previous_fault:
            self.get_logger().error(self.controller.fault)
            self.previous_fault = self.controller.fault

    def publish_diagnostics(self):
        status = self.controller.status()
        age = status["feedback_age_sec"]
        diagnostic = DiagnosticStatus(
            name=f"{self.get_namespace()}/bridge", hardware_id="sunny_xlerobot_v1")
        if status["fault"]:
            diagnostic.level = DiagnosticStatus.ERROR
            diagnostic.message = status["fault"]
        elif age is None or age > self.controller.limits.loop_timeout:
            diagnostic.level = DiagnosticStatus.STALE
            diagnostic.message = "No fresh motor feedback"
        elif status["calibration_warnings"]:
            diagnostic.level = DiagnosticStatus.WARN
            diagnostic.message = "Position feedback outside recorded calibration; see calibration_warnings"
        elif status["simulated"] or status["state"] != "enabled":
            diagnostic.level = DiagnosticStatus.WARN
            diagnostic.message = "Simulated feedback" if status["simulated"] else "Motion disabled"
        else:
            diagnostic.level = DiagnosticStatus.OK
            diagnostic.message = "Bridge feedback fresh; not a navigation or grasp readiness check"
        diagnostic.values = [KeyValue(key=key, value=json.dumps(value)) for key, value in {
            "runtime_mode": self.runtime_mode, "simulated": status["simulated"],
            "state": status["state"], "feedback_age_sec": age,
            "motion_writable": self.controller.writable,
            "base_commands_allowed": self.controller.writable and self.controller.limits.allow_base,
            "active_request_id": status["active_request_id"],
            "calibration_warnings": status["calibration_warnings"],
        }.items()]
        message = DiagnosticArray(status=[diagnostic])
        message.header.stamp = self.get_clock().now().to_msg()
        self.diagnostics_publisher.publish(message)

    def destroy_node(self):
        try:
            if hasattr(self, "timer"):
                self.timer.cancel()
            if hasattr(self, "diagnostics_timer"):
                self.diagnostics_timer.cancel()
            self.controller.close()
        finally:
            if self._lock:
                self._lock.close()
                self._lock = None
            super().destroy_node()


def main(args=None, *, node_class=None):
    share = Path(get_package_share_directory("xlerobot_bridge"))
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("readonly", "real"), default="readonly")
    parser.add_argument("--scope", choices=("all", "base", "selective"), default="all",
                        help="base controls wheels only; arm/head torque must remain OFF")
    parser.add_argument("--arm-real", action="store_true",
                        help="Local opt-in; requires config approval. NOT automatic enable.")
    parser.add_argument("--adopt-right-hold", action="store_true",
                        help="Explicit read-only handoff of settled right-arm torque after restart; no automatic enable")
    parser.add_argument("--single-joint", help="Only this arm joint may be commanded; preserve all other torque states and goals")
    parser.add_argument("--agent", dest="agent_control", action="store_true", help="Task agent using existing calibrated joint/head/gripper/base controls")
    parser.add_argument("--config", default=str(share / "config/robot.yaml"))
    parser.add_argument("--spec", default=str(share / "config/sunnyxlerobot.yaml"))
    argv = sys.argv if args is None else ["bridge", *args]
    options = parser.parse_args(remove_ros_args(args=argv)[1:])
    data, limits = load_config(options.config, options.mode, options.arm_real)
    if options.single_joint:
        limits = replace(limits, allow_base=False)
    if options.scope != data.get("control_scope", "all"):
        raise SafetyError("CLI scope must match the local configuration control_scope")
    if options.scope == "base" and node_class is not None:
        raise SafetyError("Use run_base.sh for base commissioning, not the autonomy node")
    backend = FeetechBackend(
        data["calibration_path"], data["port1"], data["port2"],
        allow_motion=options.mode == "real", scope=options.scope,
        **({"adopt_right_hold": True} if options.adopt_right_hold else {}),
        **({"single_joint": options.single_joint} if options.single_joint else {}),
        **({"agent_control": True} if options.agent_control else {}),
        **({"feedback_tolerance_counts": data["feedback_tolerance_counts"]}
           if "feedback_tolerance_counts" in data else {}),
        wheel_radius=data["wheel_radius"], base_radius=data["base_radius"],
    )
    controller = Controller(backend, limits, writable=options.mode != "readonly")
    rclpy.init(args=args)
    node = None
    try:
        factory = BridgeNode if node_class is None else node_class
        node = factory(controller, options.spec, options.mode)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except IO_ERRORS as exc:
        raise SystemExit(f"Bridge stopped: {exc}") from exc
    finally:
        try:
            if node is not None:
                node.destroy_node()
            else:
                controller.close()
        finally:
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
