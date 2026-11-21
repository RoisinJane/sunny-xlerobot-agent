"""Independent, opt-in V4L2 Image publisher; never connects the robot driver."""

from dataclasses import dataclass
import math
import os
from pathlib import Path
import re
import stat
import subprocess
import sys

import cv2
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Image


DEVICES = {
    "head": "/dev/v4l/by-path/platform-3610000.usb-usb-0:1.4.1:1.4-video-index0",
    "left": "/dev/v4l/by-path/platform-3610000.usb-usb-0:2.4.3:1.0-video-index0",
    "right": "/dev/v4l/by-path/platform-3610000.usb-usb-0:2.4.4:1.0-video-index0",
}


class CameraError(RuntimeError):
    """A camera safety check or capture operation failed."""


class FrameReadError(CameraError):
    """A missing or undecodable frame; never publish stale data."""


@dataclass(frozen=True)
class CameraConfig:
    name: str
    device: str
    width: int = 320
    height: int = 240
    fps: float = 10.0
    fourcc: str = "MJPG"
    frame_id: str = "camera_optical_frame"

    def validate(self):
        if self.name not in DEVICES:
            raise CameraError(f"Unknown camera: {self.name}")
        if type(self.width) is not int or not 160 <= self.width <= 1280:
            raise CameraError(f"{self.name}: width must be an integer in [160, 1280]")
        if type(self.height) is not int or not 120 <= self.height <= 720:
            raise CameraError(f"{self.name}: height must be an integer in [120, 720]")
        if (type(self.fps) not in (int, float)
                or not math.isfinite(self.fps) or not 1 <= self.fps <= 30):
            raise CameraError(f"{self.name}: fps must be finite and in [1, 30]")
        if self.fourcc not in ("MJPG", "YUYV"):
            raise CameraError(f"{self.name}: fourcc must be MJPG or YUYV")
        if (not isinstance(self.frame_id, str) or not self.frame_id
                or self.frame_id.startswith("/")
                or any(c.isspace() for c in self.frame_id)):
            raise CameraError(
                f"{self.name}: frame_id must be nonempty, without whitespace or leading /")


def stable_device(device):
    """Accept only existing by-path symlinks to character video devices."""
    path = Path(device)
    if path.parent != Path("/dev/v4l/by-path") or not path.is_symlink():
        raise CameraError(f"Expected an existing /dev/v4l/by-path symlink: {device}")
    try:
        target = path.resolve(strict=True)
        info = target.stat()
    except (OSError, RuntimeError) as exc:
        raise CameraError(f"Cannot resolve {device}: {exc}") from exc
    if not re.fullmatch(r"/dev/video[0-9]+", str(target)) or not stat.S_ISCHR(info.st_mode):
        raise CameraError(f"{device} is not a V4L2 character device")
    return str(target), info.st_rdev, info.st_ino


def _command(arguments):
    try:
        return subprocess.run(
            arguments, capture_output=True, text=True, timeout=3,
            check=False, env={**os.environ, "LC_ALL": "C"},
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise CameraError(f"Cannot run {arguments[0]}: {exc}") from exc


def check_unoccupied(target):
    result = _command(["fuser", target])
    if result.returncode == 0:
        raise CameraError(
            f"{target} is occupied; refusing capture (PIDs: {result.stdout.strip()})")
    # fuser returns 1 for no users, but also for errors: diagnostics fail closed.
    if result.returncode != 1 or result.stdout.strip() or result.stderr.strip():
        raise CameraError(f"Cannot establish occupancy of {target}: {result.stderr.strip()}")


def _v4l2(target, option):
    result = _command(["v4l2-ctl", "--device", target, option])
    if result.returncode or result.stderr.strip():
        raise CameraError(f"v4l2-ctl {option} failed for {target}: {result.stderr.strip()}")
    return result.stdout


def check_capabilities(info, formats, config):
    # Device Caps, not the aggregate physical-device capabilities, exclude metadata nodes.
    caps = re.search(r"Device Caps\s*:\s*(0x[0-9a-fA-F]+)", info)
    if caps is None:
        caps = re.search(r"Capabilities\s*:\s*(0x[0-9a-fA-F]+)", info)
        if caps is not None and int(caps[1], 16) & 0x80000000:
            raise CameraError(f"{config.name}: missing per-device capabilities")
    if caps is None or int(caps[1], 16) & 0x04000001 != 0x04000001:
        raise CameraError(f"{config.name}: device must support Video Capture and Streaming")
    fourcc = None
    size = None
    for line in formats.splitlines():
        format_match = re.search(r"\[\d+\]: '([^']+)'", line)
        if format_match:
            fourcc, size = format_match[1], None
        elif "Size:" in line:
            size_match = re.search(r"Size: Discrete (\d+)x(\d+)", line)
            size = tuple(map(int, size_match.groups())) if size_match else None
        elif fourcc == config.fourcc and size == (config.width, config.height):
            rate = re.search(r"Interval: Discrete .* \(([\d.]+) fps\)", line)
            if rate and math.isclose(float(rate[1]), config.fps, abs_tol=0.05):
                return
    raise CameraError(
        f"{config.name}: unsupported discrete mode "
        f"{config.fourcc} {config.width}x{config.height}@{config.fps}; no fallback"
    )


def preflight(config):
    config.validate()
    identity = stable_device(config.device)
    check_unoccupied(identity[0])
    info = _v4l2(identity[0], "--info")
    formats = _v4l2(identity[0], "--list-formats-ext")
    check_capabilities(info, formats, config)
    if stable_device(config.device) != identity:
        raise CameraError(f"{config.name}: by-path target changed during preflight")
    return identity


class CameraGroup:
    """Own all captures, including a capture that fails partway through opening."""

    def __init__(self, configs):
        self.captures = {}
        self.identities = {}
        self.configs = {config.name: config for config in configs}
        if len(self.configs) != len(configs):
            raise CameraError("Camera names must be unique")
        ready = False
        try:
            for config in configs:
                self.identities[config.name] = preflight(config)
            if len(set(self.identities.values())) != len(configs):
                raise CameraError("Enabled cameras must resolve to distinct devices")
            for config in configs:
                self._check_identity(config)
                check_unoccupied(self.identities[config.name][0])
                capture = cv2.VideoCapture()
                self.captures[config.name] = capture
                if not capture.open(config.device, cv2.CAP_V4L2) or not capture.isOpened():
                    raise CameraError(f"{config.name}: cannot open {config.device}")
                self._check_identity(config)
                settings = (
                    (cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*config.fourcc)),
                    (cv2.CAP_PROP_FRAME_WIDTH, config.width),
                    (cv2.CAP_PROP_FRAME_HEIGHT, config.height),
                    (cv2.CAP_PROP_FPS, config.fps),
                )
                for prop, value in settings:
                    if not capture.set(prop, value):
                        raise CameraError(
                            f"{config.name}: capture rejected property {prop}={value}")
                for prop, value in settings:
                    actual = capture.get(prop)
                    if not math.isclose(actual, value, rel_tol=0, abs_tol=0.05):
                        raise CameraError(
                            f"{config.name}: property {prop} negotiated {actual}, "
                            f"expected {value}")
            ready = True
        finally:
            if not ready:
                self.close()

    def _check_identity(self, config):
        if stable_device(config.device) != self.identities[config.name]:
            raise CameraError(f"{config.name}: by-path target changed; refusing capture")

    def read(self, name):
        config = self.configs[name]
        self._check_identity(config)
        try:
            ok, frame = self.captures[name].read()
        except cv2.error as exc:
            raise FrameReadError(f"{name}: frame decode failed: {exc}") from exc
        if not ok or frame is None:
            raise FrameReadError(f"{name}: frame read failed")
        if frame.dtype.name != "uint8" or frame.shape != (config.height, config.width, 3):
            raise CameraError(f"{name}: expected {config.width}x{config.height} uint8 BGR frame")
        return frame

    def close(self):
        errors = []
        captures, self.captures = self.captures, {}
        for name, capture in captures.items():
            try:
                capture.release()
            except cv2.error as exc:
                errors.append(f"{name}: {exc}")
        if errors:
            raise CameraError("Capture release failed: " + "; ".join(errors))


def image_message(frame, frame_id, stamp):
    if frame.dtype.name != "uint8" or frame.ndim != 3 or frame.shape[2] != 3:
        raise CameraError("Image conversion requires uint8 BGR data")
    message = Image()
    message.header.stamp = stamp
    message.header.frame_id = frame_id
    message.height, message.width = frame.shape[:2]
    message.encoding = "bgr8"
    message.is_bigendian = 0
    message.step = message.width * 3
    message.data = frame.tobytes(order="C")
    return message


class CameraNode(Node):
    def __init__(self, **kwargs):
        super().__init__("xlerobot_cameras", **kwargs)
        self._cameras = None
        self._camera_timers = []
        self._frame_failures = {}
        ready = False
        try:
            descriptor = ParameterDescriptor(read_only=True)
            enabled = self.declare_parameter(
                "enabled_cameras", list(DEVICES), descriptor,
            ).value
            if (not isinstance(enabled, (list, tuple))
                    or any(name not in DEVICES for name in enabled)
                    or len(set(enabled)) != len(enabled)):
                raise CameraError("enabled_cameras must be a unique subset of [head, left, right]")
            configs = []
            for name, device in DEVICES.items():
                defaults = {
                    "device": device, "width": 320, "height": 240,
                    "fps": 6.0 if name == "head" else 10.0,
                    "fourcc": "MJPG", "frame_id": f"{name}_camera_optical_frame",
                }
                values = {
                    key: self.declare_parameter(f"{name}.{key}", value, descriptor).value
                    for key, value in defaults.items()
                }
                if name in enabled:
                    config = CameraConfig(name=name, **values)
                    config.validate()
                    configs.append(config)
            topic_names = dict(head="head", left="left_wrist", right="right_wrist")
            self._image_publishers = {
                config.name: self.create_publisher(
                    Image,
                    f"/camera/{topic_names[config.name]}/image_raw",
                    QoSProfile(depth=1),
                ) for config in configs
            }
            self._cameras = CameraGroup(configs)
            for config in configs:
                self._camera_timers.append(self.create_timer(
                    1.0 / config.fps, lambda config=config: self._publish(config),
                ))
                self.get_logger().info(
                    f"{config.name}: {config.device} "
                    f"{config.width}x{config.height}@{config.fps} -> "
                    f"{self._image_publishers[config.name].topic_name} (bgr8)"
                )
            ready = True
        finally:
            if not ready:
                self.destroy_node()

    def _publish(self, config):
        try:
            frame = self._cameras.read(config.name)
        except FrameReadError as exc:
            count = self._frame_failures.get(config.name, 0) + 1
            self._frame_failures[config.name] = count
            if count >= 5:
                raise CameraError(f"{config.name}: 5 consecutive frame failures; {exc}") from exc
            self.get_logger().warning(f"{config.name}: dropped frame ({count}/5); {exc}")
            return
        self._frame_failures[config.name] = 0
        self._image_publishers[config.name].publish(
            image_message(frame, config.frame_id, self.get_clock().now().to_msg())
        )

    def destroy_node(self):
        try:
            for timer in self._camera_timers:
                timer.cancel()
            self._camera_timers.clear()
            if self._cameras is not None:
                self._cameras.close()
        finally:
            return_value = super().destroy_node()
        return return_value


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CameraNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (CameraError, cv2.error) as exc:
        raise SystemExit(f"Camera node stopped: {exc}") from exc
    finally:
        try:
            if node is not None:
                node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv[1:])
