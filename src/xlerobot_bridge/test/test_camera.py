"""Camera tests use synthetic arrays and fake captures, never a V4L2 device."""

from dataclasses import replace
from types import SimpleNamespace

from builtin_interfaces.msg import Time
import numpy as np
import pytest

from xlerobot_bridge import camera
from xlerobot_bridge.camera import CameraConfig, CameraError, CameraGroup


CONFIG = CameraConfig("head", camera.DEVICES["head"], fps=6.)
INFO = "Device Caps : 0x04200001"
FORMATS = """
 [0]: 'MJPG' (Motion-JPEG)
   Size: Discrete 320x240
     Interval: Discrete 0.167s (6.000 fps)
 [1]: 'YUYV'
   Size: Discrete 640x480
     Interval: Discrete 0.100s (10.000 fps)
"""


class Capture:
    def __init__(self):
        self.open_ok = True
        self.released = False
        self.props = {}
        self.frame = np.zeros((240, 320, 3), dtype=np.uint8)

    def open(self, device, api):
        assert api == camera.cv2.CAP_V4L2
        return self.open_ok

    def isOpened(self):
        return self.open_ok

    def set(self, prop, value):
        self.props[prop] = value
        return True

    def get(self, prop):
        return self.props[prop]

    def read(self):
        return True, self.frame

    def release(self):
        self.released = True


@pytest.fixture
def capture(monkeypatch):
    cap = Capture()
    identity = ("fake-video", 1, 1)
    monkeypatch.setattr(camera, "preflight", lambda config: identity)
    monkeypatch.setattr(camera, "stable_device", lambda device: identity)
    monkeypatch.setattr(camera, "check_unoccupied", lambda device: None)
    monkeypatch.setattr(camera.cv2, "VideoCapture", lambda: cap)
    return cap


def test_capture_lifecycle(capture):
    group = CameraGroup([CONFIG])
    assert group.read("head") is capture.frame
    group.close()
    group.close()
    assert capture.released and not group.captures


def test_failed_open_releases(capture):
    capture.open_ok = False
    with pytest.raises(CameraError, match="cannot open"):
        CameraGroup([CONFIG])
    assert capture.released


def test_rejected_property_releases(capture, monkeypatch):
    monkeypatch.setattr(capture, "set", lambda *args: False)
    with pytest.raises(CameraError, match="rejected property"):
        CameraGroup([CONFIG])
    assert capture.released


def test_negotiated_property_releases(capture, monkeypatch):
    monkeypatch.setattr(capture, "get", lambda *args: 0)
    with pytest.raises(CameraError, match="negotiated"):
        CameraGroup([CONFIG])
    assert capture.released


def test_duplicate_names_and_devices(capture):
    with pytest.raises(CameraError, match="names"):
        CameraGroup([CONFIG, CONFIG])
    with pytest.raises(CameraError, match="distinct devices"):
        CameraGroup([CONFIG, replace(CONFIG, name="left")])
    assert not capture.props


def test_changed_identity_and_bad_frame(capture, monkeypatch):
    group = CameraGroup([CONFIG])
    try:
        with monkeypatch.context() as patch:
            patch.setattr(camera, "stable_device", lambda device: ("other", 2, 2))
            with pytest.raises(CameraError, match="changed"):
                group.read("head")
        capture.frame = np.zeros((240, 320), dtype=np.uint8)
        with pytest.raises(CameraError, match="uint8 BGR"):
            group.read("head")
        capture.frame = None
        with pytest.raises(CameraError, match="read failed"):
            group.read("head")
    finally:
        group.close()
    assert capture.released


def test_capabilities_exact_mode():
    camera.check_capabilities(INFO, FORMATS, CONFIG)
    for info in ("Device Caps : 0x04200000", "Capabilities : 0x84200001", ""):
        with pytest.raises(CameraError):
            camera.check_capabilities(info, FORMATS, CONFIG)
    for config in (replace(CONFIG, fps=10.), replace(CONFIG, width=640),
                   replace(CONFIG, fourcc="YUYV")):
        with pytest.raises(CameraError, match="unsupported"):
            camera.check_capabilities(INFO, FORMATS, config)


@pytest.mark.parametrize("values", [
    {"width": True}, {"height": 0}, {"fps": float("nan")}, {"fps": 31},
    {"fourcc": "H264"}, {"name": "unknown"}, {"frame_id": "/head"},
    {"frame_id": "head camera"}, {"frame_id": ""},
])
def test_config_validation(values):
    with pytest.raises(CameraError):
        replace(CONFIG, **values).validate()


@pytest.mark.parametrize("code,out,err", [
    (0, "123", ""), (1, "", "permission denied"), (2, "", ""), (1, "unknown", ""),
])
def test_occupancy_fail_closed(monkeypatch, code, out, err):
    monkeypatch.setattr(camera, "_command", lambda args: SimpleNamespace(
        returncode=code, stdout=out, stderr=err))
    with pytest.raises(CameraError):
        camera.check_unoccupied("fake")


def test_unoccupied(monkeypatch):
    monkeypatch.setattr(camera, "_command", lambda args: SimpleNamespace(
        returncode=1, stdout="", stderr=""))
    camera.check_unoccupied("fake")


def test_image_conversion_noncontiguous():
    frame = np.arange(36, dtype=np.uint8).reshape(3, 4, 3)[:, ::-1, :]
    message = camera.image_message(frame, "head_optical", Time(sec=3, nanosec=4))
    assert message.encoding == "bgr8" and message.is_bigendian == 0
    assert (message.height, message.width, message.step) == (3, 4, 12)
    assert message.header.frame_id == "head_optical" and message.header.stamp.sec == 3
    assert bytes(message.data) == frame.tobytes(order="C")
    with pytest.raises(CameraError):
        camera.image_message(frame.astype(np.float32), "head", Time())


def test_publish_drops_bad_frames_and_bounds_failures():
    from types import SimpleNamespace
    from unittest.mock import Mock
    config = SimpleNamespace(name='head', frame_id='head')
    node = SimpleNamespace(_frame_failures={}, _cameras=Mock(),
                           _image_publishers={'head': Mock()}, get_logger=lambda: Mock())
    node._cameras.read.side_effect = camera.FrameReadError('empty packet')
    for _ in range(4):
        camera.CameraNode._publish(node, config)
    node._image_publishers['head'].publish.assert_not_called()
    with pytest.raises(CameraError, match='5 consecutive'):
        camera.CameraNode._publish(node, config)
    node._cameras.read.side_effect = None
    node._cameras.read.return_value = np.zeros((240,320,3),dtype=np.uint8)
    from builtin_interfaces.msg import Time
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time()))
    camera.CameraNode._publish(node, config)
    assert node._frame_failures['head'] == 0
    node._image_publishers['head'].publish.assert_called_once()
