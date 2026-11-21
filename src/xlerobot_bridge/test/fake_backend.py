"""Test-only motor transport. No physical I/O or installed entry point."""

from xlerobot_bridge.model import JOINTS, Observation, SafetyError
from xlerobot_bridge.backend import _validate_command


class FakeBackend:
    """In-memory test double; never used by an installed runtime entry point."""

    simulated = True

    def __init__(self):
        self._connected = False
        self._enabled = False
        self._joints = dict.fromkeys(JOINTS, 0.0)
        self._velocity = (0.0, 0.0, 0.0)

    def connect(self) -> None:
        if self._connected:
            raise SafetyError("Already connected")
        self._connected = True

    def read(self) -> Observation:
        if not self._connected:
            raise SafetyError("Not connected")
        return Observation(dict(self._joints), self._velocity)

    def enable(self) -> None:
        if not self._connected:
            raise SafetyError("Not connected")
        self._enabled = True

    def apply(self, joints: dict[str, float], velocity: tuple[float, float, float]) -> None:
        if not self._connected or not self._enabled:
            raise SafetyError("Motion is not enabled")
        _validate_command(joints, velocity)
        self._joints.update(joints)
        self._velocity = tuple(float(value) for value in velocity)

    def stop(self) -> None:
        self._velocity = (0.0, 0.0, 0.0)
        self._enabled = False

    def close(self) -> None:
        self.stop()
        self._connected = False


