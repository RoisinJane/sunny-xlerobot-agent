"""Explicit LeRobot units, not URDF joint angles."""

from dataclasses import dataclass
from typing import Protocol

ARM_SUFFIXES = (
    "shoulder_pan", "shoulder_lift", "elbow_flex",
    "wrist_flex", "wrist_roll", "gripper",
)
LEFT = tuple(f"left_arm_{name}" for name in ARM_SUFFIXES)
RIGHT = tuple(f"right_arm_{name}" for name in ARM_SUFFIXES)
HEAD = ("head_motor_1", "head_motor_2")
WHEELS = ("base_left_wheel", "base_back_wheel", "base_right_wheel")
JOINTS = LEFT + RIGHT + HEAD
BUS1 = LEFT + HEAD
BUS2 = RIGHT + WHEELS


class SafetyError(RuntimeError):
    """A rejected command or hardware invariant violation."""


@dataclass
class Observation:
    joints: dict[str, float]
    # Body-frame SI velocity: m/s, m/s, rad/s. No pose or odometry implied.
    base_velocity: tuple[float, float, float]


class Backend(Protocol):
    simulated: bool

    def connect(self) -> None: ...
    def read(self) -> Observation: ...
    def enable(self) -> None: ...
    def apply(self, joints: dict[str, float], velocity: tuple[float, float, float]) -> None: ...
    def stop(self) -> None: ...
    def close(self) -> None: ...
