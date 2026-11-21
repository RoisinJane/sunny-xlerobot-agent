"""Test-only ROS transport fixture; never opens hardware or installs a CLI."""
import os
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException

from fake_backend import FakeBackend
from xlerobot_bridge.control import Controller, Limits
from xlerobot_bridge.node import BridgeNode


def main():
    if os.environ.get("ROS_DOMAIN_ID") != "187" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("Test fixture requires isolated local domain 187")
    rclpy.init()
    node = None
    try:
        node = BridgeNode(
            Controller(FakeBackend(), Limits(allow_base=True), writable=True),
            Path(__file__).resolve().parents[1] / "config/sunnyxlerobot.yaml", "test")
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
