"""Tests never join the operator's ROS graph."""

import os
from pathlib import Path


WORKSPACE = Path(__file__).resolve().parents[3]
os.environ["ROS_DOMAIN_ID"] = "187"
os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["ROS_LOG_DIR"] = str(WORKSPACE / "log/tests")
os.environ["TMPDIR"] = str(WORKSPACE / ".test-work")
(WORKSPACE / ".test-work").mkdir(exist_ok=True)
(WORKSPACE / "log/tests").mkdir(parents=True, exist_ok=True)
