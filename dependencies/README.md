# Motor dependency provenance

Upstream: https://github.com/huggingface/lerobot

Pinned commit: `adccdea1cfbec83ed98263feb7e59f7d047c5692` (also in `lerobot.commit`).

The bridge imports `lerobot.motors` and its Feetech driver, not a local XLeRobot high-level class. The patch changes two Python 3.12 `type` alias statements in `motors_bus.py` to assignments compatible with ROS Humble's Python 3.10. It changes no motor protocol or calibration behavior. Full LeRobot installation/training support on Python 3.10 is NOT claimed.

`fetch_lerobot.sh` fetches the exact source and applies the patch. `env.sh` adds that source directory to PYTHONPATH. `requirements-control.txt` pins the lightweight motor/test dependencies; ROS, OpenCV and YAML come from the system packages. This is a controlled motor-source integration, not an editable installation of the complete upstream package.

The original development environment contains other LeRobot changes and examples. They are not dependencies of this ROS bridge and are not bundled here. Optional perception/training stacks need separate environment validation. External Codex and ros-mcp versions are not locked by this repository.
