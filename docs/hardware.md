# Hardware contract

Reference software environment: Jetson Orin Nano Super, Ubuntu 22.04 ARM64, ROS 2 Humble and Python 3.10. Other Jetson boards/OS images are not automatically compatible. The local client may be macOS; model inference is cloud-hosted.

## Required motor topology for this backend

All motors are configured as Feetech STS3215 (expected model number 777), at 1 Mbps.

| Logical bus | IDs | Components | Operating mode |
|---|---|---|---|
| port1 | 1–6 | Left shoulder pan/lift, elbow flex, wrist flex/roll, gripper | Position (0) |
| port1 | 7–8 | Head motor 1, head motor 2 | Position (0) |
| port2 | 1–6 | Right arm, same order as left | Position (0) |
| port2 | 7–9 | Left, back, right omni wheels | Velocity (1) |

This is a software contract, not a universal wiring diagram. The backend still expects both buses, including in base mode. It does not automatically discover arbitrary arms or an independent third wheel bus. IDs, voltage, connector pinout and power distribution must be confirmed against your hardware documentation. Do not wire power supplies together to satisfy the software layout.

The base kinematics use three omni wheels. Shipped wheel/base radii are inherited defaults, not measured values. Confirm geometry and wheel direction before interpreting SI velocity as physically accurate motion. Wheel feedback is not map localization.

## Configure locally

Copy the relevant YAML from `src/xlerobot_bridge/config/` into `local/`:

- `robot.yaml`: all-joint profile, normally used read-only.
- `robot_control.yaml`: selective profile for reviewed real commands.
- `robot_base.yaml`: wheel-command profile; still checks the full two-bus hardware contract.
- `cameras.yaml`: independent camera profile; no cameras enabled by default.

Motor profiles require absolute stable `/dev/serial/by-id/` paths, a local calibration path and its SHA-256. The current schema requires robot_id `sunny_xlerobot_v1` and a matching JSON filename. This identifier is a legacy schema constraint, not evidence that another robot shares Sunny's calibration. Use measurements from your own hardware; never copy someone else's ranges. All 17 named motor calibration entries must match the device registers. The bridge does not automatically restore calibration or change motor operating modes.

Use `ls -l /dev/serial/by-id/` and `udevadm info --query=property --name=/dev/ttyACM0` to identify adapters. ACM numbering is not a stable hardware identity. Use `sha256sum /absolute/path/to/sunny_xlerobot_v1.json` for the configured hash. Keep `real_hardware_approved: false` until hardware review; real commands additionally require a real-mode startup and a valid enable session.

## Cameras

Reference devices are a Gemini 335 head camera and two USB wrist cameras. RGB uses V4L2, independently of the motor bridge. Inspect `v4l2-ctl --list-devices`, `/dev/v4l/by-path/` and `v4l2-ctl -d /dev/videoN --list-formats-ext`. Select a capture interface, not a metadata or depth interface. Populate each physical camera's by-path, dimensions, exact frame rate and FOURCC; enable only identified cameras. Moving USB connections may change by-path links.

Topics: `/camera/head/image_raw`, `/camera/left_wrist/image_raw`, `/camera/right_wrist/image_raw`. Publishing RGB does not provide calibrated depth. Never run the RGB head capture and an SDK depth driver against the same device concurrently.
