# System Overview — Local Client Edition

This edition removes the Alternative Entry and replaces Mac-specific labels with Local AI Client and Local Browser. The original two-slide deck is preserved.

## Presentation explanation

Sunny XLeRobot connects natural-language AI decisions to physical robot actions. Codex CLI runs on a local computer and uses a cloud model to interpret the task and select tools. The ros-mcp adapter connects to ROS 2 on the Jetson through WebSocket over an SSH tunnel. On the robot, xlerobot_bridge executes commands through the LeRobot Feetech motor interface and returns state and execution results. Independent camera nodes provide images for the agent and live video for the operator's local browser. Navigation, pick-and-place and delivery are task extensions that still require physical calibration and hardware validation.

## Short slide caption

A local AI client turns natural-language tasks into ROS tool calls. The Jetson executes robot commands and returns state and camera feedback, while a local browser provides live video for the operator.

“Local” refers to the client computer, not to on-device model inference: the model remains cloud-hosted.

## Files

- `Sunny_System_Overview_Local.pptx`: editable single-slide deck.
- `System_Overview_Local.png`: 3840 × 2160 image.
- `System_Overview_Local.svg`: vector diagram.
- `Sunny_System_Overview_Local.pdf`: shareable PDF.

Regenerate the diagram using `../build_local_overview.py`. This generator does not access robot hardware.
