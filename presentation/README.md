# Sunny XLeRobot Architecture

All presentation content is in English. The deck contains two editable 16:9 slides:

1. **System Overview** — Codex, MCP, ROS transport, local control, hardware and visual feedback.
2. **Detailed Architecture** — shared execution, ROS interfaces, control guards, independent camera nodes and autonomous task extensions.

## Files

- `Sunny_XLeRobot_Architecture.pptx`: editable PowerPoint shapes, arrows and text.
- `01_architecture.png`: system overview, 3840 × 2160.
- `02_architecture.png`: detailed architecture, 3840 × 2160.
- Matching `.svg` files: vector graphics.
- `Sunny_XLeRobot_Architecture.pdf`: static presentation copy.

## Status legend

Solid lines represent existing control and vision software paths; they do not certify all hardware operations or tasks. Purple dashed lines represent the Inspect Robots adapter entry, whose complete model API loop still needs validation. Orange dashed elements represent autonomous tasks awaiting physical calibration and hardware integration tests. Neither slide is a live process-status display.

## Speaker notes

**Overview:** The user gives a task to Codex on the Mac. ros-mcp reaches the Jetson ROS graph through WebSocket over an SSH tunnel. The local controller drives the robot through LeRobot's Feetech interface. State and images support subsequent decisions. Browser video and agent image observations are separate paths.

**Details:** Mac-based MCP and Jetson-based Inspect Robots are alternative entry points sharing the same executor and serial-port ownership. Independent nodes provide images. Local task extensions cover grasping, navigation and delivery, subject to measured geometry, camera extrinsics and route validation.

Content is based on the local autonomy implementation notes, Inspect Robots joint-agent documentation and ROS bridge source. No simulation, voice interface or unverified lidar is depicted.

## Editing and regeneration

The font is Noto Sans CJK SC, including its Latin character set. If unavailable on the presentation computer, replace it with Arial or Aptos and check the layout. PNG and PDF files do not require font installation.

Run `build_architecture.py` with the existing Python environment to regenerate PPTX, SVG and PNG outputs. It uses local fonts and does not access robot hardware. PDF export uses LibreOffice.
