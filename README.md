# Sunny XLeRobot Agent — ROS Workspace

A real-robot integration connecting a local AI client to XLeRobot through **MCP, ROS 2 and LeRobot**. This repository contains the ROS workspace; it does not include Codex, ros-mcp, a complete LeRobot fork, model weights or robot calibration files.

![System overview](presentation/local_overview/System_Overview_Local.png)

## Background and contribution

An MCP client can discover ROS interfaces, but cannot directly operate an arbitrary Python robot API. This project supplies the missing robot-facing layer: a custom bridge using LeRobot's Feetech bus driver, bounded local command execution, feedback and diagnostics, and independent camera publishers. The AI client requests actions and observes results; the Jetson handles motor communication locally.

The code additionally contains experimental kinematics, hand-eye calibration, trajectories, perception and autonomous task components. These are not a claim of autonomous household manipulation.

## Architecture

```text
Cloud model ↔ Local Codex CLI ↔ ros-mcp
                                ↕ WebSocket over SSH
Jetson: rosbridge + rosapi ↔ xlerobot_bridge ↔ LeRobot Feetech ↔ motors
                              ↑ state / diagnostics
Cameras → independent ROS Image publisher → agent image tools
                                         → web_video_server → local browser
```

Only one bridge owns the motor serial ports. Camera processes are independent of motor calibration. ros-mcp is a separate MCP server: the rosbridge WebSocket endpoint is not a Codex HTTP MCP endpoint.

## Reproduction levels

| Level | Objective | Prerequisites |
|---|---|---|
| Software | Build interfaces and run software tests | Ubuntu 22.04, ROS 2 Humble, Python 3.10, pinned motor dependency |
| Vision | Retrieve a current camera image from the local AI client | Supported V4L2 camera, camera configuration, rosbridge, SSH, ros-mcp |
| Motors | Execute and verify bounded joint/base commands | Matching motor topology, IDs, modes, calibration and reviewed configuration |
| Experimental | Cartesian trajectories, depth, navigation and grasp/place | Additional dependencies and physical commissioning; not turnkey |

Historical camera interaction and limited motor tests do not establish general grasping or navigation performance. See [validation](docs/validation.md) for checks performed on this release copy.

## Start here

1. [Hardware assumptions and configuration](docs/hardware.md)
2. [Installation and Jetson/Mac quickstart](docs/quickstart.md)
3. [Troubleshooting](docs/troubleshooting.md)
4. [Experimental modules and roadmap](docs/experimental.md)
5. [Dependencies and provenance](dependencies/README.md)

[中文入口](README.zh-CN.md)

## Repository map

- `src/xlerobot_bridge`: controller, bus backend, camera node, optional task modules and tests.
- `src/xlerobot_interfaces`: ROS services and actions.
- `scripts`: environment, build, test and explicit startup commands.
- `dependencies`: pinned LeRobot revision, compatibility patch and control requirements.
- `configuration_drafts`: incomplete measurement worksheets, not runtime profiles.
- `presentation`: editable slides and diagrams; these are architectural illustrations, not runtime status.

Templates contain placeholders and do not approve real actuation. Copy configurations into ignored `local/` before editing. No motors start automatically after installation. Do not treat service acceptance, joint arrival or a model's answer as proof of successful object manipulation.

## Roadmap

Improve component isolation and hardware portability; validate coordinated arm trajectories and calibration; integrate an ACT policy trained on demonstrations; then validate Nav2 and local navigation/grasp/delivery orchestration. ACT training/inference is not implemented here.

## Attribution

See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). Package metadata declares Apache-2.0. Ownership and licensing of all contributed files should be reviewed by the repository owner before publication; no third-party authorship is reassigned by this release preparation.
