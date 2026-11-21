# Release validation

Checks performed on the release workspace on 2026-11-21:

| Check | Result | Scope |
|---|---|---|
| Independent colcon build | Passed, both packages | ROS interfaces and bridge in this release directory |
| Software test suite | 279 passed in 19.19 seconds | Device substitutes, isolated ROS domain 187; no motor actuation |
| Shell syntax | Passed | Startup and helper scripts |
| Python syntax and YAML parsing | Passed | Packaged source and configuration |
| Public configuration review | Placeholder ports, paths and calibration hash; actuation approval false | Users must supply their own hardware configuration |

The software tests used an existing Python 3.10 virtual environment, explicitly selected through `XLEROBOT_PYTHON`. The motor source was reconstructed locally from the pinned LeRobot commit and the supplied compatibility patch. This verifies the code against that source; it does not verify a fresh Internet download or a clean installation of every dependency pin.

## Not yet validated for this release

- Installation from GitHub on a clean machine and resolution of all pinned Python dependencies.
- Another user's robot, wiring, calibration, measured geometry and motor directions.
- A new Codex/ros-mcp installation or compatibility across their future releases.
- End-to-end Nav2 navigation, autonomous grasp/place or delivery.
- ACT training or policy inference, which is a roadmap item.

A passing build or software test is not a physical commissioning result. Historical demonstrations do not substitute for these checks. Use the quickstart's vision-only stage first, then review matching motor hardware and calibration before enabling bounded commands.
