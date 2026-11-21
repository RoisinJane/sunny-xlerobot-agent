# Installation and operation

These steps target Ubuntu 22.04 / ROS 2 Humble / system Python 3.10. Start from a working ROS 2 Humble installation, not a different Python or ROS distribution. Commands below run at the repository root unless stated otherwise. No startup command is run automatically by installation.

## 1. Jetson: obtain the workspace

```bash
git clone https://github.com/RoisinJane/sunny-xlerobot-agent.git
cd sunny-xlerobot-agent
```

These commands assume the contents of this release workspace are published at the repository root. If you publish them inside a subdirectory, enter that directory before continuing.

### ROS and system dependencies

```bash
sudo apt-get update
sudo apt-get install -y git python3-venv python3-colcon-common-extensions \
  python3-opencv python3-yaml python3-pytest v4l-utils psmisc \
  ros-humble-rosbridge-server ros-humble-rosapi ros-humble-web-video-server \
  ros-humble-tf2-ros-py ros-humble-tf2-geometry-msgs ros-humble-nav-msgs \
  ros-humble-action-msgs ros-humble-diagnostic-msgs
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r dependencies/requirements-control.txt
bash scripts/fetch_lerobot.sh
bash scripts/build.sh
bash scripts/test.sh
```

The pinned LeRobot source supplies the motor API only; see `dependencies/README.md`. This is not an installation of the full LeRobot training stack. The fetch script refuses to overwrite an existing checkout. Scripts choose `.venv/bin/python`; `XLEROBOT_PYTHON` can explicitly select another compatible interpreter. Camera capture uses system OpenCV through `/usr/bin/python3`.

Build success means both ROS packages finish. Software tests run on ROS domain 187 with in-memory device substitutes. They do not move hardware. Do not use that test domain for production. Installation failures in APT must be resolved for your OS; the scripts do not automatically rewrite software sources.

## 2. Jetson: first reproduce vision, without motors

```bash
mkdir -p local
cp src/xlerobot_bridge/config/cameras.yaml local/cameras.yaml
```

Edit `local/cameras.yaml` using the hardware guide. Set `enabled_cameras: [head]`, replace `head.device`, and select a supported capture mode. The other camera entries can remain disabled. In separate terminals:

```bash
# Terminal A — camera
export XLEROBOT_CAMERA_CONFIG="$PWD/local/cameras.yaml"
bash scripts/run_cameras.sh
```

```bash
# Terminal B — ROS WebSocket transport; sources generated service definitions
bash scripts/run_rosbridge.sh
```

```bash
# Terminal C — optional browser video
bash scripts/run_video.sh
```

Each terminal starts at the repository root. Keep it open. Only one process should open a given camera. Success: the camera logs its topic and a subscriber receives current frames. A topic name alone does not prove image acquisition.

## 3. Local Mac: MCP and SSH

Install and sign in to Codex CLI using its official instructions. Install/configure `ros-mcp` according to its upstream documentation. A common stdio configuration in `~/.codex/config.toml` is:

```toml
[mcp_servers.ros-mcp]
command = "uvx"
args = ["ros-mcp", "--transport=stdio"]
startup_timeout_sec = 30
```

This requires `uvx` on the Mac. Preserve a working pinned ros-mcp setup if you already have one. This repository does not pin or test every external MCP release; the example is not a lockfile. Select an available tool-capable model in your account rather than assuming an illustrated model name is universally available.

Replace `JETSON_USER` and `JETSON_IP` with your own values:

```bash
ssh -N -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:9090:127.0.0.1:9090 \
  -L 127.0.0.1:8080:127.0.0.1:8080 JETSON_USER@JETSON_IP
```

Keep this terminal open. In another Mac terminal:

```bash
codex mcp list
codex
```

Ask Codex: “Use ros-mcp to connect to ws://127.0.0.1:9090. Discover the ROS topics and retrieve a fresh image from /camera/head/image_raw. Describe it. Do not send motion commands.”

Browser: `http://127.0.0.1:8080/stream?topic=/camera/head/image_raw`.
A model may receive an image even if the terminal cannot display it; ask it to open the saved image on the Mac. Camera-only mode has no `/xlerobot/get_status` service unless a motor bridge is also running.

## 4. Optional: connect matching motors read-only

Review `docs/hardware.md` first. Stop other teleoperation programs that own these serial ports. Use your own calibrated hardware, not the shipped placeholders.

```bash
cp src/xlerobot_bridge/config/robot.yaml local/robot-readonly.yaml
# Edit ports, calibration path/hash and measured geometry.
bash scripts/run_bridge.sh --mode readonly --config "$PWD/local/robot-readonly.yaml"
```

Ask Codex to read `/xlerobot/get_robot_spec` and `/xlerobot/get_status`. Require current feedback and inspect fault/mode; RPC success alone is not hardware success. Read-only connection opens the bus and reads registers, but does not enable motors. Failure leaves diagnostics available.

## 5. Optional: reviewed real commands

Stop the read-only bridge before starting another motor owner. Copy `robot_control.yaml` to `local/robot-control.yaml`, configure your hardware, and explicitly set `real_hardware_approved: true` after review.

```bash
export XLEROBOT_CONFIG="$PWD/local/robot-control.yaml"
bash scripts/run_robot.sh --agent
```

Startup does not by itself grant an enabled command session. The client reads the spec/status, calls `/xlerobot/enable`, sends a bounded request with session/request IDs, and polls the matching result. `accepted` is not completion; joint arrival is not proof of grasp success. Use the controller's declared units and bounds, not guessed degrees or centimeters. Do not automatically repeat timed-out requests.

Use `/xlerobot/stop` to end commands, then Ctrl+C for normal process cleanup. Software stop depends on functioning communications. Owned arm motors may retain holding torque after stop; disabled does not mean electrically unpowered.

## References

- https://developers.openai.com/codex/mcp/
- https://github.com/robotmcp/ros-mcp-server
- https://docs.ros.org/en/humble/Installation.html
