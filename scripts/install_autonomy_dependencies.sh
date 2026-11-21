#!/usr/bin/env bash
# Optional experimental dependencies. Does not change APT sources.
set -euo pipefail
sudo apt-get update
sudo apt-get install -y ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox ros-humble-depthimage-to-laserscan ros-humble-control-msgs
printf '%s\n' 'Install a Gemini 335-compatible Orbbec driver separately; see docs/experimental.md.'
