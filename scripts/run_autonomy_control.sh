#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
# Explicit start only. ROS enable is still a separate session operation.
exec "$XLEROBOT_PYTHON" -m xlerobot_bridge.task_node \
  --config "${XLEROBOT_CONFIG:?Set XLEROBOT_CONFIG to your reviewed local robot_control.yaml}" \
  --tasks-config "$XLEROBOT_WS/src/xlerobot_bridge/config/autonomy.yaml" \
  --mode real --scope selective --arm-real "$@"
