#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
exec "$XLEROBOT_PYTHON" -m xlerobot_bridge.delivery \
  --robot-config "$XLEROBOT_WS/src/xlerobot_bridge/config/robot_control.yaml" \
  --tasks-config "$XLEROBOT_WS/src/xlerobot_bridge/config/autonomy.yaml" "$@"
