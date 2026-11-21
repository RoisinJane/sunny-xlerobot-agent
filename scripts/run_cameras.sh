#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
exec /usr/bin/python3 -m xlerobot_bridge.camera --ros-args \
    --params-file "${XLEROBOT_CAMERA_CONFIG:-$XLEROBOT_WS/src/xlerobot_bridge/config/cameras.yaml}" "$@"
