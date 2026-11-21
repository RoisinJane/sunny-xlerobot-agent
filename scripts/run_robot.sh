#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
exec "$XLEROBOT_PYTHON" -m xlerobot_bridge.node \
    --config "${XLEROBOT_CONFIG:?Set XLEROBOT_CONFIG to your reviewed local robot_control.yaml}" \
    --mode real --arm-real --scope selective "$@"
