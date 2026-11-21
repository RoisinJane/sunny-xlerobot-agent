#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
exec "$XLEROBOT_PYTHON" -m xlerobot_bridge.perception "$@"
