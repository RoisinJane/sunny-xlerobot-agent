#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source scripts/env.sh
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
export ROS_DOMAIN_ID=187 ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$XLEROBOT_WS/log/tests"
mkdir -p "$ROS_LOG_DIR" .test-work
export TMPDIR="$XLEROBOT_WS/.test-work"
exec "$XLEROBOT_PYTHON" -m pytest -q \
    --basetemp="$XLEROBOT_WS/.test-work/pytest" src/xlerobot_bridge/test "$@"
