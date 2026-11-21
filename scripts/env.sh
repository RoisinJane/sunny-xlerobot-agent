#!/usr/bin/env bash
# Source this file in a terminal; do not run it in a child shell.
XLEROBOT_WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [[ ! -f "$XLEROBOT_WS/install/setup.bash" ]]; then
    printf '%s\n' 'Workspace not built. Run: bash scripts/build.sh' >&2
    return 1
fi
source "$XLEROBOT_WS/install/setup.bash"

XLEROBOT_PYTHON="${XLEROBOT_PYTHON:-$XLEROBOT_WS/.venv/bin/python}"
if [[ ! -x "$XLEROBOT_PYTHON" ]]; then
    echo 'Python environment missing. Follow docs/quickstart.md or set XLEROBOT_PYTHON.' >&2
    return 1
fi
if [[ -d "$XLEROBOT_WS/dependencies/lerobot/src" ]]; then
    export PYTHONPATH="$XLEROBOT_WS/dependencies/lerobot/src${PYTHONPATH:+:$PYTHONPATH}"
fi
export XLEROBOT_PYTHON
