#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
exec ros2 run web_video_server web_video_server --ros-args \
    -p address:=127.0.0.1 -p port:=8080 "$@"
