#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
# New service types must be sourced in BOTH rosbridge and rosapi.
# Default loopback binding requires SSH forwarding from the Mac.
exec ros2 launch rosbridge_server rosbridge_websocket_launch.xml \
    address:=127.0.0.1 call_services_in_new_thread:=true \
    default_call_service_timeout:=5.0 "$@"
