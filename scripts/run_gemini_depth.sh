#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
# Specify the serial number of your own camera.
# This script is an explicit camera startup; no firmware update or bag playback.
if [[ $# != 1 ]]; then
  echo 'Usage: bash scripts/run_gemini_depth.sh GEMINI_SERIAL_NUMBER' >&2
  exit 2
fi
share="$(ros2 pkg prefix --share orbbec_camera)"
if [[ ! -f "$share/launch/gemini_330_series.launch.py" ]]; then
  echo 'Installed Orbbec driver lacks Gemini 330-series launch. Resolve driver version before starting.' >&2
  exit 2
fi
exec ros2 launch orbbec_camera gemini_330_series.launch.py \
  serial_number:="$1" camera_name:=camera enable_color:=true enable_depth:=true \
  depth_registration:=true enable_frame_sync:=true enable_depth_scale:=true \
  enable_point_cloud:=false enable_colored_point_cloud:=false \
  enable_left_ir:=false enable_right_ir:=false enable_accel:=false enable_gyro:=false \
  publish_tf:=true
