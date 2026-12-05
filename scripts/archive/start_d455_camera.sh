#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
python="${D455_PYTHON:-/usr/bin/python3}"
sdk="$root/.cache/d455-sdk"

if [[ -d "$sdk/pyrealsense2" ]]; then
  export PYTHONPATH="$sdk${PYTHONPATH:+:$PYTHONPATH}"
fi
if ! "$python" -c 'import cv2, numpy, pyrealsense2' >/dev/null; then
  echo "See src/drivers/depth_camera_demo/README.md for D455 Python dependencies." >&2
  exit 1
fi
exec "$python" "$root/src/drivers/depth_camera_demo/d455_viewer.py" "$@"
