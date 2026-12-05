#!/usr/bin/env bash
set -eo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$root/scripts/env.sh"
if ! ros2 pkg prefix cube_seg >/dev/null 2>&1; then
  echo "Cube segmentation package is not built. See src/perception/cube_seg/README.md." >&2
  exit 1
fi
sdk="$root/.cache/d455-sdk"
if [[ -d "$sdk/pyrealsense2" ]]; then
  export PYTHONPATH="$sdk${PYTHONPATH:+:$PYTHONPATH}"
fi
exec ros2 launch cube_seg demo.launch.py "$@"
