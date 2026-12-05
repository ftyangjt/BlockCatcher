#!/usr/bin/env bash
set -eo pipefail
workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$workspace_root"
BLOCKCATCHER_SKIP_OVERLAY=1 source scripts/env.sh
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
export MAKEFLAGS="-j${CMAKE_BUILD_PARALLEL_LEVEL}"
colcon_command=(colcon)
cube_seg_python="$workspace_root/.cache/cube-seg-venv/bin/python"
if [[ -x "$cube_seg_python" ]]; then
  # Colcon uses its own interpreter for the Python entry points it installs.
  colcon_command=("$cube_seg_python" "$(command -v colcon)")
fi
"${colcon_command[@]}" build --base-paths src --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  -DBUILD_WITH_CUDA=OFF -DBUILD_WITH_VIEWER=ON "$@"
