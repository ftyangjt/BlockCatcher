#!/usr/bin/env bash
set -eo pipefail
workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$workspace_root"
source scripts/env.sh
for package in glim glim_ros livox_ros_driver2 glim2small_gicp static_tf_publish; do
  ros2 pkg prefix "$package"
done
test -f install/small_gicp/lib/cmake/small_gicp/small_gicp-config.cmake
python3 - <<'PY'
from pathlib import Path
import subprocess
checked = 0
for path in Path('install').rglob('*'):
    if not path.is_file():
        continue
    with path.open('rb') as f:
        if f.read(4) != b'\x7fELF':
            continue
    result = subprocess.run(['ldd', str(path)], capture_output=True, text=True)
    if 'not found' in result.stdout:
        raise SystemExit(f'Missing libraries for {path}:\n{result.stdout}')
    checked += 1
print(f'Checked {checked} ELF binaries/libraries: no missing dependencies')
PY
# Upstream GLIM's help branches return 1 after printing their usage.
for executable in map_editor offline_viewer; do
  status=0
  output="$(ros2 run glim_ros "$executable" --help 2>&1)" || status=$?
  printf '%s\n' "$output"
  [[ "$status" -le 1 && "$output" == *"produce help message"* ]]
done
ros2 launch static_tf_publish static_tf_publish.launch.py --show-args
