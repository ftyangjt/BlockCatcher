#!/usr/bin/env bash
set -eo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$root/scripts/env.sh"

if [[ $# -eq 0 ]]; then
  set -- /livox/lidar
fi

exec ros2 topic hz --wall-time "$@"
