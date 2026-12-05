#!/usr/bin/env bash
set -e

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$repo_root/scripts/config.sh"
source "$repo_root/scripts/env.sh"

config_file="${1:-$(blockcatcher_config d455_static_tf.yaml)}"
exec ros2 run static_tf_publish static_tf_from_config.py \
  --ros-args -r __node:=d455_static_tf -p config_file:="$config_file"
