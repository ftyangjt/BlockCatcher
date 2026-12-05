#!/usr/bin/env bash
set -e

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$repo_root/scripts/config.sh"
config_file="${1:-$(blockcatcher_config MID360_config.json)}"
if [[ ! -f "$config_file" ]]; then
  printf '找不到雷达配置文件：%s\n请按照 docs/USAGE.md 配置雷达网络和 JSON 文件。\n' "$config_file" >&2
  exit 1
fi

source "$repo_root/scripts/env.sh"
exec ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args \
  -p user_config_path:="$config_file" \
  -p xfer_format:=0 \
  -p multi_topic:=0 \
  -p publish_freq:=10.0 \
  -p frame_id:=livox/lidar
