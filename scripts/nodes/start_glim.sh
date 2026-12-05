#!/usr/bin/env bash
set -e
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$repo_root/scripts/config.sh"
config_dir="${1:-$(blockcatcher_config glim_cpu)}"
dump_dir="${2:-$repo_root/data/dump_$(date +%Y%m%d_%H%M%S)}"
if [[ ! -f "$config_dir/config.json" ]]; then
  printf '找不到 GLIM 配置目录：%s\n请先按照 docs/USAGE.md 创建 CPU 配置。\n' "$config_dir" >&2
  exit 1
fi
mkdir -p "$(dirname "$dump_dir")"
source "$repo_root/scripts/env.sh"
printf 'GLIM 配置：%s\n正常退出后保存到：%s\n' "$config_dir" "$dump_dir"
exec ros2 run glim_ros glim_rosnode --ros-args \
  -p config_path:="$config_dir" -p dump_path:="$dump_dir"
