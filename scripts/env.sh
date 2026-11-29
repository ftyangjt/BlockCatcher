#!/usr/bin/env bash
# Source this file before building or running workspace nodes.
_blockcatcher_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [[ "${BLOCKCATCHER_SKIP_OVERLAY:-0}" != 1 && -f "$_blockcatcher_root/install/local_setup.bash" ]]; then
  source "$_blockcatcher_root/install/local_setup.bash"
fi
unset _blockcatcher_root
