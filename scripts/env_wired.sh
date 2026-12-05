#!/usr/bin/env bash
# Source in terminals that will communicate with BlockCatcher.
source "$(dirname "${BASH_SOURCE[0]}")/env.sh" || return

export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset FASTRTPS_DEFAULT_PROFILES_FILE
if [[ "${BLOCKCATCHER_ALLOW_REMOTE_ROS:-0}" == 1 ]]; then
  source "$(dirname "${BASH_SOURCE[0]}")/config.sh" || return
  export ROS_LOCALHOST_ONLY=0
  FASTRTPS_DEFAULT_PROFILES_FILE="$(blockcatcher_config fastdds-wired.xml)"
  export FASTRTPS_DEFAULT_PROFILES_FILE
fi
