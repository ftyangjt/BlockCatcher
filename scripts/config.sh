#!/usr/bin/env bash
# Resolve a workspace config, preferring the site-specific copy.
blockcatcher_config() {
  local config_root
  config_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../config" && pwd)"
  if [[ -e "$config_root/local/$1" ]]; then
    printf '%s\n' "$config_root/local/$1"
  else
    printf '%s\n' "$config_root/defaults/$1"
  fi
}
