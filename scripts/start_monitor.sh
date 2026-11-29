#!/usr/bin/env bash
set -e
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$repo_root/scripts/env.sh"
exec /usr/bin/python3 "$repo_root/monitor/server.py" "$@"
