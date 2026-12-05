#!/usr/bin/env bash
set -e
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$repo_root/scripts/env.sh"
if (( $# == 0 )); then
  printf '%s\n' \
    '在查看网页的电脑上执行：ssh -N -L 8080:127.0.0.1:8080 用户名@机器人IP' \
    '保持 SSH 终端开启，在浏览器打开：http://127.0.0.1:8080'
fi
exec /usr/bin/python3 "$repo_root/monitor/server.py" "$@"
