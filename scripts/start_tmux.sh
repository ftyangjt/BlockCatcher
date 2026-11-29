#!/usr/bin/env bash
set -euo pipefail
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
session=blockcatcher
action="${1:-start}"

# Internal entry point: wait for actual sensor messages before starting GLIM.
if [[ "$action" == _glim ]]; then
  set +u  # ROS setup scripts do not support nounset.
  source "$repo_root/scripts/env.sh"
  set -u
  python3 - <<'PY'
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, Imu
rclpy.init()
node = rclpy.create_node('blockcatcher_startup_wait')
received = set()
subs = [node.create_subscription(typ, topic, lambda msg, t=topic: received.add(t),
                                 qos_profile_sensor_data)
        for typ, topic in [(PointCloud2, '/livox/lidar'), (Imu, '/livox/imu')]]
print('等待雷达点云和 IMU 实际数据（最多 30 秒）……', flush=True)
deadline = time.monotonic() + 30
while len(received) < 2 and time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.2)
node.destroy_node()
rclpy.shutdown()
if len(received) < 2:
    raise SystemExit('未收到完整雷达数据，请检查 lidar 窗口和网络配置。')
print('点云和 IMU 已就绪，启动 GLIM。', flush=True)
PY
  exec bash "$repo_root/scripts/start_glim.sh"
fi

command -v tmux >/dev/null || { echo '请先安装 tmux：sudo apt-get install tmux' >&2; exit 1; }
attach_session() {
  if [[ -n "${TMUX:-}" ]]; then
    tmux switch-client -t "=$session"
  elif [[ -t 0 && -t 1 ]]; then
    tmux attach-session -t "=$session"
  else
    printf '会话已在后台运行。查看：tmux attach -t %s\n' "$session"
  fi
}
case "$action" in
  start|--detach)
    /usr/bin/python3 -c 'import aiohttp' 2>/dev/null || { echo '请先安装网页依赖：sudo apt-get install python3-aiohttp' >&2; exit 1; }
    if ! tmux has-session -t "=$session" 2>/dev/null; then
      for file in scripts/start_lidar.sh scripts/start_glim.sh config/local/MID360_config.json config/local/glim_cpu/config.json install/local_setup.bash; do
        [[ -f "$repo_root/$file" ]] || { printf '缺少文件：%s\n' "$repo_root/$file" >&2; exit 1; }
      done
      # Keep finished panes visible so startup failures can be inspected.
      tmux new-session -d -s "$session" -n lidar -c "$repo_root"
      tmux set-option -w -t "$session:lidar" remain-on-exit on
      printf -v lidar_cmd 'bash %q' "$repo_root/scripts/start_lidar.sh"
      tmux send-keys -t "$session:lidar.0" -l "exec $lidar_cmd"
      tmux send-keys -t "$session:lidar.0" Enter
      printf -v glim_cmd 'bash %q _glim' "$repo_root/scripts/start_tmux.sh"
      tmux new-window -d -t "$session:" -n glim -c "$repo_root"
      tmux set-option -w -t "$session:glim" remain-on-exit on
      tmux send-keys -t "$session:glim.0" -l "exec $glim_cmd"
      tmux send-keys -t "$session:glim.0" Enter
      tmux select-window -t "$session:glim"
      printf '已启动 %s：lidar 雷达驱动 / glim 定位建图。\n' "$session"
    else
      echo '会话已存在，复用当前会话。'
    fi
    if ! tmux list-windows -t "=$session" -F '#{window_name}' | rg -qx monitor; then
      printf -v monitor_cmd 'exec bash %q' "$repo_root/scripts/start_monitor.sh"
      tmux new-window -d -t "$session:" -n monitor -c "$repo_root"
      tmux set-option -w -t "$session:monitor" remain-on-exit on
      tmux send-keys -t "$session:monitor.0" -l "$monitor_cmd"
      tmux send-keys -t "$session:monitor.0" Enter
    fi
    echo '位置监测：http://127.0.0.1:8080（远程使用 SSH 转发 8080 端口）'
    [[ "$action" == --detach ]] || attach_session
    ;;
  attach) attach_session ;;
  stop)
    tmux has-session -t "=$session" 2>/dev/null || { echo '会话未运行。'; exit 0; }
    # Let GLIM finish optimization and save before stopping the sensor.
    tmux send-keys -t "$session:glim.0" C-c
    for ((i=0; i<45; i++)); do
      [[ "$(tmux display-message -p -t "$session:glim.0" '#{pane_dead}')" == 1 ]] && break
      sleep 1
    done
    if [[ "$(tmux display-message -p -t "$session:glim.0" '#{pane_dead}')" != 1 ]]; then
      echo 'GLIM 尚未退出，保留会话。请查看 glim 窗口，等待保存后再次 stop。' >&2
      exit 1
    fi
    tmux send-keys -t "$session:lidar.0" C-c
    tmux send-keys -t "$session:monitor.0" C-c 2>/dev/null || true
    sleep 2
    tmux kill-session -t "=$session"
    echo 'GLIM 已退出，雷达已停止，会话已关闭。地图目录见 GLIM 启动输出。'
    ;;
  *) echo '用法：bash scripts/start_tmux.sh [start|--detach|attach|stop]' >&2; exit 2 ;;
esac
