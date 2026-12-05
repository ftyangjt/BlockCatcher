#!/usr/bin/env bash
set -euo pipefail
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
node_scripts="$repo_root/scripts/nodes"
source "$repo_root/scripts/config.sh"
session=blockcatcher
action="${1:-start}"

# Internal entry point: wait for actual sensor messages before starting GLIM.
if [[ "$action" == _glim ]]; then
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
  exec bash "$node_scripts/start_glim.sh"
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
run_pane() {
  local name="$1" command
  shift
  printf -v command '%q ' bash -c 'source "$1" && shift && exec "$@"' \
    blockcatcher "$repo_root/scripts/env_wired.sh" bash "$@"
  tmux set-option -w -t "$session:$name" remain-on-exit on
  tmux send-keys -t "$session:$name.0" -l "exec $command"
  tmux send-keys -t "$session:$name.0" Enter
}
ensure_window() {
  local name="$1" script="$2"
  shift 2
  if tmux list-windows -t "=$session" -F '#{window_name}' | grep -Fxq "$name"; then
    return
  fi
  tmux new-window -d -t "$session:" -n "$name" -c "$repo_root"
  run_pane "$name" "$node_scripts/$script" "$@"
}
case "$action" in
  start|--detach)
    /usr/bin/python3 -c 'import aiohttp' 2>/dev/null || { echo '请先安装网页依赖：sudo apt-get install python3-aiohttp' >&2; exit 1; }
    yolo_args=(headless:=true "model:=${BLOCKCATCHER_CUBE_MODEL:-nano640}")
    if [[ -n "${BLOCKCATCHER_SLOTS_CONFIG:-}" ]]; then
      slots_config="$(realpath -e -- "$BLOCKCATCHER_SLOTS_CONFIG")"
      yolo_args+=("slots_config:=$slots_config")
    else
      building_spots_config="$(blockcatcher_config building_spots.yaml)"
      [[ -f "$building_spots_config" ]] || { printf '缺少文件：%s\n' "$building_spots_config" >&2; exit 1; }
      yolo_args+=("building_spots_config:=$building_spots_config")
    fi
    if ! tmux has-session -t "=$session" 2>/dev/null; then
      for file in "$node_scripts/start_lidar.sh" "$node_scripts/start_glim.sh" \
        "$node_scripts/start_d455_static_tf.sh" "$repo_root/install/local_setup.bash" \
        "$(blockcatcher_config MID360_config.json)" "$(blockcatcher_config glim_cpu)/config.json" \
        "$(blockcatcher_config d455_static_tf.yaml)"; do
        [[ -f "$file" ]] || { printf '缺少文件：%s\n' "$file" >&2; exit 1; }
      done
      allow_remote_ros="${BLOCKCATCHER_ALLOW_REMOTE_ROS:-0}"
      fastdds_config="$(blockcatcher_config fastdds-wired.xml)"
      if [[ "$allow_remote_ros" == 1 && ! -f "$fastdds_config" ]]; then
        printf '缺少 Fast DDS 配置：%s\n' "$fastdds_config" >&2
        exit 1
      fi
      # Keep finished panes visible so startup failures can be inspected.
      tmux new-session -d -s "$session" -n lidar -c "$repo_root" \
        -e "BLOCKCATCHER_ALLOW_REMOTE_ROS=$allow_remote_ros"
      run_pane lidar "$node_scripts/start_lidar.sh"
      tmux new-window -d -t "$session:" -n glim -c "$repo_root"
      run_pane glim "$repo_root/start.sh" _glim
      tmux select-window -t "$session:glim"
    else
      echo '会话已存在，复用当前会话。'
    fi
    ensure_window static_tf start_d455_static_tf.sh
    ensure_window yolo start_cube_seg_demo.sh "${yolo_args[@]}"
    ensure_window monitor start_monitor.sh
    printf '%s 窗口：lidar 雷达驱动 / glim 定位建图 / static_tf 相机外参 / yolo 立方体检测 / monitor 网页监测。\n' "$session"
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
    for window in yolo monitor static_tf; do
      tmux send-keys -t "$session:$window.0" C-c 2>/dev/null || true
    done
    sleep 2
    tmux kill-session -t "=$session"
    echo 'GLIM 已退出，雷达、静态 TF、YOLO 和网页服务已停止。地图目录见 GLIM 启动输出。'
    ;;
  *) echo '用法：./start.sh [start|--detach|attach|stop]' >&2; exit 2 ;;
esac
