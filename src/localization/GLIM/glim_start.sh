#!/bin/bash

# ============================================================
#  glim_start.sh — GLIM 里程计一键启动与管理脚本
# ============================================================
#  功能:
#    默认: 启动 GLIM 里程计算法 (检测已运行则不再重复启动),
#          然后进入交互菜单选择功能:
#            1  -> 里程计监控 (卡尔曼滤波 + 滑动窗口异常检测 + CSV + 轨迹图)
#            2  -> 里程计打点 (交互式 YAML 记录)
#            1+2 -> 监控 + 打点
#
#    也支持命令行参数直接启动:
#      -m, --monitor   启动 GLIM 里程计监控程序
#      -w, --waypoint  启动里程计打点程序
#      --no-glim       不启动 GLIM，仅运行选中的功能
# ============================================================

set -e

# ---- 颜色 ----
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
BLUE='\033[0;34m'
NC='\033[0m'

# ---- 路径 ----
# 脚本所在目录: src/localization/GLIM/
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# 工作空间根目录
WORKSPACE_DIR="$(cd "$SCRIPT_DIR/../../.." && pwd)"
source "$WORKSPACE_DIR/scripts/config.sh" || exit 1
# 输出目录 (均在 GLIM 目录内)
GLIM_PATH_DIR="$WORKSPACE_DIR/data/glim_diagnostics/path"
GLIM_POINTS_DIR="$WORKSPACE_DIR/data/glim_diagnostics/points"

# ---- 默认参数 ----
START_MONITOR=false
START_WAYPOINT=false
NO_GLIM=false
GLIM_CONFIG_PATH=""
OUTPUT_DIR=""
USE_INTERACTIVE=true   # 默认进入交互菜单

# ---- 帮助信息 ----
show_help() {
    echo -e "${CYAN}============================================${NC}"
    echo -e "${CYAN}   GLIM 里程计一键启动与管理脚本${NC}"
    echo -e "${CYAN}============================================${NC}"
    echo ""
    echo "用法: $0 [选项]"
    echo ""
    echo "选项:"
    echo "  -m, --monitor        直接启动 GLIM 里程计监控程序 (跳过交互菜单)"
    echo "  -w, --waypoint       直接启动里程计打点程序 (跳过交互菜单)"
    echo "  --no-glim            不启动 GLIM 算法，仅运行监控/打点功能"
    echo "  -c, --config PATH    指定 GLIM 配置目录 (默认: 本机覆盖或 config/defaults/glim_cpu)"
    echo "  -o, --output DIR     指定输出目录 (默认: data/glim_diagnostics/ 下的 path/ 和 points/)"
    echo "  -h, --help           显示此帮助信息"
    echo ""
    echo "交互菜单 (无 -m/-w 时自动进入):"
    echo "  1    -> 启动里程计监控程序 (数据保存在 data/glim_diagnostics/path/)"
    echo "  2    -> 启动里程计打点程序 (数据保存在 data/glim_diagnostics/points/)"
    echo "  1+2  -> 同时启动监控 + 打点"
    echo "  q    -> 退出 (保持 GLIM 运行)"
    echo ""
    echo "示例:"
    echo "  $0                    # 启动 GLIM，然后进入交互菜单选择功能"
    echo "  $0 -m                 # 启动 GLIM + 监控程序 (跳过菜单)"
    echo "  $0 -w                 # 启动 GLIM + 打点程序 (跳过菜单)"
    echo "  $0 -m -w              # 启动 GLIM + 监控 + 打点 (跳过菜单)"
    echo "  $0 --no-glim          # 不启动 GLIM，进入交互菜单"
    echo ""
}

# ---- 解析命令行参数 ----
while [[ $# -gt 0 ]]; do
    case "$1" in
        -m|--monitor)
            START_MONITOR=true
            USE_INTERACTIVE=false   # 命令行指定了功能则跳过菜单
            shift
            ;;
        -w|--waypoint)
            START_WAYPOINT=true
            USE_INTERACTIVE=false
            shift
            ;;
        --no-glim)
            NO_GLIM=true
            shift
            ;;
        -c|--config)
            GLIM_CONFIG_PATH="$2"
            shift 2
            ;;
        -o|--output)
            OUTPUT_DIR="$2"
            shift 2
            ;;
        -h|--help)
            show_help
            exit 0
            ;;
        *)
            echo -e "${RED}未知选项: $1${NC}"
            show_help
            exit 1
            ;;
    esac
done

# ---- 默认值 ----
GLIM_CONFIG_PATH="${GLIM_CONFIG_PATH:-$(blockcatcher_config glim_cpu)}"
# -o 可覆盖诊断输出目录。
if [ -z "$OUTPUT_DIR" ]; then
    MONITOR_OUTPUT_DIR="$GLIM_PATH_DIR"
    WAYPOINT_OUTPUT_DIR="$GLIM_POINTS_DIR"
else
    MONITOR_OUTPUT_DIR="$OUTPUT_DIR/path"
    WAYPOINT_OUTPUT_DIR="$OUTPUT_DIR/points"
fi

# ================================================================
#  辅助函数
# ================================================================

# 检查 ROS2 环境
check_ros2() {
    if [ -z "$ROS_DISTRO" ]; then
        echo -e "${RED}[错误] 未检测到 ROS2 环境，请先 source ROS2${NC}"
        echo "  例如: source /opt/ros/humble/setup.bash"
        exit 1
    fi
    echo -e "${GREEN}[OK] ROS2 环境: $ROS_DISTRO${NC}"
}

# 检查 GLIM 是否已在运行
is_glim_running() {
    if ros2 node list 2>/dev/null | grep -q "glim_ros"; then
        return 0  # 正在运行
    else
        return 1  # 未运行
    fi
}

# 检查并等待 GLIM 话题就绪
wait_for_glim_topic() {
    local topic="${1:-/glim_ros/pose_corrected}"
    local timeout="${2:-30}"
    local elapsed=0

    echo -e "${YELLOW}[等待] 等待 GLIM 话题 $topic 就绪...${NC}"
    while [ $elapsed -lt $timeout ]; do
        if ros2 topic list 2>/dev/null | grep -q "$topic"; then
            echo -e "${GREEN}[OK] GLIM 话题 $topic 已就绪${NC}"
            return 0
        fi
        sleep 1
        elapsed=$((elapsed + 1))
        if [ $((elapsed % 5)) -eq 0 ]; then
            echo -e "${YELLOW}   ... 已等待 ${elapsed}s${NC}"
        fi
    done
    echo -e "${RED}[错误] 超时: GLIM 话题 $topic 未在 ${timeout}s 内就绪${NC}"
    return 1
}

# 启动 GLIM 里程计算法
start_glim() {
    echo ""
    echo -e "${CYAN}============================================${NC}"
    echo -e "${CYAN}  启动 GLIM 里程计算法${NC}"
    echo -e "${CYAN}============================================${NC}"

    if is_glim_running; then
        echo -e "${GREEN}[跳过] GLIM 已在运行中，不重复启动${NC}"
        echo -e "${GREEN}  运行中的 GLIM 节点:${NC}"
        ros2 node list 2>/dev/null | grep glim || true
        return 0
    fi

    # 检查配置文件
    if [ ! -d "$GLIM_CONFIG_PATH" ]; then
        echo -e "${RED}[错误] GLIM 配置目录不存在: $GLIM_CONFIG_PATH${NC}"
        echo -e "${RED}       请使用 -c 指定正确的配置目录${NC}"
        echo ""
        echo -e "${YELLOW}提示: 可使用 --no-glim 跳过 GLIM 启动并仅使用其他功能${NC}"
        return 1
    fi

    echo -e "${GREEN}[启动] ros2 run glim_ros glim_rosnode --ros-args -p config_path:=$GLIM_CONFIG_PATH${NC}"
    
    # 在后台启动 GLIM
    local dump_dir="$WORKSPACE_DIR/data/dump_$(date +%Y%m%d_%H%M%S)"
    mkdir -p "$(dirname "$dump_dir")" || return 1
    ros2 run glim_ros glim_rosnode --ros-args -p config_path:="$GLIM_CONFIG_PATH" -p dump_path:="$dump_dir" &
    GLIM_PID=$!
    echo -e "${GREEN}  GLIM PID: $GLIM_PID${NC}"

    # 等待话题就绪
    sleep 2
    wait_for_glim_topic "/glim_ros/pose_corrected" 30
}

# 启动监控程序 (Feature 1)
start_monitor() {
    echo ""
    echo -e "${CYAN}============================================${NC}"
    echo -e "${CYAN}  [1] 启动 GLIM 里程计监控程序${NC}"
    echo -e "${CYAN}      卡尔曼滤波 + 滑动窗口异常检测${NC}"
    echo -e "${CYAN}      CSV 记录 + 轨迹图${NC}"
    echo -e "${CYAN}============================================${NC}"

    local script="$SCRIPT_DIR/glim_odom_monitor.py"
    
    if [ ! -f "$script" ]; then
        echo -e "${RED}[错误] 监控脚本不存在: $script${NC}"
        return 1
    fi

    mkdir -p "$MONITOR_OUTPUT_DIR"

    echo -e "${GREEN}[启动] python3 $script --output $MONITOR_OUTPUT_DIR${NC}"
    python3 "$script" --output "$MONITOR_OUTPUT_DIR" &
    MONITOR_PID=$!
    echo -e "${GREEN}  监控 PID: $MONITOR_PID${NC}"
    echo -e "${GREEN}  输出目录: $MONITOR_OUTPUT_DIR/${NC}"
    echo -e "${YELLOW}  (监控在后台运行，日志输出到终端)${NC}"
}

# 启动打点程序 (Feature 2)
start_waypoint() {
    echo ""
    echo -e "${CYAN}============================================${NC}"
    echo -e "${CYAN}  [2] 启动 GLIM 里程计打点程序${NC}"
    echo -e "${CYAN}      交互式 YAML 记录${NC}"
    echo -e "${CYAN}============================================${NC}"

    local script="$SCRIPT_DIR/glim_waypoint_recorder.py"
    
    if [ ! -f "$script" ]; then
        echo -e "${RED}[错误] 打点脚本不存在: $script${NC}"
        return 1
    fi

    mkdir -p "$WAYPOINT_OUTPUT_DIR"

    echo -e "${GREEN}[启动] python3 $script --output $WAYPOINT_OUTPUT_DIR${NC}"
    echo -e "${YELLOW}============================================${NC}"
    echo -e "${YELLOW}  打点程序已启动！${NC}"
    echo -e "${YELLOW}  命令: yes=记录 | list=列表 | status=状态 | quit=退出${NC}"
    echo -e "${YELLOW}  输出目录: $WAYPOINT_OUTPUT_DIR/${NC}"
    echo -e "${YELLOW}============================================${NC}"
    echo ""
    python3 "$script" --output "$WAYPOINT_OUTPUT_DIR"
    # 注: 打点程序是交互式的，运行在前台，退出后才返回
}

# ---- 清理函数 ----
cleanup() {
    echo ""
    echo -e "${YELLOW}[清理] 正在关闭...${NC}"
    
    # 清理后台进程
    if [ -n "${MONITOR_PID:-}" ] && kill -0 "$MONITOR_PID" 2>/dev/null; then
        echo -e "${YELLOW}  关闭监控程序 (PID: $MONITOR_PID)${NC}"
        kill "$MONITOR_PID" 2>/dev/null || true
        wait "$MONITOR_PID" 2>/dev/null || true
    fi
    
    if [ -n "${GLIM_PID:-}" ] && kill -0 "$GLIM_PID" 2>/dev/null; then
        echo -e "${YELLOW}  关闭 GLIM (PID: $GLIM_PID)${NC}"
        kill "$GLIM_PID" 2>/dev/null || true
        wait "$GLIM_PID" 2>/dev/null || true
    fi
    
    echo -e "${GREEN}[完成] 所有进程已关闭${NC}"
    exit 0
}

# ---- 信号处理 ----
trap cleanup SIGINT SIGTERM

# ================================================================
#  交互菜单
# ================================================================
show_interactive_menu() {
    echo ""
    echo -e "${BLUE}╔══════════════════════════════════════════╗${NC}"
    echo -e "${BLUE}║          GLIM 功能选择菜单               ║${NC}"
    echo -e "${BLUE}╠══════════════════════════════════════════╣${NC}"
    echo -e "${BLUE}║                                          ║${NC}"
    echo -e "${BLUE}║  ${GREEN}1${BLUE}   -> 里程计监控程序                       ║${NC}"
    echo -e "${BLUE}║      (卡尔曼滤波 + 滑动窗口 + CSV + 图)  ║${NC}"
    echo -e "${BLUE}║      输出: data/glim_diagnostics/path/   ║${NC}"
    echo -e "${BLUE}║                                          ║${NC}"
    echo -e "${BLUE}║  ${GREEN}2${BLUE}   -> 里程计打点程序                       ║${NC}"
    echo -e "${BLUE}║      (交互式 YAML 记录)                  ║${NC}"
    echo -e "${BLUE}║      输出: data/glim_diagnostics/points/ ║${NC}"
    echo -e "${BLUE}║                                          ║${NC}"
    echo -e "${BLUE}║  ${GREEN}1+2${BLUE} -> 监控 + 打点 (同时启动)              ║${NC}"
    echo -e "${BLUE}║                                          ║${NC}"
    echo -e "${BLUE}║  ${YELLOW}s${BLUE}   -> 查看当前状态                        ║${NC}"
    echo -e "${BLUE}║  ${YELLOW}q${BLUE}   -> 退出 (保持 GLIM 运行)               ║${NC}"
    echo -e "${BLUE}║  ${YELLOW}Q${BLUE}   -> 退出并关闭所有进程                  ║${NC}"
    echo -e "${BLUE}║                                          ║${NC}"
    echo -e "${BLUE}╚══════════════════════════════════════════╝${NC}"
    echo ""
}

# 显示当前状态
show_status() {
    echo ""
    echo -e "${CYAN}──── 当前状态 ────${NC}"
    
    # GLIM 状态
    if is_glim_running; then
        echo -e "  GLIM:        ${GREEN}运行中${NC}"
        ros2 node list 2>/dev/null | grep glim | while read -r node; do
            echo -e "               ├─ $node"
        done || true
    else
        echo -e "  GLIM:        ${RED}未运行${NC}"
    fi
    
    # 监控状态
    if [ -n "${MONITOR_PID:-}" ] && kill -0 "$MONITOR_PID" 2>/dev/null; then
        echo -e "  监控程序:    ${GREEN}运行中${NC} (PID: $MONITOR_PID)"
        echo -e "  监控输出:    $MONITOR_OUTPUT_DIR"
    else
        echo -e "  监控程序:    ${YELLOW}未启动${NC}"
    fi

    # 打点输出目录
    echo -e "  打点输出:    $WAYPOINT_OUTPUT_DIR"
    
    # 话题状态
    if ros2 topic list 2>/dev/null | grep -q "/glim_ros/pose_corrected"; then
        echo -e "  位姿话题:    ${GREEN}/glim_ros/pose_corrected 可用${NC}"
    else
        echo -e "  位姿话题:    ${RED}/glim_ros/pose_corrected 不可用${NC}"
    fi
    
    echo ""
}

# ================================================================
#  主流程
# ================================================================

main() {
    echo -e "${GREEN}======================================${NC}"
    echo -e "${GREEN}   GLIM 启动脚本${NC}"
    echo -e "${GREEN}   $(date '+%Y-%m-%d %H:%M:%S')${NC}"
    echo -e "${GREEN}   脚本目录: $SCRIPT_DIR${NC}"
    echo -e "${GREEN}======================================${NC}"

    # 1. 检查环境
    check_ros2

    # 2. Source 工作空间
    if [ -f "$WORKSPACE_DIR/install/setup.bash" ]; then
        echo -e "${YELLOW}[Source] 工作空间...${NC}"
        source "$WORKSPACE_DIR/install/setup.bash"
    fi

    # 3. 如果不加 --no-glim，则启动 GLIM
    if [ "$NO_GLIM" = false ]; then
        if ! start_glim; then
            # GLIM 启动失败
            echo -e "${YELLOW}[提示] GLIM 启动失败，仍可进入菜单使用其他功能${NC}"
        fi
    else
        echo -e "${YELLOW}[跳过] 未启动 GLIM (--no-glim)${NC}"
        
        if ! ros2 topic list 2>/dev/null | grep -q "/glim_ros/pose_corrected"; then
            echo -e "${YELLOW}[警告] GLIM 话题 /glim_ros/pose_corrected 未检测到${NC}"
            echo -e "${YELLOW}         监控/打点程序将等待话题出现...${NC}"
        fi
    fi

    # 4. 如果命令行指定了 -m/-w，直接启动对应功能 (兼容旧用法)
    if [ "$USE_INTERACTIVE" = false ]; then
        if [ "$START_MONITOR" = true ]; then
            start_monitor
        fi
        if [ "$START_WAYPOINT" = true ]; then
            start_waypoint
        fi
        # 等待后台进程
        if [ -n "${MONITOR_PID:-}" ]; then
            wait "$MONITOR_PID" 2>/dev/null || true
        fi
        if [ -n "${GLIM_PID:-}" ]; then
            wait "$GLIM_PID" 2>/dev/null || true
        fi
        return
    fi

    # 5. 交互菜单循环
    while true; do
        show_interactive_menu
        
        echo -n -e "${GREEN}请输入选项: ${NC}"
        read -r CHOICE
        
        case "$CHOICE" in
            1)
                # 仅启动监控 (后台)
                start_monitor
                ;;
            2)
                # 启动打点 (前台交互)
                start_waypoint
                # 打点程序退出后回到菜单
                ;;
            "1+2"|"1 2"|"1,2"|"1、2"|"1和2")
                # 同时启动监控 + 打点
                start_monitor
                sleep 1
                start_waypoint
                # 打点程序退出后回到菜单
                ;;
            s|S|status)
                show_status
                ;;
            q|Q|quit|exit)
                echo ""
                if [ "$CHOICE" = "Q" ]; then
                    # 大写 Q: 关闭所有进程
                    echo -e "${YELLOW}[退出] 正在关闭所有进程...${NC}"
                    cleanup
                else
                    # 小写 q: 保持 GLIM 运行
                    echo -e "${GREEN}[退出] GLIM 保持在后台运行${NC}"
                    if [ -n "${MONITOR_PID:-}" ] && kill -0 "$MONITOR_PID" 2>/dev/null; then
                        echo -e "${GREEN}         监控程序也在后台运行 (PID: $MONITOR_PID)${NC}"
                        echo -e "${GREEN}         输出目录: $MONITOR_OUTPUT_DIR${NC}"
                    fi
                    echo -e "${GREEN}         打点程序已退出${NC}"
                    echo ""
                    exit 0
                fi
                ;;
            *)
                echo -e "${RED}无效选项: '$CHOICE'${NC}"
                echo -e "${YELLOW}有效选项: 1 / 2 / 1+2 / s(状态) / q(退出) / Q(全部关闭)${NC}"
                sleep 1
                ;;
        esac
    done
}

# 运行主函数
main
