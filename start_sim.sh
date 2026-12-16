#!/usr/bin/env bash
# 顺序启动 Gazebo -> publish_road.py -> plan -> control。
set -Eeuo pipefail

usage() {
    cat <<'EOF'
用法：./start_sim.sh [--headless]

默认打开 Gazebo 窗口，按顺序启动 Python、plan 和 control。
--headless  只启动 Gazebo 后台仿真，不打开窗口。
--help      显示本说明。

Ctrl+C 关闭本脚本启动的全部组件。日志保存在 log/simulation/。
可通过 SIM_STARTUP_TIMEOUT 设置每一步的就绪等待秒数，默认 45。
横穿箱体默认在仿真第 3 秒启动。示例：BOX_START_DELAY=5 ./start_sim.sh
EOF
}

HEADLESS=false
for option in "$@"; do
    case "$option" in
        --headless) HEADLESS=true ;;
        --help|-h) usage; exit 0 ;;
        *) printf '不支持的选项：%s\n' "$option" >&2; usage >&2; exit 2 ;;
    esac
done

PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
STARTUP_TIMEOUT="${SIM_STARTUP_TIMEOUT:-45}"
BOX_START_DELAY="${BOX_START_DELAY:-3.0}"
if [[ ! "$BOX_START_DELAY" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
    printf 'BOX_START_DELAY 必须是非负秒数。\n' >&2
    exit 2
fi
if [[ ! "$STARTUP_TIMEOUT" =~ ^[1-9][0-9]*$ ]]; then
    printf 'SIM_STARTUP_TIMEOUT 必须为正整数。\n' >&2
    exit 2
fi

for file in /opt/ros/jazzy/setup.bash "$PROJECT_ROOT/install/setup.bash" \
    "$PROJECT_ROOT/sim_examples/straight_road.sdf" \
    "$PROJECT_ROOT/sim_examples/publish_road.py"; do
    if [[ ! -f "$file" ]]; then
        printf '缺少文件：%s\n请先完成项目编译安装。\n' "$file" >&2
        exit 1
    fi
done

# ROS 环境脚本可能访问尚未定义的环境变量。
set +u
source /opt/ros/jazzy/setup.bash
source "$PROJECT_ROOT/install/setup.bash"
set -u
for command in gz ros2 python3 gdb setsid timeout flock; do
    if ! command -v "$command" >/dev/null 2>&1; then
        printf '缺少运行命令：%s\n' "$command" >&2
        exit 1
    fi
done

mkdir -p "$PROJECT_ROOT/log/simulation"
exec 9>"$PROJECT_ROOT/log/simulation/.startup.lock"
if ! flock -n 9; then
    printf '该工作区的启动脚本已经在运行，请先在原终端按 Ctrl+C 退出。\n' >&2
    exit 1
fi
RUN_LOG_DIR="$PROJECT_ROOT/log/simulation/$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$RUN_LOG_DIR"
export ROS_LOG_DIR="$RUN_LOG_DIR/ros"
export PYTHONDONTWRITEBYTECODE=1

declare -a PROCESS_PIDS=() PROCESS_NAMES=() PROCESS_LOGS=()
PROBE_PID=''

cleanup() {
    local status=$? pid alive deadline
    trap - EXIT INT TERM
    if [[ -n "$PROBE_PID" ]]; then
        kill -TERM -- "-$PROBE_PID" 2>/dev/null || true
        wait "$PROBE_PID" 2>/dev/null || true
    fi
    if ((${#PROCESS_PIDS[@]})); then
        printf '\n正在关闭 control、plan、Python 和 Gazebo……\n'
        # 所有进程都属于独立进程组，只清理本脚本启动的组件。
        for ((i=${#PROCESS_PIDS[@]}-1; i>=0; i--)); do
            kill -INT -- "-${PROCESS_PIDS[i]}" 2>/dev/null || true
        done
        deadline=$((SECONDS + 12))
        while ((SECONDS < deadline)); do
            alive=false
            for pid in "${PROCESS_PIDS[@]}"; do
                if kill -0 "$pid" 2>/dev/null; then alive=true; fi
            done
            if [[ "$alive" == false ]]; then break; fi
            sleep 0.2
        done
        for pid in "${PROCESS_PIDS[@]}"; do
            kill -TERM -- "-$pid" 2>/dev/null || true
        done
        sleep 0.5
        for pid in "${PROCESS_PIDS[@]}"; do
            kill -KILL -- "-$pid" 2>/dev/null || true
            wait "$pid" 2>/dev/null || true
        done
    fi
    printf '日志目录：%s\n' "$RUN_LOG_DIR"
    exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

check_processes() {
    local index
    for index in "${!PROCESS_PIDS[@]}"; do
        if ! kill -0 "${PROCESS_PIDS[index]}" 2>/dev/null; then
            printf '%s 已退出，最近的日志如下：\n' "${PROCESS_NAMES[index]}" >&2
            tail -n 20 "${PROCESS_LOGS[index]}" >&2 || true
            exit 1
        fi
    done
}

start_component() {
    local name=$1
    shift
    local logfile="$RUN_LOG_DIR/$name.log"
    setsid --wait "$@" </dev/null >"$logfile" 2>&1 &
    PROCESS_PIDS+=("$!")
    PROCESS_NAMES+=("$name")
    PROCESS_LOGS+=("$logfile")
    printf '已启动 %s，日志：%s\n' "$name" "$logfile"
}

wait_ready() {
    local description=$1
    shift
    printf '等待 %s……\n' "$description"
    setsid --wait timeout "${STARTUP_TIMEOUT}s" "$@" \
        </dev/null >/dev/null 2>"$RUN_LOG_DIR/readiness.log" &
    PROBE_PID=$!
    while kill -0 "$PROBE_PID" 2>/dev/null; do
        check_processes
        sleep 0.2
    done
    if wait "$PROBE_PID"; then
        PROBE_PID=''
        printf '%s 已就绪。\n' "$description"
    else
        PROBE_PID=''
        printf '等待 %s 超时或失败，请检查 %s 中的日志。\n' "$description" "$RUN_LOG_DIR" >&2
        tail -n 10 "$RUN_LOG_DIR/readiness.log" >&2 || true
        exit 1
    fi
}

wait_ros_topic() {
    wait_ready "$1" ros2 topic echo --no-daemon --once "$2" "$3"
}

printf '工作区：%s\n启动日志：%s\n' "$PROJECT_ROOT" "$RUN_LOG_DIR"
printf '\n[1/4] 启动 Gazebo\n'
# 暂停启动，等待 Python 接通关节控制，避免短延时被节点启动时间消耗。
GZ_OPTIONS=()
if [[ "$HEADLESS" == true ]]; then GZ_OPTIONS+=(-s); fi
start_component gazebo gz sim "${GZ_OPTIONS[@]}" "$PROJECT_ROOT/sim_examples/straight_road.sdf"
wait_ready 'Gazebo 仿真时钟' gz topic -e -n 1 -t /world/straight_road/clock

printf '\n[2/4] 启动道路、车辆、障碍物发布及控制转发\n'
start_component publish_road python3 "$PROJECT_ROOT/sim_examples/publish_road.py" \
    --ros-args -p "start_delay:=$BOX_START_DELAY"
wait_ready '横穿箱体控制' ros2 service call /straight_road_publisher/get_parameters \
    rcl_interfaces/srv/GetParameters '{names: [start_delay]}'
if ! gz service -s /world/straight_road/control --reqtype gz.msgs.WorldControl \
    --reptype gz.msgs.Boolean --timeout 5000 --req 'pause: false' | grep -q 'data: true'; then
    printf 'Gazebo 仿真启动失败。\n' >&2
    exit 1
fi
wait_ros_topic 'ROS 仿真时钟' /clock rosgraph_msgs/msg/Clock
wait_ros_topic '车辆定位' /localization igv_msgs/msg/Location
wait_ros_topic '道路参考线' /road_info/reference_line nav_msgs/msg/Path
wait_ros_topic '箱体障碍物' /obstacles/boxes igv_msgs/msg/ObstacleBoxArray

printf '\n[3/4] 启动 plan（XML 已启用 use_sim_time）\n'
start_component plan ros2 launch --noninteractive plan plan_gdb.launch.xml
wait_ros_topic '规划轨迹' /trajectory_path igv_msgs/msg/LocalTrajectory

printf '\n[4/4] 启动 control（XML 已启用 use_sim_time）\n'
start_component control ros2 launch --noninteractive control control_gdb.launch.xml
wait_ros_topic '仿真控制指令' /sim_cmd_vel geometry_msgs/msg/Twist

printf '\n全部组件已就绪，小车将按规划轨迹运行。按 Ctrl+C 关闭全部组件。\n'
while true; do
    check_processes
    sleep 1
done
