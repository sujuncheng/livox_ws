#!/bin/bash
# Shared supervisor for the two workspace entry points.
set -u
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)" || exit 1
cd "$SCRIPT_DIR" || exit 1
case "$1" in
    lio)   ENTRY=start_px4_LIO.sh; BRIDGE=true;  TARGET=(fast_lio mapping_mid360.launch) ;;
    calib) ENTRY=start_calibration.sh; BRIDGE=false; TARGET=(lidar_imu_init livox_mid360.launch) ;;
    *) exit 2 ;;
esac
MODE="$1"
shift
RVIZ_ENABLE="false"
LIVOX_LAUNCH="msg_MID360s.launch"
FCU_URL="/dev/ttyACM0:921600"
IGNORE_IMU_RATE="false"

usage() {
    echo "Usage: bash $ENTRY [--mid360|--mid360s] [--fcu <url>] [--rviz] [--ignore-imu-rate]"
}

while [ $# -gt 0 ]; do
    case "$1" in
        --rviz)
            RVIZ_ENABLE="true"
            ;;
        --mid360)
            LIVOX_LAUNCH="msg_MID360.launch"
            ;;
        --mid360s)
            LIVOX_LAUNCH="msg_MID360s.launch"
            ;;
        --fcu)
            if [ $# -lt 2 ] || [ -z "$2" ]; then
                echo "[ERROR] --fcu 需要指定飞控地址，例如: --fcu /dev/ttyACM0:921600"
                exit 1
            fi
            FCU_URL="$2"
            shift
            ;;
        --fcu=*)
            FCU_URL="${1#*=}"
            ;;
        --ignore-imu-rate)
            IGNORE_IMU_RATE="true"
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "[ERROR] 未知参数: $1"
            usage
            exit 1
            ;;
    esac
    shift
done

if [ ! -f "${SCRIPT_DIR}/devel/setup.bash" ]; then
    echo "[ERROR] 未找到 devel/setup.bash，请先在工作空间根目录执行编译："
    echo "        catkin_make  或  bash src/livox_ros_driver2/build.sh"
    exit 1
fi

set +u
# shellcheck disable=SC1090
source "${SCRIPT_DIR}/devel/setup.bash" || exit 1
set -u

# ---- 上电预检 1：防止重复启动 ----
if [ -z "$FCU_URL" ]; then
    usage
    exit 1
fi
mkdir -p logs || exit 1
exec 9>logs/launch.lock
if ! flock -n 9; then
    echo "[ERROR] 同一工作空间已有建图或标定脚本在运行。"
    exit 1
fi
if NODES="$(timeout 3 rosnode list 2>/dev/null)"; then
    EXISTING_NODES="$(grep -E '^/(mavros|livox_lidar_publisher2|laserMapping|laserMapping_c|px4_realsense_bridge_node)$' <<<"$NODES" || true)"
    if [ -n "${EXISTING_NODES}" ]; then
        echo "[ERROR] 检测到以下相关 ROS 节点已在运行，请先关闭后再启动："
        echo "${EXISTING_NODES}"
        exit 1
    fi
fi
if pgrep -f '^([^ ]*/)?(livox_ros_driver2_node|fastlio_mapping(_c)?|px4_realsense_bridge_node|mavros_node)( |$)' >/dev/null 2>&1; then
    echo "[ERROR] 检测到残留的 Livox/FAST-LIO/Bridge 进程，请先清理后再启动。"
    exit 1
fi

# ---- 上电预检 2：飞控串口设备与权限检查 ----
if [[ "${FCU_URL}" == /dev/* ]]; then
    FCU_DEV="${FCU_URL%%:*}"
    if [ ! -e "${FCU_DEV}" ]; then
        echo "[ERROR] 未找到飞控串口设备: ${FCU_DEV}"
        echo "        请检查飞控 USB/串口接线，或通过 --fcu 指定正确设备（如 --fcu /dev/ttyTHS1:921600）。"
        exit 1
    fi
    if [ ! -r "${FCU_DEV}" ] || [ ! -w "${FCU_DEV}" ]; then
        echo "[ERROR] 当前用户无 ${FCU_DEV} 读写权限。"
        echo "        请执行: sudo usermod -aG dialout \$USER  并重新登录后重试。"
        exit 1
    fi
fi

LOG_DIR="${SCRIPT_DIR}/logs"
mkdir -p "${LOG_DIR}"
TIMESTAMP="$(date +%Y%m%d_%H%M%S)"
MAVROS_LOG="${LOG_DIR}/${MODE}_mavros_${TIMESTAMP}.log"
LIVOX_LOG="${LOG_DIR}/${MODE}_livox_${TIMESTAMP}.log"

PIDS=()
cleanup() {
    trap - EXIT
    trap '' INT TERM HUP
    # Terminate only our own launchers. Let roslaunch reap its child processes.
    local pid
    for pid in "${PIDS[@]}"; do
        kill -TERM "$pid" 2>/dev/null || true
    done
    for pid in "${PIDS[@]}"; do
        wait "$pid" 2>/dev/null || true
    done
    echo "[INFO] 已退出。日志保存在 $MAVROS_LOG 和 $LIVOX_LOG"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

echo "[1/3] 启动 MAVROS，里程计桥接 enable_bridge:=$BRIDGE"
roslaunch px4_realsense_bridge bridge_mavros.launch fcu_url:="$FCU_URL" enable_bridge:="$BRIDGE" >"$MAVROS_LOG" 2>&1 &
MAVROS_PID=$!
PIDS+=("$MAVROS_PID")

echo "[INFO] 等待 MAVROS 并请求 200 Hz HIGHRES_IMU 数据..."
IMU_RATE_REQUESTED=false
for _ in $(seq 1 15); do
    if ! kill -0 "${MAVROS_PID}" 2>/dev/null; then
        echo "[ERROR] MAVROS 启动失败，最近日志如下："
        tail -n 20 "${MAVROS_LOG}"
        exit 1
    fi
    if timeout 2 rosservice list 2>/dev/null | grep -q "^/mavros/set_message_interval$"; then
        if timeout 3 rosservice call /mavros/set_message_interval 105 200 2>/dev/null | grep -q "success: True"; then
            echo "[INFO] 已请求 HIGHRES_IMU 200 Hz，实际接收频率以预检为准。"
            IMU_RATE_REQUESTED=true
            break
        fi
    fi
    sleep 1
done

if [ "${IMU_RATE_REQUESTED}" = false ]; then
    if [ "${IGNORE_IMU_RATE}" = true ]; then
        echo "[WARN] HIGHRES_IMU 频率请求失败（已指定 --ignore-imu-rate，继续启动）。"
    else
        echo "[ERROR] HIGHRES_IMU (105) 频率请求失败，中止启动！"
        echo "        请检查飞控供电、串口波特率与 MAVROS 连接日志: ${MAVROS_LOG}"
        echo "        （如确需跳过此检查用于离线调试，可附加 --ignore-imu-rate）"
        exit 1
    fi
fi

echo "[2/3] 后台启动 Livox 驱动 (${LIVOX_LAUNCH}，日志: ${LIVOX_LOG})..."
roslaunch --wait livox_ros_driver2 "${LIVOX_LAUNCH}" >"${LIVOX_LOG}" 2>&1 &
LIVOX_PID=$!
PIDS+=("$LIVOX_PID")
sleep 2

if ! kill -0 "${LIVOX_PID}" 2>/dev/null; then
    echo "[ERROR] Livox 驱动 (${LIVOX_LAUNCH}) 启动失败，最近日志如下："
    tail -n 20 "${LIVOX_LOG}"
    exit 1
fi
if ! kill -0 "${MAVROS_PID}" 2>/dev/null; then
    echo "[ERROR] MAVROS 在启动阶段异常退出，最近日志如下："
    tail -n 20 "${MAVROS_LOG}"
    exit 1
fi

# The command acknowledgement alone does not establish the received rate.
PREFLIGHT=()
if [ "$IGNORE_IMU_RATE" = true ]; then
    PREFLIGHT+=(--ignore-imu-rate)
fi
if ! timeout -k 2 15 python3 scripts/check_sensors.py "${PREFLIGHT[@]}"; then
    echo "[ERROR] 传感器数据预检失败，停止启动。"
    exit 1
fi
for pid in "${PIDS[@]}"; do
    if ! kill -0 "$pid" 2>/dev/null; then
        echo "[ERROR] 预检期间后台进程退出。"
        exit 1
    fi
done

echo "[3/3] 启动 ${TARGET[*]}，按 Ctrl+C 结束。"
if [ "$MODE" = calib ]; then
    echo "[INFO] 请等待精标定完成，结果保存在 src/LiDAR_IMU_Init/result/Initialization_result.txt"
fi
roslaunch --wait "${TARGET[@]}" rviz:="$RVIZ_ENABLE" &
PIDS+=("$!")
# A required node exiting stops the entire pipeline, including RViz.
wait -n
echo "[ERROR] 有关键进程退出，正在关闭其余节点。"
exit 1
