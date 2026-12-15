#!/bin/bash
# 一键启动 PX4 + Livox Mid360/Mid360s + LiDAR_IMU_Init 标定流程（支持无图形化 SSH 终端）
# 用法:
#   bash start_calibration.sh              # 默认使用 Mid360s、无界面启动（推荐用于 SSH，直接显示进度条）
#   bash start_calibration.sh --mid360     # 切换使用 Mid360 驱动配置
#   bash start_calibration.sh --rviz       # 开启 RViz 可视化（需图形桌面环境）

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}" || exit 1

RVIZ_ENABLE="false"
LIVOX_LAUNCH="msg_MID360s.launch"
for arg in "$@"; do
    case "$arg" in
        --rviz)
            RVIZ_ENABLE="true"
            ;;
        --mid360)
            LIVOX_LAUNCH="msg_MID360.launch"
            ;;
        --mid360s)
            LIVOX_LAUNCH="msg_MID360s.launch"
            ;;
        -h|--help)
            echo "Usage: bash start_calibration.sh [--mid360|--mid360s] [--rviz]"
            exit 0
            ;;
        *)
            echo "Unknown argument: $arg"
            echo "Usage: bash start_calibration.sh [--mid360|--mid360s] [--rviz]"
            exit 1
            ;;
    esac
done

if [ ! -f "${SCRIPT_DIR}/devel/setup.bash" ]; then
    echo "[ERROR] 未找到 devel/setup.bash，请先在工作空间根目录执行编译："
    echo "        catkin_make  或  bash src/livox_ros_driver2/build.sh"
    exit 1
fi

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/devel/setup.bash"

LOG_DIR="${SCRIPT_DIR}/logs"
mkdir -p "${LOG_DIR}"
TIMESTAMP="$(date +%Y%m%d_%H%M%S)"
MAVROS_LOG="${LOG_DIR}/calib_mavros_${TIMESTAMP}.log"
LIVOX_LOG="${LOG_DIR}/calib_livox_${TIMESTAMP}.log"

MAVROS_PID=""
LIVOX_PID=""
CLEANED_UP=false

stop_process() {
    local pid="$1"
    local name="$2"
    if [ -n "${pid}" ] && kill -0 "${pid}" 2>/dev/null; then
        echo "[INFO] 正在停止 ${name} (PID: ${pid})..."
        kill -TERM "${pid}" 2>/dev/null || true
        for _ in $(seq 1 50); do
            if ! kill -0 "${pid}" 2>/dev/null; then
                return 0
            fi
            sleep 0.1
        done
        echo "[WARN] ${name} 未在 5s 内退出，强制结束..."
        kill -KILL "${pid}" 2>/dev/null || true
    fi
}

cleanup() {
    if [ "${CLEANED_UP}" = true ]; then
        return
    fi
    CLEANED_UP=true
    echo ""
    echo "[INFO] 正在关闭所有后台节点..."
    stop_process "${LIVOX_PID}" "livox_ros_driver2"
    stop_process "${MAVROS_PID}" "mavros"
    echo "[INFO] 已退出。后台日志保存在:"
    echo "       MAVROS: ${MAVROS_LOG}"
    echo "       Livox : ${LIVOX_LOG}"
}

trap cleanup INT TERM EXIT

echo "[1/3] 后台启动 MAVROS（标定期间关闭里程计桥接，日志: ${MAVROS_LOG}）..."
roslaunch px4_realsense_bridge bridge_mavros.launch enable_bridge:=false >"${MAVROS_LOG}" 2>&1 &
MAVROS_PID=$!

echo "[INFO] 等待 MAVROS 就绪并将飞控 HIGHRES_IMU (105) 频率设置为 200 Hz..."
IMU_RATE_SET=false
for _ in $(seq 1 15); do
    if ! kill -0 "${MAVROS_PID}" 2>/dev/null; then
        echo "[ERROR] MAVROS 启动失败，最近日志如下："
        tail -n 20 "${MAVROS_LOG}"
        exit 1
    fi
    if rosservice list 2>/dev/null | grep -q "^/mavros/set_message_interval$"; then
        if rosservice call /mavros/set_message_interval 105 200 2>/dev/null | grep -q "success: True"; then
            echo "[INFO] 飞控 HIGHRES_IMU 频率已成功设置为 200 Hz。"
            IMU_RATE_SET=true
            break
        fi
    fi
    sleep 1
done

if [ "${IMU_RATE_SET}" = false ]; then
    echo "[WARN] 未能自动设置飞控 IMU 频率为 200 Hz，请检查飞控连接并运行 'rostopic hz /mavros/imu/data_raw' 确认。"
fi

echo "[2/3] 后台启动 Livox 驱动 (${LIVOX_LAUNCH}，日志: ${LIVOX_LOG})..."
roslaunch --wait livox_ros_driver2 "${LIVOX_LAUNCH}" >"${LIVOX_LOG}" 2>&1 &
LIVOX_PID=$!
sleep 2

if ! kill -0 "${LIVOX_PID}" 2>/dev/null; then
    echo "[ERROR] Livox 驱动 (${LIVOX_LAUNCH}) 启动失败，最近日志如下："
    tail -n 20 "${LIVOX_LOG}"
    exit 1
fi

echo "[3/3] 前台启动 LiDAR_IMU_Init 标定节点 (rviz:=${RVIZ_ENABLE})..."
echo "[INFO] 启动完成后请手持无人机在各轴充分旋转，直至进度条全部达到 100%。"
echo "[INFO] 标定结果将保存至 src/LiDAR_IMU_Init/result/Initialization_result.txt，按 Ctrl+C 安全退出。"
roslaunch --wait lidar_imu_init livox_mid360.launch rviz:="${RVIZ_ENABLE}"
