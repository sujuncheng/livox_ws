#!/bin/bash
# 一键启动 PX4 + Livox Mid360/Mid360s + LiDAR_IMU_Init 标定流程（支持无图形化 SSH 终端）
# 用法:
#   bash start_calibration.sh                              # 默认使用 Mid360s、无界面启动（推荐用于 SSH，直接显示进度条）
#   bash start_calibration.sh --mid360                     # 切换使用 Mid360 驱动配置
#   bash start_calibration.sh --fcu /dev/ttyTHS1:921600    # 指定飞控串口与波特率
#   bash start_calibration.sh --rviz                       # 开启 RViz 可视化（需图形桌面环境）
#   bash start_calibration.sh --ignore-imu-rate            # 跳过 IMU 200Hz 强制检查（仅调试用）

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}" || exit 1

RVIZ_ENABLE="false"
LIVOX_LAUNCH="msg_MID360s.launch"
FCU_URL="/dev/ttyACM0:921600"
IGNORE_IMU_RATE="false"

usage() {
    echo "Usage: bash start_calibration.sh [--mid360|--mid360s] [--fcu <url>] [--rviz] [--ignore-imu-rate]"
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

# shellcheck disable=SC1091
set +u
source "${SCRIPT_DIR}/devel/setup.bash"
set -u

# ---- 上电预检 1：防止重复启动 ----
if pgrep -x rosmaster >/dev/null 2>&1 || [[ "${ROS_MASTER_URI:-http://localhost:11311}" != *localhost* && "${ROS_MASTER_URI:-}" != *127.0.0.1* ]]; then
    EXISTING_NODES="$(timeout 2 rosnode list 2>/dev/null | grep -E '^/(mavros|livox_lidar_publisher2|laserMapping|laserMapping_c|px4_realsense_bridge_node)$' || true)"
    if [ -n "${EXISTING_NODES}" ]; then
        echo "[ERROR] 检测到以下相关 ROS 节点已在运行，请先关闭后再启动："
        echo "${EXISTING_NODES}"
        exit 1
    fi
fi
if pgrep -x "livox_ros_driver2_node|fastlio_mapping|fastlio_mapping_c|px4_realsense_bridge_node" >/dev/null 2>&1; then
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

echo "[1/3] 后台启动 MAVROS（标定期间关闭里程计桥接，fcu_url:=${FCU_URL}，日志: ${MAVROS_LOG}）..."
roslaunch px4_realsense_bridge bridge_mavros.launch fcu_url:="${FCU_URL}" enable_bridge:=false >"${MAVROS_LOG}" 2>&1 &
MAVROS_PID=$!

echo "[INFO] 等待 MAVROS 就绪并将飞控 HIGHRES_IMU (105) 频率设置为 200 Hz..."
IMU_RATE_SET=false
for _ in $(seq 1 15); do
    if ! kill -0 "${MAVROS_PID}" 2>/dev/null; then
        echo "[ERROR] MAVROS 启动失败，最近日志如下："
        tail -n 20 "${MAVROS_LOG}"
        exit 1
    fi
    if timeout 2 rosservice list 2>/dev/null | grep -q "^/mavros/set_message_interval$"; then
        if timeout 3 rosservice call /mavros/set_message_interval 105 200 2>/dev/null | grep -q "success: True"; then
            echo "[INFO] 飞控 HIGHRES_IMU 频率已成功设置为 200 Hz。"
            IMU_RATE_SET=true
            break
        fi
    fi
    sleep 1
done

if [ "${IMU_RATE_SET}" = false ]; then
    if [ "${IGNORE_IMU_RATE}" = true ]; then
        echo "[WARN] 未能设置飞控 HIGHRES_IMU 为 200 Hz（已指定 --ignore-imu-rate，继续启动）。"
    else
        echo "[ERROR] 未能将飞控 HIGHRES_IMU (105) 设置为 200 Hz，中止标定！"
        echo "        IMU 频率不足会导致标定结果错误，请检查飞控连接日志: ${MAVROS_LOG}"
        echo "        （如确需跳过此检查用于离线调试，可附加 --ignore-imu-rate）"
        exit 1
    fi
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
if ! kill -0 "${MAVROS_PID}" 2>/dev/null; then
    echo "[ERROR] MAVROS 在启动阶段异常退出，最近日志如下："
    tail -n 20 "${MAVROS_LOG}"
    exit 1
fi

# ---- 上电预检 3：双路数据流与时钟偏差硬闸 ----
echo "[INFO] 正在执行传感器数据流与时间同步预检 (/livox/lidar & /mavros/imu/data_raw)..."
PYTHON_BIN="$(command -v python3 || command -v python || true)"
if [ -n "${PYTHON_BIN}" ]; then
    if ! "${PYTHON_BIN}" - <<'PYEOF'
import sys
import time
import rospy
from sensor_msgs.msg import Imu
from livox_ros_driver2.msg import CustomMsg

rospy.init_node("livox_calib_preflight_check", anonymous=True, disable_signals=True)
state = {"lidar": None, "imu": None, "lidar_n": 0, "imu_n": 0}

def lidar_cb(msg):
    state["lidar"] = msg.header.stamp.to_sec()
    state["lidar_n"] += 1

def imu_cb(msg):
    state["imu"] = msg.header.stamp.to_sec()
    state["imu_n"] += 1

sub_l = rospy.Subscriber("/livox/lidar", CustomMsg, lidar_cb, queue_size=5)
sub_i = rospy.Subscriber("/mavros/imu/data_raw", Imu, imu_cb, queue_size=50)

deadline = time.monotonic() + 10.0
both_since = None
while time.monotonic() < deadline:
    if state["lidar"] is not None and state["imu"] is not None:
        if both_since is None:
            both_since = time.monotonic()
        elif time.monotonic() - both_since >= 0.4:
            break
    time.sleep(0.05)

sub_l.unregister()
sub_i.unregister()

if state["imu"] is None:
    print("[ERROR] 10s 内未收到 /mavros/imu/data_raw 数据，请检查飞控连接与 MAVROS 日志。", file=sys.stderr)
    sys.exit(2)
if state["lidar"] is None:
    print("[ERROR] 10s 内未收到 /livox/lidar 点云数据，请检查雷达供电、网线与 IP 配置。", file=sys.stderr)
    sys.exit(3)

diff = abs(state["lidar"] - state["imu"])
print("[INFO] 传感器预检通过: LiDAR({} 帧, t={:.3f}s), IMU({} 帧, t={:.3f}s), 时钟差={:.4f}s".format(
    state["lidar_n"], state["lidar"], state["imu_n"], state["imu"], diff))
if diff >= 1.0:
    print("[ERROR] LiDAR 与 IMU 时间戳偏差过大 ({:.3f}s >= 1.0s)，标定无法同步，中止启动！".format(diff), file=sys.stderr)
    sys.exit(4)
PYEOF
    then
        echo "[ERROR] 传感器预检未通过，中止标定。请查看后台日志："
        echo "        MAVROS: ${MAVROS_LOG}"
        echo "        Livox : ${LIVOX_LOG}"
        exit 1
    fi
else
    echo "[WARN] 未找到 python3/python，跳过双路话题时间戳预检。"
fi

echo "[3/3] 前台启动 LiDAR_IMU_Init 标定节点 (rviz:=${RVIZ_ENABLE})..."
echo "[INFO] 启动完成后请手持无人机在各轴充分旋转，直至进度条全部达到 100%。"
echo "[INFO] 标定结果将保存至 src/LiDAR_IMU_Init/result/Initialization_result.txt，按 Ctrl+C 安全退出。"
roslaunch --wait lidar_imu_init livox_mid360.launch rviz:="${RVIZ_ENABLE}"
