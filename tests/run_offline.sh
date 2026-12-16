#!/bin/bash
# Build a disposable ROS 1 workspace. No MAVROS or device launchers are started.
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
work="$(mktemp -d /tmp/livox-test.XXXXXXXX)"
echo "Test workspace $work"
cleanup() {
    local rc=$?
    if ((rc == 0)); then
        rm -rf -- "${work:?}"
    else
        echo "Tests failed. See $work/*.log" >&2
    fi
}
trap cleanup EXIT
cd "$work"
rsync -a --exclude=.git --exclude=src/CMakeLists.txt --exclude='*/result/*' \
    --exclude='*/Log/*' --exclude='*/PCD/*' --exclude='*.bag' --exclude='*.pcd' \
    "$root"/{src,scripts,tests} .
mkdir -p src/LiDAR_IMU_Init/result
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
catkin_make -j"${JOBS:-4}" -l"${JOBS:-4}" -DCMAKE_CXX_FLAGS=-D_GLIBCXX_ASSERTIONS \
    -DLIVOX_WS_PARALLEL="${LIVOX_WS_PARALLEL:-ON}" >build.log 2>&1 || {
    tail -n 60 build.log
    exit 1
}
# shellcheck disable=SC1091
source devel/setup.bash
catkin_make -j2 calibration_regression livox_driver_offline >>build.log 2>&1 || { tail -n 40 build.log; exit 1; }
devel/lib/lidar_imu_init/calibration_regression >calibration.log 2>&1
echo "PASS calibration propagation, interpolation and solver"
python3 -B tests/offline.py
