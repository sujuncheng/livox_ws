#!/bin/bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/../.." && pwd)"

CLEAN=false
for arg in "$@"; do
    case "$arg" in
        --clean)
            CLEAN=true
            ;;
        ROS1|"")
            ;;
        *)
            echo "Usage: bash src/livox_ros_driver2/build.sh [ROS1] [--clean]"
            exit 1
            ;;
    esac
done

cd "${WS_DIR}"

if [ "${CLEAN}" = true ]; then
    echo "Cleaning build/, devel/, install/ ..."
    rm -rf build devel install src/CMakeLists.txt
fi

echo "Building ROS1 Catkin workspace in ${WS_DIR} ..."
catkin_make
