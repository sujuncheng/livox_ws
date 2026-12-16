#!/bin/bash
# 一键启动 PX4 + Livox Mid360/Mid360s + LiDAR_IMU_Init 标定流程（支持无图形化 SSH 终端）
# 用法:
#   bash start_calibration.sh                              # 默认使用 Mid360s、无界面启动（推荐用于 SSH，直接显示进度条）
#   bash start_calibration.sh --mid360                     # 切换使用 Mid360 驱动配置
#   bash start_calibration.sh --fcu /dev/ttyTHS1:921600    # 指定飞控串口与波特率
#   bash start_calibration.sh --rviz                       # 开启 RViz 可视化（需图形桌面环境）
#   bash start_calibration.sh --ignore-imu-rate            # 允许频率请求失败和实测频率偏低（仅调试用）

exec bash "$(dirname "$0")/scripts/start_livox.sh" calib "$@"
