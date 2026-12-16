# livox_ros_driver2（Mid360 / Mid360s ROS1 精简版）

本功能包是 **Livox Mid360 系列激光雷达的 ROS1 驱动**，基于官方 `livox_ros_driver2` 精简而来，移除了 ROS2 相关文件以及非 Mid360 系列型号的配置，保留了 **MID360** 与 **MID360s** 两套完整配置与启动文件。

驱动只处理 `lidar_configs` 中配置的 IP。配置缺失、IP 无效、重复配置或 SDK 初始化失败时节点会报错退出。驱动初始化成功后仍需确认有有效的数据流，一键脚本会执行此项检查。

## 功能说明

- 通过 Livox-SDK2 连接 Livox Mid360 / Mid360s 激光雷达；
- 发布自定义格式点云话题 `/livox/lidar`（`livox_ros_driver2/CustomMsg`，用于 `FAST_LIO` 和 `LiDAR_IMU_Init`）；
- 发布雷达内置 IMU 话题 `/livox/imu`（`sensor_msgs/Imu`）。

## 精简后目录结构

```text
livox_ros_driver2/
├── build.sh                               # ROS1 便捷构建脚本（支持增量编译与 --clean）
├── CMakeLists.txt                         # 仅保留 ROS1 Catkin 构建逻辑
├── package.xml                            # ROS1 包清单
├── cmake/version.cmake                    # 驱动版本号定义
├── config/
│   ├── MID360_config.json                 # Mid360 网络与雷达 IP 配置文件
│   ├── MID360s_config.json                # Mid360s 网络与雷达 IP 配置文件
│   └── display_point_cloud_ROS1.rviz      # RViz 点云可视化配置
├── launch_ROS1/
│   ├── msg_MID360.launch                  # Mid360 CustomMsg 点云发布
│   ├── msg_MID360s.launch                 # Mid360s CustomMsg 点云发布
│   ├── rviz_MID360.launch                 # Mid360 PointCloud2 + RViz 测试
│   └── rviz_MID360s.launch                # Mid360s PointCloud2 + RViz 测试
├── msg/
│   ├── CustomMsg.msg
│   └── CustomPoint.msg
├── 3rdparty/rapidjson/                    # JSON 配置解析头文件库
└── src/                                   # 驱动核心源码
```

## 依赖与配置

1. **前置依赖**：需预先编译安装对应雷达型号支持的 `Livox-SDK2`（确保存在 `/usr/local/lib/liblivox_lidar_sdk_static.a`）。
2. **网络配置**：根据实际使用的雷达型号修改 `config/MID360_config.json` 或 `config/MID360s_config.json`：
   - 主机 IP（`host_ip` / `*_ip`）：机载电脑/上位机网口 IP（默认 `192.168.1.5`）；
   - 雷达 IP（`lidar_configs[0].ip`）：雷达静态 IP（通常为 `192.168.1.1XX`，`XX` 为机身 S/N 码后两位）。

## 扩展其他 Livox 新型号（如后续 MID360N）

只要新雷达驱动继续发布 `livox_ros_driver2/CustomMsg` 至 `/livox/lidar`：
1. 升级安装官网新版 `Livox-SDK2` 并同步更新本 `livox_ros_driver2` 包（及新型号对应的 `config/*.json` 与 `launch_ROS1/*.launch`）；
2. `FAST_LIO`、`LiDAR_IMU_Init` 与 `VIO` 的 C++ 源码无需改动，只需核对 `scan_line`（线数）并重新标定外参/时间偏移即可。

## 编译与单独测试

```bash
# 在工作空间根目录编译
catkin_make
# 或
bash src/livox_ros_driver2/build.sh

# 单独启动 Mid360s / Mid360 驱动（CustomMsg 模式）
source devel/setup.bash
roslaunch livox_ros_driver2 msg_MID360s.launch
roslaunch livox_ros_driver2 msg_MID360.launch

# 桌面环境下单独查看点云
roslaunch livox_ros_driver2 rviz_MID360s.launch
roslaunch livox_ros_driver2 rviz_MID360.launch
```
