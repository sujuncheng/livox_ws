# FAST_LIO（Mid360s 建图与定位精简版）

本功能包基于港大 MaRS 实验室开源的 **FAST-LIO2**，针对本工作空间的 **Livox Mid360s + PX4 飞控** 定位与建图任务进行了适配与精简：移除了论文文档/演示图集、历史生成点云与日志，以及其他型号雷达（Avia、Horizon、Ouster、Velodyne）的配置文件，仅保留 Mid360s 所需文件。

## 功能说明

- 订阅 `livox_ros_driver2` 发布的 `/livox/lidar`（`livox_ros_driver2/CustomMsg`）与飞控高频原始 IMU `/mavros/imu/data_raw`；
- 基于迭代误差状态卡尔曼滤波（IESKF）与 `ikd-Tree` 动态地图实现低延迟、高精度的三维建图与 6DoF 位姿估计；
- 发布里程计 `/Odometry`（`camera_init` → `body`）、TF 变换以及配准点云 `/cloud_registered`、`/cloud_registered_body`。

## 精简与修复内容

- **依赖适配与清理**：已将消息类型与依赖全面切换为 `livox_ros_driver2`，并移除了未使用的 `PythonLibs` 与 `matplotlibcpp.h` 编译依赖；
- **编译优化**：默认使用 `Release` 模式编译，并支持 x86_64 与 ARM64 机载平台启用 OpenMP 多核加速；
- **里程计与 TF 修复**：
  - 修正 `publish_odometry` 中协方差先发布后填充及行列索引错位的问题，严格按 ROS `[x, y, z, rx, ry, rz]` 顺序填充；
  - 将未填充的 `twist` 显式置为 `NaN`，防止 PX4 EKF2 误融合全零速度；
  - 在 `publish_odometry` 中按当前外参同步广播 `body → livox_frame` TF，补齐 `livox_frame` 在 TF 树中的连接；
  - 仅在 `runtime_pos_log_enable` 为 `true` 时写入 `Log/` 调试文件，避免正常飞行时持续刷盘。

## 精简后目录结构

```text
FAST_LIO/
├── CMakeLists.txt
├── package.xml
├── config/
│   └── mid360.yaml               # Mid360s + PX4 飞控 IMU 核心参数配置
├── launch/
│   └── mapping_mid360.launch     # Mid360s 建图与定位启动文件（默认 rviz:=false）
├── rviz_cfg/
│   └── loam_livox.rviz           # RViz 可视化配置
├── msg/Pose6D.msg
├── include/                      # ikd-Tree 与 IKFoM_toolkit 核心头文件
├── src/                          # laserMapping、preprocess、IMU_Processing 源码
├── Log/                          # 运行时调试日志输出目录
└── PCD/                          # 建图点云保存目录
```

## 关键参数说明 (`config/mid360.yaml`)

- `common.lid_topic`：点云话题，默认 `/livox/lidar`；
- `common.imu_topic`：IMU 话题，默认 `/mavros/imu/data_raw`（如需改用雷达内置 IMU 可切换为 `/livox/imu` 并同步更新外参）；
- `common.time_offset_lidar_to_imu`：由 `LiDAR_IMU_Init` 标定得到的雷达-IMU 时间偏移（秒）；
- `mapping.extrinsic_T` / `mapping.extrinsic_R`：雷达到 IMU 的外参平移与旋转矩阵；
- `pcd_save.pcd_save_en`：设为 `true` 可在按 `Ctrl+C` 退出时将全局点云保存至 `PCD/scans.pcd`（默认 `false`）。

## 单独启动方式

```bash
source devel/setup.bash
# 无界面启动（默认）
roslaunch fast_lio mapping_mid360.launch
# 开启 RViz 可视化
roslaunch fast_lio mapping_mid360.launch rviz:=true
```
