# LiDAR_IMU_Init（Mid360s 外参与时间偏移标定精简版）

本功能包基于港大 MaRS 实验室开源的 **LiDAR_IMU_Init**，用于自动标定 **Livox Mid360s 激光雷达与 IMU 之间的旋转外参、平移外参及时间偏移**。本包已移除演示图片、MATLAB 后处理脚本、历史运行产物（`.pcd`/`.txt`）以及其它雷达型号的配置与 launch 文件，仅保留 Mid360s 标定所需最小集合。

## 功能说明

- 无需棋盘格或标定板，仅需手持搭载雷达与飞控的无人机在各旋转/平移自由度充分激励运动；
- 自动完成粗初始化与精细优化（`Refinement result`），输出：
  - LiDAR 到 IMU 的旋转矩阵 `extrinsic_R` 与平移向量 `extrinsic_T`；
  - IMU 相对 LiDAR 的时间偏移 `Time Lag IMU to LiDAR`；
  - 陀螺仪/加速度计零偏及重力向量估计；
- 标定结果自动写入 `result/Initialization_result.txt`。

## 精简与修复内容

- **依赖与并行编译修复**：补齐了 `CMakeLists.txt` 与 `package.xml` 对 `livox_ros_driver2` 及消息生成目标的正式依赖，并支持 ARM64 多核编译；
- **参数修正**：将 `config/mid360_O.yaml` 与 `config/mid360_N.yaml` 中的雷达线数 `scan_line` 修正为 `4`（匹配 Mid360s 实际线数），默认关闭 `pcd_save_en` 避免标定过程产生超大点云文件；
- **无头终端兼容**：`launch/livox_mid360.launch` 默认 `rviz:=false`，可在 SSH 终端直接查看激励进度条。

## 精简后目录结构

```text
LiDAR_IMU_Init/
├── CMakeLists.txt
├── package.xml
├── config/
│   ├── mid360_O.yaml             # 使用飞控外部 IMU (/mavros/imu/data_raw) 的标定配置（默认）
│   └── mid360_N.yaml             # 使用雷达内置 IMU (/livox/imu) 的标定配置（备用）
├── launch/
│   └── livox_mid360.launch       # Mid360s 标定启动文件（节点可执行文件名为 fastlio_mapping_c）
├── rviz_cfg/
│   └── fast_lo.rviz              # RViz 可视化配置
├── msg/                          # Pose6D.msg, States.msg
├── include/                      # LI_init、ikd-Tree 及通用头文件
├── src/                          # laserMapping、preprocess、IMU_Processing 源码
├── Log/                          # 标定过程调试日志目录
├── PCD/                          # 点云输出目录
└── result/                       # 标定结果输出目录 (Initialization_result.txt)
```

## 标定使用方式

推荐直接在工作空间根目录使用一键脚本。脚本自动启动 MAVROS，关闭里程计桥接，并与建图流程一样请求 200 Hz 的 HIGHRES_IMU 消息。预检按 ROS 端实测频率判断，默认下限为 135 Hz。

```bash
bash start_calibration.sh
```

若需单独启动本节点：

```bash
source devel/setup.bash
roslaunch lidar_imu_init livox_mid360.launch          # 无界面（默认）
roslaunch lidar_imu_init livox_mid360.launch rviz:=true  # 开启 RViz
```

终端提示精标定结果保存成功后，本次结果才会替换旧文件。中止、激励不足超时和数据不连续均会保留上次的正式结果。请核对文件修改时间，忽略未完成的 `.tmp` 文件。

标定完成后，将 `result/Initialization_result.txt` 中 `Refinement result` 下的外参矩阵与时间偏移填入 `src/FAST_LIO/config/mid360.yaml` 即可。
