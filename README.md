# Livox Mid360s + PX4 雷达标定、建图与定位工作空间 (`livox_ws`)

## 工作空间简介

本工作空间基于 **ROS1 (Catkin)** 构建，已针对 **Livox Mid360s 激光雷达 + PX4 飞控** 场景完成精简与重构，仅保留雷达驱动、雷达-IMU 联合标定、实时建图定位以及 PX4 里程计桥接所需的最小文件集合，可直接部署于机载电脑并在无图形化 SSH 终端下运行。

### 数据链路与核心模块

```text
Livox Mid360s (/livox/lidar) ──┐
                               ├──► FAST-LIO (/Odometry) ──► px4_realsense_bridge (/mavros/odometry/out) ──► PX4 EKF2
PX4 飞控 (/mavros/imu/data_raw)┘         ▲
                                         │ (外参 + 时间偏移)
                                 LiDAR_IMU_Init 标定结果
```

### 目录结构

```text
livox_ws/
├── .gitignore                   # 工作空间级 Git 忽略规则（编译产物、日志、点云等）
├── readme.md                    # 本使用说明
├── start_px4_LIO.sh             # 一键启动建图与定位（支持无图形化 SSH）
├── start_calibration.sh         # 一键启动雷达-IMU 联合标定（支持无图形化 SSH）
└── src/
    ├── livox_ros_driver2/       # Livox Mid360s ROS1 驱动（发布 /livox/lidar 与 /livox/imu）
    ├── FAST_LIO/                # 基于紧耦合迭代扩展卡尔曼滤波的实时建图与定位
    ├── LiDAR_IMU_Init/          # 雷达与 IMU 外参及时间偏移自动标定工具
    └── VIO/                     # MAVROS 启动配置及 FAST-LIO → PX4 里程计桥接（px4_realsense_bridge）
```

各子包的详细说明请查看对应目录下的中文 `README.md`。

---

## 使用前准备

1. **安装 Livox-SDK2**：先将最新的 Livox-SDK2 编译并安装至 `/usr/local`（确保生成 `/usr/local/lib/liblivox_lidar_sdk_static.a`）。
2. **安装 ROS1 依赖**：确保已安装 `mavros`、`mavros_extras`、`pcl_ros`、`eigen_conversions`、`tf2_ros`、`ceres-solver` 等基础依赖包。
3. **配置雷达网络 IP**：根据实际使用的雷达型号修改 `src/livox_ros_driver2/config/MID360s_config.json`（或 `MID360_config.json`）中的主机 IP 与雷达 IP。
4. **确认飞控串口**：默认配置连接 `/dev/ttyACM0:921600`（见 `src/VIO/launch/bridge_mavros.launch`），确保当前用户拥有串口读写权限（如已加入 `dialout` 用户组）。

---

## 编译工作空间

在工作空间根目录执行以下任意一条命令即可完成编译：

```bash
# 方式一：标准 catkin_make 编译
catkin_make

# 方式二：使用驱动提供的构建脚本（支持增量编译，加 --clean 可清空缓存重编）
bash src/livox_ros_driver2/build.sh
bash src/livox_ros_driver2/build.sh --clean
```

---

## 建图与定位使用方式

本脚本原生支持 **无图形化 SSH 远程终端**，无需桌面环境或 `gnome-terminal`：

```bash
# 默认使用 Mid360s 无界面启动（推荐用于 SSH / 机载电脑）
bash start_px4_LIO.sh

# 切换使用 Mid360 雷达启动
bash start_px4_LIO.sh --mid360

# 如在本地桌面环境需要 RViz 可视化，可附加 --rviz 参数
bash start_px4_LIO.sh --rviz
```

脚本执行流程：
1. 后台启动 MAVROS 与里程计桥接节点，自动将飞控 `HIGHRES_IMU`（msg 105）频率提高至 `200 Hz`；
2. 后台启动 `livox_ros_driver2`（`msg_MID360s.launch`）；
3. 前台启动 `FAST_LIO`（`mapping_mid360.launch`），终端实时输出运行状态；
4. 按 `Ctrl+C` 会自动优雅关闭全部后台节点，后台日志保存在 `logs/` 目录。

常用状态检查命令（新开 SSH 会话并 `source devel/setup.bash`）：

```bash
rostopic hz /mavros/imu/data_raw         # 检查飞控 IMU 频率（应约 200 Hz）
rostopic hz /Odometry                    # 检查 FAST-LIO 输出频率（应约 10 Hz）
rostopic echo /mavros/local_position/pose # 查看飞控融合后的本地位置
```

> 如需在退出时保存建图点云，可将 `src/FAST_LIO/config/mid360.yaml` 中的 `pcd_save.pcd_save_en` 改为 `true`，按 `Ctrl+C` 退出后点云将保存至 `src/FAST_LIO/PCD/scans.pcd`。

---

## 雷达参数标定

请先确保没有其他 MAVROS 节点占用飞控串口，然后在工作空间根目录执行：

```bash
# 默认使用 Mid360s 无界面启动（推荐用于 SSH，当前终端直接显示标定进度条）
bash start_calibration.sh

# 切换使用 Mid360 雷达标定
bash start_calibration.sh --mid360

# 如需 RViz 可视化
bash start_calibration.sh --rviz
```

脚本会自动：
1. 后台启动纯 MAVROS（`enable_bridge:=false`，避免标定晃动期间向飞控发送未标定的里程计数据）；
2. 将飞控 `HIGHRES_IMU`（msg 105）频率自动设置为 `200 Hz`；
3. 后台启动雷达驱动，前台启动 `LiDAR_IMU_Init` 标定节点。

等待程序全部启动完成后，用手在各轴充分平稳转动无人机，终端会实时打印各自由度激励进度条。待所有进度条均达到 `100%` 后，程序会自动计算并优化参数，结果保存至 `src/LiDAR_IMU_Init/result/Initialization_result.txt`。

标定计算结果格式如下：

```txt
Initialization result:
Rotation LiDAR to IMU (degree)     =  0.886870 10.266216 -0.007761
Translation LiDAR to IMU (meter)   =  0.027161 -0.006014  0.102472
Time Lag IMU to LiDAR (second)     = -0.007178
Bias of Gyroscope  (rad/s)         = 0.008346 0.006220 0.005176
Bias of Accelerometer (meters/s^2) = -0.008032  0.008724  0.011756
Gravity in World Frame(meters/s^2) =  1.725791 -0.076433 -9.656702

Homogeneous Transformation Matrix from LiDAR to IMU:
 0.983993  0.002894  0.178186  0.027161
-0.000133  0.999880 -0.015501 -0.006014
-0.178209  0.015229  0.983875  0.102472
 0.000000  0.000000  0.000000  1.000000


Refinement result:
Rotation LiDAR to IMU (degree)     =  0.546578 10.240881 -0.436013
Translation LiDAR to IMU (meter)   = 0.036237 0.006521 0.128614
Time Lag IMU to LiDAR (second)     = -0.007178
Bias of Gyroscope  (rad/s)         = -0.000238 -0.003146  0.002846
Bias of Accelerometer (meters/s^2) = -0.006443  0.011003  0.006807
Gravity in World Frame(meters/s^2) =  1.726138 -0.074606 -9.650361

Homogeneous Transformation Matrix from LiDAR to IMU:
 0.984043  0.009305  0.177688  0.036237
-0.007488  0.999913 -0.010891  0.006521
-0.177774  0.009387  0.984027  0.128614
 0.000000  0.000000  0.000000  1.000000
```

我们取后半部分的 `Refinement result`，重点提取以下三项参数填入 `src/FAST_LIO/config/mid360.yaml`：

1. **`extrinsic_T`**：齐次矩阵最后一列的前三个数字，例如 `[0.036237, 0.006521, 0.128614]`；
2. **`extrinsic_R`**：齐次矩阵左上角的 3×3 旋转矩阵，例如：
   ```yaml
   [ 0.984043,  0.009305,  0.177688,
    -0.007488,  0.999913, -0.010891,
    -0.177774,  0.009387,  0.984027]
   ```
3. **`time_offset_lidar_to_imu`**：对应 `Time Lag IMU to LiDAR (second)`，直接保留原符号填入（例如 `-0.007178`）。

保存 `mid360.yaml` 后，直接重新执行 `bash start_px4_LIO.sh` 即可生效。
