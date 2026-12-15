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

1. **安装 Livox-SDK2**：先将支持 Mid360s 的最新版 `Livox-SDK2` 编译并安装至 `/usr/local`（确保生成 `/usr/local/lib/liblivox_lidar_sdk_static.a`）。注意：新版 `Livox-SDK2` 同时兼容 `MID360_config.json`（对象式 `host_net_info`）与 `MID360s_config.json`（数组式 `host_net_info`），旧版 SDK 无法编译或运行本驱动。
2. **安装 ROS1 依赖**：确保已安装 `mavros`、`mavros_extras`、`pcl_ros`、`eigen_conversions`、`tf2_ros`、`ceres-solver` 等基础依赖包。
3. **配置雷达网络 IP**：根据实际使用的雷达型号修改 `src/livox_ros_driver2/config/MID360s_config.json`（或 `MID360_config.json`）中的主机 IP 与雷达 IP。
4. **确认飞控串口**：默认配置连接 `/dev/ttyACM0:921600`（可通过启动脚本 `--fcu` 参数覆盖），确保当前用户拥有串口读写权限（如已加入 `dialout` 用户组）。
5. **配置 PX4 飞控参数**：无 GPS 室内/视觉激光雷达定位飞行前，必须先按下方「PX4 飞控侧关键参数清单」完成飞控侧配置。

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

# 指定飞控串口与波特率（默认 /dev/ttyACM0:921600）
bash start_px4_LIO.sh --fcu /dev/ttyTHS1:921600

# 如在本地桌面环境需要 RViz 可视化，可附加 --rviz 参数
bash start_px4_LIO.sh --rviz

# 仅离线调试用：跳过飞控 IMU 200Hz 强制检查
bash start_px4_LIO.sh --ignore-imu-rate
```

脚本内置 **上电预检硬闸**（任一项失败将自动清理后台进程并报错退出）：
1. **防重复启动与串口预检**：检查是否已有残留 `mavros` / `livox` / `FAST-LIO` 节点运行，并校验飞控串口设备存在且具备读写权限；
2. **飞控 IMU 200 Hz 强制校验**：后台启动 MAVROS 与里程计桥接节点，自动将飞控 `HIGHRES_IMU`（msg 105）频率设置为 `200 Hz`（设置失败默认中止启动）；
3. **双路数据流与时钟同步预检**：后台启动 `livox_ros_driver2` 后，自动验证 `/livox/lidar` 与 `/mavros/imu/data_raw` 均有正常数据输出，且两路时间戳偏差 `< 1.0 s`；
4. 前台启动 `FAST_LIO`（`mapping_mid360.launch`），终端实时输出运行状态；按 `Ctrl+C` 会自动优雅关闭全部后台节点，后台日志保存在 `logs/` 目录。

常用状态检查命令（新开 SSH 会话并 `source devel/setup.bash`）：

```bash
rostopic hz /mavros/imu/data_raw         # 检查飞控 IMU 频率（应约 200 Hz）
rostopic hz /Odometry                    # 检查 FAST-LIO 输出频率（应约 10 Hz）
rostopic echo /mavros/local_position/pose # 查看飞控融合后的本地位置
```

> 如需在退出时保存建图点云，可将 `src/FAST_LIO/config/mid360.yaml` 中的 `pcd_save.pcd_save_en` 改为 `true`，按 `Ctrl+C` 退出后点云将保存至 `src/FAST_LIO/PCD/scans.pcd`。

---

## 对外接口契约（`start_px4_LIO.sh` 启动后）

本工作空间作为底层**定位与飞控通信底座**，下游业务/控制工作空间（如 `uav_base_ws` 或各赛事工作空间）只需按以下标准 ROS 话题、服务与坐标系进行对接，无需修改本仓库代码：

### 1. 下游常用订阅话题（状态与定位输出）

| 话题名 | 消息类型 | 频率（约） | 说明 |
| :--- | :--- | :---: | :--- |
| `/mavros/state` | `mavros_msgs/State` | 1 Hz | 飞控连接状态、解锁状态（`armed`）与飞行模式（`mode`，如 `OFFBOARD`） |
| `/mavros/local_position/pose` | `geometry_msgs/PoseStamped` | 30~50 Hz | **飞控 EKF2 融合后的本地位姿**（业务控制首选，坐标系 `map` / ENU） |
| `/mavros/local_position/velocity_local` | `geometry_msgs/TwistStamped` | 30~50 Hz | 飞控本地坐标系速度 |
| `/mavros/imu/data_raw` | `sensor_msgs/Imu` | 200 Hz | 飞控原始高频 IMU（启动脚本已自动通过 `set_message_interval 105 200` 开启） |
| `/Odometry` | `nav_msgs/Odometry` | 10 Hz | FAST-LIO 实时激光-惯性里程计（`camera_init` → `body`） |
| `/mavros/odometry/out` | `nav_msgs/Odometry` | 10 Hz | 经 `px4_realsense_bridge` 转发给 PX4 EKF2 的外部里程计（`odom` → `base_link`） |
| `/livox/lidar` | `livox_ros_driver2/CustomMsg` | 10 Hz | Mid360/Mid360s 原始自定义格式点云 |
| `/livox/imu` | `sensor_msgs/Imu` | 200 Hz | 雷达内置 IMU（加速度单位为 `g`） |
| `/cloud_registered` | `sensor_msgs/PointCloud2` | 10 Hz | FAST-LIO 去畸变后的世界系配准点云（`camera_init`） |
| `/cloud_registered_body` | `sensor_msgs/PointCloud2` | 10 Hz | FAST-LIO 去畸变后的机体系点云（`body`，可用于局部避障/规划） |

### 2. 下游常用发布话题与服务（飞控控制入口）

| 话题 / 服务名 | 类型 | 说明 |
| :--- | :--- | :--- |
| `/mavros/setpoint_position/local` | `geometry_msgs/PoseStamped` | 局部位置控制目标（`OFFBOARD` 模式下需持续发布 ≥ 2 Hz，推荐 20~50 Hz） |
| `/mavros/setpoint_raw/local` | `mavros_msgs/PositionTarget` | 位置/速度/偏航角混合控制入口（高级控制/视觉伺服常用） |
| `/mavros/cmd/arming` | `mavros_msgs/CommandBool` | 飞控解锁 / 上锁服务 |
| `/mavros/set_mode` | `mavros_msgs/SetMode` | 切换飞行模式服务（如 `OFFBOARD`、`AUTO.LAND`） |
| `/mavros/cmd/land` | `mavros_msgs/CommandTOL` | 飞控自主降落服务 |
| `/mavros/param/set` | `mavros_msgs/ParamSet` | 动态修改 PX4 参数服务（如速度限幅 `MPC_XY_VEL_MAX` 等） |

### 3. 坐标系与 TF 约定

- **世界坐标系**：遵循 ROS/MAVROS 标准 **ENU**（`map` / `odom` / `camera_init`，X 东/前、Y 北/左、Z 向上，原点为启动时飞控位置）。
- **机体坐标系**：遵循 **FLU**（`base_link` / `body`，X 机头前、Y 机身左、Z 机身上；隐含飞控 IMU 安装方向与机体 FLU 一致）。
- **完整 TF 树**：
  - 静态 TF：`map` → `odom` → `camera_init`（零偏移静态变换，由 `px4_realsense_bridge` 的 `bridge_lidar.launch` 发布）；
  - 动态 TF：`map` → `base_link`（MAVROS 发布）、`camera_init` → `body`（FAST-LIO 发布）、`body` → `livox_frame`（FAST-LIO 按标定/在线外参 `offset_R_L_I`、`offset_T_L_I` 同步发布，使 `/livox/lidar` 与 `/cloud_registered_body` 可直接接入下游 TF 变换）。

---

## PX4 飞控侧关键参数清单（无 GPS 外部里程计模式）

实机部署前请在 QGroundControl 中核对以下 PX4 参数（适用于 PX4 v1.13 / v1.14+，v1.13 及更早版本对应参数为 `EKF2_AID_MASK`）：

| 参数名 | 推荐值 | 说明 |
| :--- | :---: | :--- |
| `EKF2_EV_CTRL` | `15`（或位掩码开启水平位置 + 垂直位置 + 偏航） | 启用外部视觉/激光里程计融合（Bit 0: 水平位置, Bit 1: 垂直位置, Bit 2: 速度, Bit 3: 偏航；若速度已置 `NaN` 可设 `11` 或 `15`） |
| `EKF2_HGT_REF` | `3` (Vision) | 将高度主基准设为外部里程计（室内气压计易受下洗气流干扰，切勿长期使用气压定高） |
| `EKF2_GPS_CTRL` | `0` | 纯室内/无 GPS 场景关闭 GPS 融合，避免弱信号伪定位拉偏 EKF2 |
| `EKF2_EV_DELAY` | 实测值（通常 `40 ~ 100 ms`，默认 `175 ms` 偏大） | 外部里程计相对 IMU 的传输与计算总延迟。可在 QGC/Flight Review 对比 `vehicle_visual_odometry` 与飞控 IMU 姿态曲线的相位差，或观察 `/Odometry` 时间戳与 `ros::Time::now()` 的差值后微调 |
| `EKF2_EV_POS_X/Y/Z` | `0.0` | FAST-LIO 输出已转换至飞控 IMU 坐标系（`body`），飞控侧无需再填雷达偏置 |
| `MAV_ODOM_LP` | `0` | 保持默认关闭即可（桥接节点通过 `/mavros/odometry/out` 输入，MAVROS 再反馈 `/mavros/local_position/pose`） |
| `COM_OBL_ACT` / `COM_OBL_RC_ACT` | 建议 `0` (Position) 或 `1` (Altitude) / `5` (Land) | 切勿随意设为 `Flight Termination`；桥接节点仅在连续丢帧 `> 0.5 s` 或位姿出现 `NaN` 时上报 `FLIGHT_TERMINATION`，协方差偏大时降级为 `CRITICAL` |

> **时间同步说明**：无 PTP 硬件同步时，驱动默认使用机载电脑系统时钟给点云打戳，MAVROS 使用 timesync 给飞控 IMU 打戳，微小固定延迟由 `mid360.yaml` 中的 `time_offset_lidar_to_imu` 补偿。若更换雷达固件、飞控固件或机载电脑，建议重新运行标定；对精度要求极高时可启用网卡 gPTP（`linuxptp` / `phc2sys`）。

---

## 室内 / 竞赛小场地参数调优参考

默认参数兼顾通用场景与下游避障/规划订阅，如在室内小场地或算力受限机载电脑上运行，可按需调整 `src/FAST_LIO/config/mid360.yaml` 与 `src/FAST_LIO/launch/mapping_mid360.launch`：

| 参数 | 当前默认值 | 室内/竞赛建议 | 说明 |
| :--- | :---: | :---: | :--- |
| `preprocess.blind` | `0.2` m | `0.3 ~ 0.5` m | 滤除机臂、桨叶或机架近距遮挡点（按实际机架半径调整） |
| `mapping.det_range` | `100.0` m | `20.0 ~ 40.0` m | 缩小有效量程以剔除室外窗外/远距离杂点 |
| `filter_size_surf` / `filter_size_map` (`mapping_mid360.launch`) | `0.5` m | `0.2 ~ 0.3` m | 室内精细障碍物场景减小体素尺寸可提升建图与配准精度（CPU 占用会略增） |
| `cube_side_length` (`mapping_mid360.launch`) | `1000` m | `100 ~ 200` m | 小场地可缩小局部地图滑动窗边长 |
| `publish.dense_publish_en` | `true` | 无 RViz/无稠密建图需求时可设 `false` | 降低 `/cloud_registered` 点云点数以节省机载 CPU 与带宽 |

---

## 雷达参数标定

请先确保没有其他 MAVROS 节点占用飞控串口，然后在工作空间根目录执行：

```bash
# 默认使用 Mid360s 无界面启动（推荐用于 SSH，当前终端直接显示标定进度条）
bash start_calibration.sh

# 切换使用 Mid360 雷达标定
bash start_calibration.sh --mid360

# 指定飞控串口与波特率（默认 /dev/ttyACM0:921600）
bash start_calibration.sh --fcu /dev/ttyTHS1:921600

# 如需 RViz 可视化
bash start_calibration.sh --rviz
```

脚本同样内置防重复启动、串口校验、飞控 IMU 200 Hz 强制检查以及双路数据流与时钟同步预检（支持 `--ignore-imu-rate`），并在启动 MAVROS 时自动关闭里程计桥接（`enable_bridge:=false`），避免标定晃动期间向飞控发送未标定的里程计数据。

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

保存 `mid360.yaml` 后，建议在文件顶部注释中记录**机型编号、安装方式与标定日期**，并将 `src/LiDAR_IMU_Init/result/Initialization_result.txt` 备份到独立归档目录（该目录默认被 `.gitignore` 忽略），然后重新执行 `bash start_px4_LIO.sh` 即可生效。
