# VIO / px4_realsense_bridge（PX4 MAVROS 启动与 FAST-LIO 里程计桥接精简版）

本功能包（ROS 包名保持为 `px4_realsense_bridge` 以兼容现有 launch 与脚本引用）已从原 RealSense T265 桥接包重构并精简为 **PX4 飞控通信与 FAST-LIO 里程计桥接专用包**，移除了 RealSense 相机标定、SITL 仿真、局部规划 RViz 配置以及未使用的代码与依赖。

## 功能说明

1. **启动 MAVROS 连接 PX4 飞控**：加载精简的 `px4_config.yaml` 与 `px4_pluginlists.yaml`，默认连接 `/dev/ttyACM0:921600`；
2. **发布静态 TF 变换**：通过 `tf2_ros/static_transform_publisher` 发布 `map → odom` 与 `odom → camera_init` 静态变换；
3. **桥接 FAST-LIO 里程计至 PX4**：
   - 订阅 `input_topic`（默认 `/Odometry`）；
   - 将坐标系标识映射为 `odom` → `base_link`，并转发至 `/mavros/odometry/out`（供 PX4 EKF2 融合）；
   - 根据位置协方差连续评估定位置信度并向 `/mavros/companion_process/status` 发送伴随计算机心跳状态（超时 0.5 s 或出现异常值时上报故障）。

## 精简与修复内容

- **依赖精简**：从 `CMakeLists.txt` 和 `package.xml` 中移除了未使用的 `PCL`、`pcl_ros`、`mav_msgs`、`octomap`、`dynamic_reconfigure` 等冗余依赖，并修复了 `main()` 被重复编译进库与可执行文件的问题；
- **节点健壮性修复**：
  - 里程计回调和单调时钟定时器在同一 ROS 回调队列执行。已有输入后每 50 ms 检查超时，状态变化即时上报，稳定时以 1 Hz 发送心跳。
  - 在发布前检查位置和四元数，归一化有效四元数。拒绝位姿协方差中任意非有限值和负对角元素。
  - 拒绝零时间戳、重复或倒退的帧，以及与当前 ROS 时钟相差超过 `~max_pose_age`（默认 0.5 秒）的帧。仿真时钟回退后重新开始检查。
  - 任一位置方差大于 0.1 时转发并报告 `MAV_STATE_CRITICAL`。位姿或协方差无效时拒绝转发并报告 `MAV_STATE_FLIGHT_TERMINATION`。连续 0.5 秒未收到有效位姿也会报告此状态。
  - 对未填充或无效的 `twist` 使用 `NaN` 表示速度不可用。当前桥接假定输入坐标轴与输出约定一致，未计算额外的旋转和平移。
  - 支持通过 `bridge_mavros.launch` 的 `enable_bridge:=false` 参数在标定阶段关闭里程计转发。

## 精简后目录结构

```text
VIO/
├── CMakeLists.txt
├── package.xml
├── include/PX4_realsense_bridge/
│   └── PX4_realsense_bridge.h
├── src/nodes/
│   ├── px4_realsense_bridge.cpp        # 里程计转发与状态心跳核心实现
│   └── px4_realsense_bridge_node.cpp   # ROS 节点入口
├── launch/
│   ├── bridge_mavros.launch            # 启动 MAVROS（可选启用里程计桥接）
│   └── bridge_lidar.launch             # 启动静态 TF 与里程计桥接节点
└── resource/
    ├── px4_config.yaml                 # MAVROS 插件参数配置
    ├── px4_pluginlists.yaml            # MAVROS 插件黑名单配置
    └── custom_rosconsole.conf          # ROS 日志级别配置
```

## 单独启动方式

```bash
source devel/setup.bash

# 正常定位模式（启动 MAVROS + 里程计桥接）
roslaunch px4_realsense_bridge bridge_mavros.launch

# 指定飞控串口/波特率
roslaunch px4_realsense_bridge bridge_mavros.launch fcu_url:=/dev/ttyTHS1:921600

# 标定模式（仅启动 MAVROS，关闭里程计转发）
roslaunch px4_realsense_bridge bridge_mavros.launch enable_bridge:=false
```
