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
  - 修复状态线程的多线程数据竞争与退出时线程回收；
  - 校验四元数非零有限性并在转发前自动归一化；
  - 增加里程计时间戳新鲜度与单调性校验（支持私有参数 `~max_pose_age`，默认 `0.5 s`），拦截卡死或过期的旧位姿帧；
  - 替换原 T265 离散协方差判断，改为连续位置方差判定；将位置方差过大降级为 `MAV_STATE_CRITICAL`，仅在出现无效位姿/协方差或数据超时 `> 0.5 s` 时上报 `MAV_STATE_FLIGHT_TERMINATION`；
  - 对未填充的零 `twist` 自动置 `NaN`，防止误向 PX4 EKF2 发送虚假零速度；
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
