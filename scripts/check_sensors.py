#!/usr/bin/env python3
"""ROS 1 stream checks shared by the mapping and calibration launchers."""

import argparse
from collections import deque
import math
import sys
import threading
import time


# The controller delivers about 150 Hz even when HIGHRES_IMU is requested
# at 200 Hz. Allow 10% variation in the short preflight measurement window.
MIN_IMU_HZ = 135


def rate(samples, now, ros_now, name, min_rate, max_gap):
    if len(samples) < 2 or samples[-1][0] - samples[0][0] < 1.0:
        raise ValueError(f"{name} 连续有效数据不足 1 秒")
    stamps = [stamp for _, stamp in samples]
    intervals = [b - a for a, b in zip(stamps, stamps[1:])]
    if min(intervals) <= 0 or min(stamps) <= 0:
        raise ValueError(f"{name} 时间戳为零、重复或回退")
    if max(intervals) > max_gap or now - samples[-1][0] > max_gap:
        raise ValueError(f"{name} 断流或采样间隔过大")
    age = ros_now - stamps[-1]
    if not -0.05 <= age <= 0.5:
        raise ValueError(f"{name} 时间戳与 ROS 时钟相差 {age:.3f} s")
    # Check both sensor time and wall-clock throughput, including queued bursts.
    hz = len(intervals) / max(stamps[-1] - stamps[0], samples[-1][0] - samples[0][0])
    # Subtracting epoch timestamps can put an exact boundary just below it.
    if hz < min_rate and not math.isclose(hz, min_rate, rel_tol=1e-6):
        raise ValueError(f"{name} 实测 {hz:.1f} Hz，最低要求 {min_rate} Hz")
    return hz


def check_streams(lidar, imu, now, ros_now, ignore_imu_rate=False):
    lidar_hz = rate(lidar, now, ros_now, "LiDAR", 5, 0.3)
    imu_hz = rate(imu, now, ros_now, "IMU", 0 if ignore_imu_rate else MIN_IMU_HZ, 0.05)
    # The LiDAR stamp marks scan start, not the packet arrival instant.
    if abs(lidar[-1][1] - imu[-1][1]) > 0.3:
        raise ValueError("LiDAR 与 IMU 最近时间戳相差超过 0.3 s")
    return lidar_hz, imu_hz


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--ignore-imu-rate", action="store_true")
    args = parser.parse_args()
    import rospy
    from livox_ros_driver2.msg import CustomMsg
    from sensor_msgs.msg import Imu

    rospy.init_node("livox_preflight_check", anonymous=True)
    lock = threading.Lock()
    lidar, imu = deque(maxlen=256), deque(maxlen=4096)

    def record(stream, msg, valid):
        stamp = msg.header.stamp.to_sec()
        with lock:
            if not valid or stamp <= 0 or (stream and stamp <= stream[-1][1]):
                stream.clear()
                return
            stream.append((time.monotonic(), stamp))

    def lidar_cb(msg):
        points = msg.points
        valid = (len(points) == msg.point_num and len(points) >= 2
                 and any(p.offset_time > 0 for p in points)
                 and any(p.x or p.y or p.z for p in points)
                 and all(math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z)
                         for p in points))
        record(lidar, msg, valid)

    def imu_cb(msg):
        a, g = msg.linear_acceleration, msg.angular_velocity
        values = (a.x, a.y, a.z, g.x, g.y, g.z)
        record(imu, msg, all(map(math.isfinite, values)) and any(values[:3]))

    sub_l = rospy.Subscriber("/livox/lidar", CustomMsg, lidar_cb, queue_size=5)
    sub_i = rospy.Subscriber("/mavros/imu/data_raw", Imu, imu_cb, queue_size=100)
    deadline = time.monotonic() + 10
    error = "未收到有效数据"
    try:
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            time.sleep(0.05)
            with lock:
                now = time.monotonic()
                for stream in (lidar, imu):
                    while stream and stream[0][0] < now - 1.5:
                        stream.popleft()
                try:
                    hz_l, hz_i = check_streams(list(lidar), list(imu), now, rospy.get_time(),
                                               args.ignore_imu_rate)
                except ValueError as exc:
                    error = str(exc)
                    continue
            limit = "已跳过最低频率检查" if args.ignore_imu_rate else f"最低 {MIN_IMU_HZ} Hz"
            print(f"[INFO] 预检通过，LiDAR 实测 {hz_l:.1f} Hz，IMU 实测 {hz_i:.1f} Hz（{limit}）")
            return 0
    finally:
        sub_l.unregister()
        sub_i.unregister()
    print(f"[ERROR] 预检失败，{error}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
