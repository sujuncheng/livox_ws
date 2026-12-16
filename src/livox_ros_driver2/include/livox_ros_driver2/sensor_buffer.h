#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <livox_ros_driver2/CustomMsg.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>

namespace livox_ros_driver2 {

constexpr double kMaxImuGap = 0.05;  // seconds, ten nominal 200 Hz periods

inline bool validCloud(const CustomMsg& cloud) {
  if (cloud.point_num != cloud.points.size() || cloud.point_num < 2) return false;
  bool has_duration = false, has_range = false;
  for (const auto& p : cloud.points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return false;
    has_duration |= p.offset_time != 0;
    has_range |= p.x != 0 || p.y != 0 || p.z != 0;
  }
  return has_duration && has_range;
}

inline bool validImu(const sensor_msgs::Imu& imu) {
  const auto& a = imu.linear_acceleration;
  const auto& g = imu.angular_velocity;
  return !imu.header.stamp.isZero() && (a.x != 0 || a.y != 0 || a.z != 0) &&
         std::isfinite(a.x) && std::isfinite(a.y) &&
         std::isfinite(a.z) && std::isfinite(g.x) && std::isfinite(g.y) && std::isfinite(g.z);
}

// Both consumers use single-threaded ros::spinOnce. Keep a cloud and its
// acquisition interval together, even while waiting for IMU coverage.
template <class CloudPtr>
class SensorBuffer {
  struct Scan {
    CloudPtr cloud;
    double begin, end, processing;
  };
  std::deque<Scan> scans_;
  std::deque<sensor_msgs::Imu::Ptr> imu_;
  double last_scan_ = 0, last_imu_ = 0, last_end_ = 0;
  bool discontinuity_ = false;

  bool accept(double stamp, double& previous) {
    if (!std::isfinite(stamp) || stamp <= 0 || stamp == previous) return false;
    if (stamp < previous) {
      ROS_WARN("Sensor timestamp moved backwards, dropping pending scans and IMUs");
      scans_.clear();
      imu_.clear();
      last_scan_ = last_imu_ = last_end_ = 0;
      discontinuity_ = true;
    }
    previous = stamp;
    return true;
  }

 public:
  bool startScan(double stamp) { return accept(stamp, last_scan_); }
  double lastImu() const { return last_imu_; }
  bool discontinuity() const { return discontinuity_; }
  void acknowledge() { discontinuity_ = false; }

  void pushScan(const CloudPtr& cloud, double begin, double processing = 0) {
    if (!cloud || cloud->size() < 2 || begin <= 0) return;
    double duration = 0;
    for (const auto& point : cloud->points) {
      if (!std::isfinite(point.curvature) || point.curvature < 0) return;
      duration = std::max(duration, point.curvature * 0.001);  // ms to s
    }
    if (duration <= 0 || duration > 2.0) return;
    scans_.push_back({cloud, begin, begin + duration, processing});
    while (scans_.size() > 128 || begin - scans_.front().begin > 2.0) {
      scans_.pop_front();
      discontinuity_ = true;
    }
  }

  bool pushImu(const sensor_msgs::Imu::Ptr& msg) {
    if (!accept(msg->header.stamp.toSec(), last_imu_)) return false;
    imu_.push_back(msg);
    while (imu_.size() > 2048 || last_imu_ - imu_.front()->header.stamp.toSec() > 3.0)
      imu_.pop_front();
    return true;
  }

  // Change the clock domain at calibration handover, including the watermark.
  void shiftImu(double offset) {
    // ROS Duration has a signed 32-bit seconds field. A clock-domain
    // shift can exceed that or place early samples before time zero.
    for (auto it = imu_.begin(); it != imu_.end();) {
      const double t = (*it)->header.stamp.toSec() - offset;
      if (t > 0 && t < 4294967296.0) {
        (*it)->header.stamp.fromSec(t);
        ++it;
      } else {
        it = imu_.erase(it);
      }
    }
    last_imu_ = imu_.empty() ? 0 : imu_.back()->header.stamp.toSec();
  }

  template <class Group>
  bool next(Group& group, double& end, double* processing = nullptr) {
    if (scans_.empty() || imu_.empty() || last_imu_ < scans_.front().end) return false;
    const Scan scan = scans_.front();
    scans_.pop_front();
    if (scan.end <= last_end_) return false;
    group.imu.clear();
    double previous = 0;
    bool covered = true;
    if (last_end_ && imu_.front()->header.stamp.toSec() > last_end_ + kMaxImuGap)
      discontinuity_ = true;
    while (!imu_.empty() && imu_.front()->header.stamp.toSec() <= scan.end) {
      const double t = imu_.front()->header.stamp.toSec();
      if (t >= scan.begin - kMaxImuGap || (!discontinuity_ && last_end_ > 0 && t > last_end_)) {
        if (previous && t - previous > kMaxImuGap) {
          group.imu.clear();
          if (t > scan.begin + kMaxImuGap) covered = false;
          discontinuity_ = true;
        }
        group.imu.push_back(imu_.front());
        previous = t;
      }
      imu_.pop_front();
    }
    if (!covered || group.imu.empty() || previous < scan.begin ||
        previous < scan.end - kMaxImuGap ||
        group.imu.front()->header.stamp.toSec() > scan.begin + kMaxImuGap) {
      discontinuity_ = true;
      ROS_WARN_THROTTLE(1.0, "Dropping scan with incomplete IMU coverage");
      return false;
    }
    group.lidar = scan.cloud;
    group.lidar_beg_time = scan.begin;
    if (processing) *processing = scan.processing;
    if (last_end_ && group.imu.front()->header.stamp.toSec() > last_end_ + kMaxImuGap)
      discontinuity_ = true;
    last_end_ = end = scan.end;
    return true;
  }
};
}  // namespace livox_ros_driver2
