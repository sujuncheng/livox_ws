#include "../../include/PX4_realsense_bridge/PX4_realsense_bridge.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace bridge {

PX4_Realsense_Bridge::PX4_Realsense_Bridge(const ros::NodeHandle& nh)
    : nh_(nh) {

  std::string input_topic = "/Odometry";
  if (!nh_.getParam("input_topic", input_topic)) {
    std::vector<std::string> input_topics;
    if (nh_.getParam("input_topic", input_topics) && !input_topics.empty()) {
      input_topic = input_topics.front();
    }
  }
  nh_.param("max_pose_age", max_pose_age_, 0.5);
  if (!(max_pose_age_ > 0) || !std::isfinite(max_pose_age_)) {
    ROS_WARN("Invalid max_pose_age, using 0.5 s");
    max_pose_age_ = 0.5;
  }
  ROS_INFO_STREAM("px4_realsense_bridge subscribing to odometry topic: " << input_topic
                  << " (max_pose_age=" << max_pose_age_ << " s)");

  // initialize subscribers
  odom_sub_ = nh_.subscribe<const nav_msgs::Odometry&>(
      input_topic, 10, &PX4_Realsense_Bridge::odomCallback, this);
  // publishers
  mavros_odom_pub_ =
      nh_.advertise<nav_msgs::Odometry>("/mavros/odometry/out", 10);
  mavros_system_status_pub_ =
      nh_.advertise<mavros_msgs::CompanionProcessStatus>("/mavros/companion_process/status", 1);

  // Both callbacks run on the same ros::spin queue. A paused ROS clock
  // must not disable detection of a stalled input stream.
  last_valid_ = ros::SteadyTime::now();
  timer_ = nh_.createSteadyTimer(ros::WallDuration(0.05), &PX4_Realsense_Bridge::watchdog, this);
}

static bool validCovariance(const boost::array<double, 36>& cov) {
  for (size_t i = 0; i < cov.size(); ++i) {
    if (!std::isfinite(cov[i]) || (i % 7 == 0 && cov[i] < 0)) return false;
  }
  return true;
}

void PX4_Realsense_Bridge::odomCallback(const nav_msgs::Odometry& msg) {
  const ros::Time now = ros::Time::now();
  // A simulated clock reset starts a new replay epoch. An out-of-order
  // message alone must never reset the timestamp check.
  if (ros::Time::isSimTime() && now < last_ros_time_) last_msg_stamp_ = ros::Time();
  last_ros_time_ = now;

  const auto& pos = msg.pose.pose.position;
  const auto& ori = msg.pose.pose.orientation;
  const double q_norm_sq =
      ori.x * ori.x + ori.y * ori.y + ori.z * ori.z + ori.w * ori.w;
  const bool quat_valid = std::isfinite(q_norm_sq) && (q_norm_sq > 1e-6);
  const bool pose_valid =
      std::isfinite(pos.x) && std::isfinite(pos.y) && std::isfinite(pos.z) &&
      quat_valid;

  const auto& cov = msg.pose.covariance;
  if (!pose_valid || !validCovariance(cov)) {
    ROS_WARN_THROTTLE(1.0, "Dropping invalid odometry pose or covariance");
    setStatus(MAV_STATE::MAV_STATE_FLIGHT_TERMINATION);
    return;
  }

  const auto stamp = msg.header.stamp;
  if (stamp.isZero() || now.isZero() || stamp <= last_msg_stamp_ ||
      std::abs(now.toSec() - stamp.toSec()) > max_pose_age_) {
    ROS_WARN_THROTTLE(1.0, "Dropping zero, stale, future or non-increasing odometry timestamp");
    if (system_status_ != MAV_STATE::MAV_STATE_FLIGHT_TERMINATION)
      setStatus(MAV_STATE::MAV_STATE_CRITICAL);
    return;
  }

  // publish odometry msg
  nav_msgs::Odometry output = msg;
  output.header.frame_id = "odom";
  output.child_frame_id = "base_link";

  // Normalize quaternion to guarantee unit length for PX4 EKF2
  const double inv_q_norm = 1.0 / std::sqrt(q_norm_sq);
  output.pose.pose.orientation.x = ori.x * inv_q_norm;
  output.pose.pose.orientation.y = ori.y * inv_q_norm;
  output.pose.pose.orientation.z = ori.z * inv_q_norm;
  output.pose.pose.orientation.w = ori.w * inv_q_norm;

  // If incoming twist is unpopulated (all zero with zero covariance), mark as NaN
  // so PX4 EKF2 will not fuse a fake zero velocity.
  const bool twist_unpopulated =
      std::isnan(msg.twist.covariance[0]) ||
      (msg.twist.covariance[0] == 0.0 &&
       msg.twist.twist.linear.x == 0.0 &&
       msg.twist.twist.linear.y == 0.0 &&
       msg.twist.twist.linear.z == 0.0 &&
       msg.twist.twist.angular.x == 0.0 &&
       msg.twist.twist.angular.y == 0.0 &&
       msg.twist.twist.angular.z == 0.0);
  const auto& v = msg.twist.twist.linear;
  const auto& w = msg.twist.twist.angular;
  if (twist_unpopulated || !validCovariance(msg.twist.covariance) ||
      !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z) ||
      !std::isfinite(w.x) || !std::isfinite(w.y) || !std::isfinite(w.z)) {
    const double nan_val = std::numeric_limits<double>::quiet_NaN();
    output.twist.twist.linear.x = nan_val;
    output.twist.twist.linear.y = nan_val;
    output.twist.twist.linear.z = nan_val;
    output.twist.twist.angular.x = nan_val;
    output.twist.twist.angular.y = nan_val;
    output.twist.twist.angular.z = nan_val;
    output.twist.covariance.fill(0);
    output.twist.covariance[0] = nan_val;
  }

  mavros_odom_pub_.publish(output);
  last_msg_stamp_ = stamp;
  last_valid_ = ros::SteadyTime::now();
  setStatus(std::max({cov[0], cov[7], cov[14]}) > 0.1
                ? MAV_STATE::MAV_STATE_CRITICAL : MAV_STATE::MAV_STATE_ACTIVE);
}

void PX4_Realsense_Bridge::setStatus(MAV_STATE state) {
  const auto now = ros::SteadyTime::now();
  if (state == system_status_ && (now - last_status_).toSec() < 1.0) return;
  system_status_ = state;
  last_status_ = now;
  mavros_msgs::CompanionProcessStatus status;
  status.header.stamp = ros::Time::now();
  status.component = 197;
  status.state = static_cast<uint8_t>(state);
  mavros_system_status_pub_.publish(status);
}

void PX4_Realsense_Bridge::watchdog(const ros::SteadyTimerEvent&) {
  if (system_status_ == MAV_STATE::MAV_STATE_UNINIT) return;
  const bool timed_out = (ros::SteadyTime::now() - last_valid_).toSec() >= 0.5;
  setStatus(timed_out ? MAV_STATE::MAV_STATE_FLIGHT_TERMINATION : system_status_);
}

}  // namespace bridge
