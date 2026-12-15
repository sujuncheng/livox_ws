#include "../../include/PX4_realsense_bridge/PX4_realsense_bridge.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <limits>
#include <mutex>
#include <string>
#include <thread>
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
  ROS_INFO_STREAM("px4_realsense_bridge subscribing to odometry topic: " << input_topic);

  // initialize subscribers
  odom_sub_ = nh_.subscribe<const nav_msgs::Odometry&>(
      input_topic, 10, &PX4_Realsense_Bridge::odomCallback, this);
  // publishers
  mavros_odom_pub_ =
      nh_.advertise<nav_msgs::Odometry>("/mavros/odometry/out", 10);
  mavros_system_status_pub_ =
      nh_.advertise<mavros_msgs::CompanionProcessStatus>("/mavros/companion_process/status", 1);

  last_callback_time = ros::Time::now();

  status_mutex_.reset(new std::mutex);
  worker_ = std::thread(&PX4_Realsense_Bridge::publishSystemStatus, this);
}

PX4_Realsense_Bridge::~PX4_Realsense_Bridge() {
  if (worker_.joinable()) {
    worker_.join();
  }
}


void PX4_Realsense_Bridge::odomCallback(const nav_msgs::Odometry& msg) {
  const auto& pos = msg.pose.pose.position;
  const auto& ori = msg.pose.pose.orientation;
  const bool pose_valid =
      std::isfinite(pos.x) && std::isfinite(pos.y) && std::isfinite(pos.z) &&
      std::isfinite(ori.x) && std::isfinite(ori.y) && std::isfinite(ori.z) &&
      std::isfinite(ori.w);

  if (pose_valid) {
    // publish odometry msg
    nav_msgs::Odometry output = msg;
    output.header.frame_id = "odom";
    output.child_frame_id = "base_link";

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
    if (twist_unpopulated) {
      const double nan_val = std::numeric_limits<double>::quiet_NaN();
      output.twist.twist.linear.x = nan_val;
      output.twist.twist.linear.y = nan_val;
      output.twist.twist.linear.z = nan_val;
      output.twist.twist.angular.x = nan_val;
      output.twist.twist.angular.y = nan_val;
      output.twist.twist.angular.z = nan_val;
      output.twist.covariance[0] = nan_val;
    }

    mavros_odom_pub_.publish(output);
  } else {
    ROS_WARN_THROTTLE(1.0, "Received non-finite pose from Fast-LIO, skipping publish.");
  }

  { // lock mutex
    std::lock_guard<std::mutex> status_guard(*(status_mutex_));

    flag_first_pose_received = true;
    last_system_status_ = system_status_;

    // Evaluate LIO confidence continuously from position variance (x, y, z)
    const double var_x = msg.pose.covariance[0];
    const double var_y = msg.pose.covariance[7];
    const double var_z = msg.pose.covariance[14];
    const bool cov_finite = std::isfinite(var_x) && std::isfinite(var_y) && std::isfinite(var_z);
    const double max_pos_var = cov_finite ? std::max({var_x, var_y, var_z}) : std::numeric_limits<double>::infinity();

    if (!pose_valid || !cov_finite || max_pos_var > 1.0) {
      system_status_ = MAV_STATE::MAV_STATE_FLIGHT_TERMINATION;
    } else if (max_pos_var > 0.1) {
      system_status_ = MAV_STATE::MAV_STATE_CRITICAL;
    } else {
      system_status_ = MAV_STATE::MAV_STATE_ACTIVE;
    }

    // publish system status immediately if it changed
    if (last_system_status_ != system_status_) {
      mavros_msgs::CompanionProcessStatus status_msg;

      status_msg.header.stamp = ros::Time::now();
      status_msg.component = 197;  // MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY
      status_msg.state = (int)system_status_;

      mavros_system_status_pub_.publish(status_msg);
    }

    last_callback_time = ros::Time::now();
  }
}


void PX4_Realsense_Bridge::publishSystemStatus() {
  while (ros::ok()) {
    for (int i = 0; i < 10 && ros::ok(); ++i) {
      ros::Duration(0.1).sleep();
    }
    if (!ros::ok()) {
      break;
    }

    std::lock_guard<std::mutex> status_guard(*(status_mutex_));

    if (flag_first_pose_received) { // only send heartbeat if we receive pose estimates at all
      // check if we received a recent update
      if ((ros::Time::now() - last_callback_time) > ros::Duration(0.5)) {
        ROS_WARN_STREAM("Stopped receiving data from Fast-Lio");
        system_status_ = MAV_STATE::MAV_STATE_FLIGHT_TERMINATION;
      }

      mavros_msgs::CompanionProcessStatus status_msg;
      status_msg.header.stamp = ros::Time::now();
      status_msg.component = 197;  // MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY
      status_msg.state = (int)system_status_;

      mavros_system_status_pub_.publish(status_msg);
    }
  }
}

}
