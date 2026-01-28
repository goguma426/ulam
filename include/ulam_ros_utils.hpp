#pragma once

#include <Eigen/Core>
#include <chrono>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <rclcpp/rclcpp.hpp>
#include <ulam/types.hpp>

namespace ulam {
inline std::chrono::nanoseconds toChronoNs(const rclcpp::Duration& duration) {
  return std::chrono::nanoseconds(duration.nanoseconds());
}

inline rclcpp::Duration toRclDuration(const std::chrono::nanoseconds& ns) {
  return rclcpp::Duration::from_nanoseconds(ns.count());
}

inline nanoSec toNanoSec(const rclcpp::Time& time) {
  return time.nanoseconds();
}

inline rclcpp::Time toRclTime(const nanoSec& ns) { return rclcpp::Time(ns); }

inline geometry_msgs::msg::Pose toPoseMsg(const SE3& pose) {
  geometry_msgs::msg::Pose msg;

  msg.position.x = pose.translation().x();
  msg.position.y = pose.translation().y();
  msg.position.z = pose.translation().z();

  msg.orientation.x = pose.quaternion().x();
  msg.orientation.y = pose.quaternion().y();
  msg.orientation.z = pose.quaternion().z();
  msg.orientation.w = pose.quaternion().w();

  return msg;
}

inline geometry_msgs::msg::Transform toTransformMsg(const SE3& pose) {
  geometry_msgs::msg::Transform msg;

  msg.translation.x = pose.translation().x();
  msg.translation.y = pose.translation().y();
  msg.translation.z = pose.translation().z();

  msg.rotation.x = pose.quaternion().x();
  msg.rotation.y = pose.quaternion().y();
  msg.rotation.z = pose.quaternion().z();
  msg.rotation.w = pose.quaternion().w();

  return msg;
}

inline SE3 fromPoseMsg(const geometry_msgs::msg::Pose& msg) {
  SE3 pose;

  pose.t_ = Eigen::Vector3d(msg.position.x, msg.position.y, msg.position.z);
  pose.q_ = Eigen::Quaterniond(msg.orientation.w, msg.orientation.x,
                              msg.orientation.y, msg.orientation.z);

  return pose;
}
}  // namespace ulam