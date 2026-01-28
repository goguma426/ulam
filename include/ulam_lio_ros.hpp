// clang-format off
#pragma once

#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>

#include <pcl_conversions/pcl_conversions.h>

#include <ulam/lio/ulam_lio.hpp>
#include <ulam/types.hpp>

#include "ulam/srv/initialize_localizer.hpp"

#include "ulam_ros_utils.hpp"
// clang-format on

namespace ulam {

class UlamLIONode : public rclcpp::Node {
 public:
  UlamLIONode(const rclcpp::NodeOptions& node_options = rclcpp::NodeOptions())
      : rclcpp::Node("ulam_lio", node_options) {
    this->declare_parameter("config_yaml", "");
    this->declare_parameter("map_frame", "map");
    this->declare_parameter("odom_frame", "odom");
    this->declare_parameter("lidar_frame", "laser_scanner_link");
    this->declare_parameter("imu_frame", "imu_link");
    this->declare_parameter("base_frame", "base_link");
    this->declare_parameter("broadcast_static_tf", true);
    this->get_parameter("config_yaml", config_yaml_);
    this->get_parameter("map_frame", map_frame_);
    this->get_parameter("odom_frame", odom_frame_);
    this->get_parameter("lidar_frame", lidar_frame_);
    this->get_parameter("imu_frame", imu_frame_);
    this->get_parameter("base_frame", base_frame_);
    bool broadcast_static_tf;
    this->get_parameter("broadcast_static_tf", broadcast_static_tf);

    // Subscriptions
    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    auto point_cloud_sub_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    point_cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/point_cloud", point_cloud_sub_qos,
        std::bind(&UlamLIONode::pointCloudCallback, this,
                  std::placeholders::_1),
        sub_options);
    auto imu_sub_qos = rclcpp::QoS(rclcpp::KeepLast(4000)).reliable();
    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
        "/imu/data", imu_sub_qos,
        std::bind(&UlamLIONode::imuCallback, this, std::placeholders::_1),
        sub_options);

    // Publishers
    auto odom_pub_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    odom_pub_ =
        this->create_publisher<nav_msgs::msg::Odometry>("odom", odom_pub_qos);
    auto pose_pub_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "pose", pose_pub_qos);
    auto point_cloud_pub_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    point_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "matched_cloud", point_cloud_pub_qos);
    auto feature_cloud_pub_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    feature_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "feature_cloud", feature_cloud_pub_qos);
    auto map_cloud_pub_qos =
        rclcpp::QoS(rclcpp::KeepLast(343)).reliable().transient_local();
    map_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "map_cloud", map_cloud_pub_qos);

    localizer_ = std::make_unique<Localizer>(config_yaml_);

    initialization_service_ =
        this->create_service<ulam::srv::InitializeLocalizer>(
            "initialize_localizer",
            std::bind(&UlamLIONode::initializeLocalizerCallback, this,
                      std::placeholders::_1, std::placeholders::_2));

    // transform broadcaster
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

    if (broadcast_static_tf) {
      tf_static_broadcaster_ =
          std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);

      geometry_msgs::msg::TransformStamped i2l_static_tf;
      i2l_static_tf.header.stamp = this->get_clock()->now();
      i2l_static_tf.header.frame_id = imu_frame_;
      i2l_static_tf.child_frame_id = lidar_frame_;
      const auto& i2l = localizer_->getI2L();
      i2l_static_tf.transform.translation.x = i2l.translation().x();
      i2l_static_tf.transform.translation.y = i2l.translation().y();
      i2l_static_tf.transform.translation.z = i2l.translation().z();
      i2l_static_tf.transform.rotation.x = i2l.quaternion().x();
      i2l_static_tf.transform.rotation.y = i2l.quaternion().y();
      i2l_static_tf.transform.rotation.z = i2l.quaternion().z();
      i2l_static_tf.transform.rotation.w = i2l.quaternion().w();
      tf_static_broadcaster_->sendTransform(i2l_static_tf);

      geometry_msgs::msg::TransformStamped i2b_static_tf;
      i2b_static_tf.header.stamp = this->get_clock()->now();
      i2b_static_tf.header.frame_id = imu_frame_;
      i2b_static_tf.child_frame_id = base_frame_;
      i2b_static_tf.transform.rotation.w = 1.0;
      tf_static_broadcaster_->sendTransform(i2b_static_tf);
    }

    RCLCPP_INFO(this->get_logger(), "ULAM Localizer ROS Node is up!");
    if (localizer_->getMode() == Localizer::Mode::MAPPING) {
      RCLCPP_INFO(this->get_logger(),
                  "MAPPING mode is active: please call the "
                  "initialize_localizer service with the desired origin pose");
    } else if (localizer_->getMode() == Localizer::Mode::POSITIONING) {
      geometry_msgs::msg::TransformStamped map_odom_static_tf;
      map_odom_static_tf.header.stamp = this->get_clock()->now();
      map_odom_static_tf.header.frame_id = map_frame_;
      map_odom_static_tf.child_frame_id = odom_frame_;
      map_odom_static_tf.transform.rotation.w = 1.0;
      tf_static_broadcaster_->sendTransform(map_odom_static_tf);
      RCLCPP_INFO(this->get_logger(),
                  "POSITIONING mode is active: please call the "
                  "initialize_localizer service with the current pose in map");
    }

    // Timer for tf publishing, etc..
    ticker_ = rclcpp::create_timer(this, this->get_clock(),
                                   std::chrono::milliseconds(50),
                                   [this]() { updateLoop(); });
  }
  ~UlamLIONode() {};

  void pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    pcl::PointCloud<pcl::PointXYZIT>::Ptr cloud(
        new pcl::PointCloud<pcl::PointXYZIT>);
    pcl::fromROSMsg(*msg, *cloud);

    // ulam convention:
    // the timestamp of the point cloud is the timestamp of the last point in
    // the scan. this varies depending on dataset and/or sensor manufacturer.
    // adapt as needed.

    const nanoSec timestamp_start =
        static_cast<nanoSec>(cloud->points.front().timestamp * 1e9);
    const nanoSec timestamp_end =
        static_cast<nanoSec>(cloud->points.back().timestamp * 1e9);

    localizer_->queuePointCloud({timestamp_start, timestamp_end, cloud});
  }

  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    if (!localizer_) {
      return;
    }
    const nanoSec timestamp = toNanoSec(msg->header.stamp);

    const Eigen::Vector3d linear_acc(msg->linear_acceleration.x,
                                     msg->linear_acceleration.y,
                                     msg->linear_acceleration.z);
    const Eigen::Vector3d angular_vel(msg->angular_velocity.x,
                                      msg->angular_velocity.y,
                                      msg->angular_velocity.z);

    localizer_->queueImu({timestamp, linear_acc, angular_vel});
  }

  void initializeLocalizerCallback(
      const std::shared_ptr<ulam::srv::InitializeLocalizer::Request> request,
      std::shared_ptr<ulam::srv::InitializeLocalizer::Response> response) {
    localizer_->initialize(fromPoseMsg(request->pose));
    const auto& map_clouds = localizer_->getChunkClouds();
    for (const auto& cloud : map_clouds) {
      if (!cloud) {
        continue;
      }
      sensor_msgs::msg::PointCloud2 map_cloud_msg;
      pcl::toROSMsg(*cloud, map_cloud_msg);
      map_cloud_msg.header.stamp = this->get_clock()->now();
      map_cloud_msg.header.frame_id = map_frame_;
      map_cloud_pub_->publish(map_cloud_msg);
    }
    response->success = true;
  }

 private:
  void updateLoop() {
    if (!localizer_) {
      return;
    }
    // geometry_msgs::msg::PoseStamped pose_msg;
    geometry_msgs::msg::TransformStamped transform_msg;

    const auto pose = localizer_->getPose();
    if (pose.timestamp > last_pose_timestamp_) {
      last_pose_timestamp_ = pose.timestamp;

      transform_msg.header.stamp = toRclTime(pose.timestamp);
      transform_msg.header.frame_id = odom_frame_;
      transform_msg.child_frame_id = imu_frame_;
      transform_msg.transform = toTransformMsg(pose.pose);
      tf_broadcaster_->sendTransform(transform_msg);

      //   pose_msg.header.stamp = toRclTime(pose.timestamp);
      //   pose_msg.header.frame_id = imu_frame_;
      //   pose_msg.pose = toPoseMsg(pose.pose);
      //   pose_pub_->publish(pose_msg);
    }

    const auto cloud_data = localizer_->getDebugCloud();
    if (cloud_data.cloud and
        cloud_data.timestamp > last_debug_cloud_timestamp_) {
      last_debug_cloud_timestamp_ = cloud_data.timestamp;

      sensor_msgs::msg::PointCloud2 debug_cloud_msg;
      pcl::toROSMsg(*cloud_data.cloud, debug_cloud_msg);
      debug_cloud_msg.header.stamp = toRclTime(cloud_data.timestamp);
      debug_cloud_msg.header.frame_id = imu_frame_;
      point_cloud_pub_->publish(debug_cloud_msg);
    }
    if (cloud_data.feature_cloud and
        cloud_data.feature_timestamp > last_feature_cloud_timestamp_) {
      last_feature_cloud_timestamp_ = cloud_data.feature_timestamp;

      sensor_msgs::msg::PointCloud2 debug_feature_cloud_msg;
      pcl::toROSMsg(*cloud_data.feature_cloud, debug_feature_cloud_msg);
      debug_feature_cloud_msg.header.stamp =
          toRclTime(cloud_data.feature_timestamp);
      debug_feature_cloud_msg.header.frame_id = imu_frame_;
      feature_cloud_pub_->publish(debug_feature_cloud_msg);
    }
  }

  nanoSec last_pose_timestamp_ = 0;
  nanoSec last_debug_cloud_timestamp_ = 0;
  nanoSec last_feature_cloud_timestamp_ = 0;

  std::unique_ptr<Localizer> localizer_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr
      point_cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr point_cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      feature_cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_cloud_pub_;

  rclcpp::Service<ulam::srv::InitializeLocalizer>::SharedPtr
      initialization_service_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_static_broadcaster_;

  rclcpp::TimerBase::SharedPtr ticker_;

  std::string config_yaml_;
  std::string map_frame_;
  std::string odom_frame_;
  std::string lidar_frame_;
  std::string imu_frame_;
  std::string base_frame_;
};

}  // namespace ulam

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(ulam::UlamLIONode)