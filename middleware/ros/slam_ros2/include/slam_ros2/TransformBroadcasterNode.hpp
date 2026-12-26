#pragma once

#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/timer.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <slam/data_structures/typedefs.hpp>

namespace spatial_atlas::slam::ros2 {

class TransformBroadcasterNode : public rclcpp::Node {
 public:
  explicit TransformBroadcasterNode(const std::string& nodeName);

  bool readParameters();
  void initTransport();

 private:
  void slam_T_map_robotPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void T_enu_mapPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void publishCoordinateFrameOriginPoses();
  void broadcastStaticTransforms();

  mutable std::mutex mutex_;

  // TODO replace with a map indexed by transform symbol.
  std::optional<slam::TransformSe3> latestT_map_robot_;
  std::optional<slam::TransformSe3> latestT_enu_map_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr slam_T_map_robotSubscriber_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr global_T_enu_mapSubscriber_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr T_map_originPublisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr T_enu_originPublisher_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tfBroadcaster_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> staticTfBroadcaster_;
  std::unique_ptr<tf2_ros::Buffer> tfBuffer_;
  std::unique_ptr<tf2_ros::TransformListener> tfListener_;
  bool broadcastStaticTransformsIsEnabled_{true};
};

}  // namespace spatial_atlas::slam::ros2
