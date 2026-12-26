#pragma once

#include <rclcpp/node.hpp>

#include <tf2_ros/buffer.h>

namespace spatial_atlas::slam::ros2 {

bool configureCoordinateFramesManager(rclcpp::Node& node, const tf2_ros::Buffer& tfBuffer);

}  // namespace spatial_atlas::slam::ros2
