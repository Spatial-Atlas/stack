#pragma once

#include <memory>
#include <string>

#include <tl/expected.hpp>

#include <slam/kinematics/CoordinateFramesManager.hpp>
#include <slam/SlamManager.hpp>

#include <rclcpp/node.hpp>

#include <slam_ros2_msgs/srv/workflow_relocalize.hpp>

namespace spatial_atlas::slam::ros2 {

tl::expected<Relocalizer::RetrieveInitialGuessFn, std::string> generateLambdaForInitialGuessRetrieval(
    const slam_ros2_msgs::srv::WorkflowRelocalize::Request& request, const std::shared_ptr<rclcpp::Node>& node,
    const CoordinateFrames& coordinateFrames, TimeDuration waitForMessageTimeout);

tl::expected<Relocalizer::WaitForPointCloudFn, std::string> generateLambdaForPointCloudRetrieval(
    const std::shared_ptr<rclcpp::Node>& node, const std::string& pointCloudTopic, const CoordinateFrames& coordinateFrames,
    TimeDuration waitForMessageTimeout);

}  // namespace spatial_atlas::slam::ros2
