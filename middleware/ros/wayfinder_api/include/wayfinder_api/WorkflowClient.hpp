#pragma once

#include <chrono>
#include <memory>

#include <rclcpp/client.hpp>
#include <rclcpp/node.hpp>

#include <slam_ros2_msgs/msg/operation_mode.hpp>
#include <slam_ros2_msgs/srv/workflow_build_map.hpp>
#include <slam_ros2_msgs/srv/workflow_relocalize.hpp>

#include <slam/enumerations/OperationMode.hpp>

#include "wayfinder_api/RelocalizationOptions.hpp"
#include "wayfinder_api/constants.hpp"
#include "wayfinder_api/typedefs.hpp"

namespace spatial_atlas::wayfinder_api {

struct WorkflowClient {
  explicit WorkflowClient(const std::shared_ptr<rclcpp::Node>& node);

  bool spinWorkflowBuildMap(slam::OperationMode operationMode = slam::OperationMode::kLocalizationAndMapping,
                            TimeoutDuration waitForServiceTimeout = kDefaultWaitForServiceTimeout,
                            TimeoutDuration waitForResponseTimeout = kDefaultWaitForResponseTimeout);
  bool spinWorkflowRelocalize(const RelocalizationOptions& options,
                              TimeoutDuration waitForServiceTimeout = kDefaultWaitForServiceTimeout,
                              TimeoutDuration waitForResponseTimeout = kDefaultWaitForResponseTimeout);

 private:
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Client<slam_ros2_msgs::srv::WorkflowBuildMap>::SharedPtr spinWorkflowBuildMapClient_;
  rclcpp::Client<slam_ros2_msgs::srv::WorkflowRelocalize>::SharedPtr spinWorkflowRelocalizeClient_;
};

}  // namespace spatial_atlas::wayfinder_api
