#pragma once

#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <rclcpp/callback_group.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/service.hpp>

#include <file_handling_ros2_msgs/srv/load_file.hpp>
#include <file_handling_ros2_msgs/srv/save_file.hpp>
#include <slam/data_structures/GeodeticAnchor.hpp>
#include <slam/data_structures/typedefs.hpp>
#include <slam_ros2_msgs/srv/get_geodetic_anchor.hpp>
#include <slam_ros2_msgs/srv/set_geodetic_anchor.hpp>
#include <slam_ros2_msgs/srv/switch_fusion_anchoring_mode.hpp>
#include <slam_ros2_msgs/srv/switch_generic_operation_mode.hpp>
#include <slam_ros2_msgs/srv/switch_operation_mode.hpp>
#include <slam_ros2_msgs/srv/workflow_build_map.hpp>
#include <slam_ros2_msgs/srv/workflow_relocalize.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <slam/enumerations/FusionAnchoringMode.hpp>
#include <slam/enumerations/GenericOperationMode.hpp>
#include <slam/enumerations/OperationMode.hpp>

namespace spatial_atlas::slam::ros2 {

class OrchestratorNode : public rclcpp::Node {
 public:
  OrchestratorNode(const std::string& nodeName, const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

  bool readParameters();
  void initTransport();

  bool switchFusionOperationMode(slam::GenericOperationMode desiredOperationMode);
  bool switchSlamOperationMode(slam::OperationMode desiredOperationMode);

  bool switchFusionAnchoringMode(slam::FusionAnchoringMode desiredAnchoringMode);
  std::optional<slam::GeodeticAnchor> fetchGeodeticAnchorFromFusion();
  std::optional<slam::GeodeticAnchor> fetchGeodeticAnchorFromSlam();
  bool setSlamAnchor(const slam::GeodeticAnchor& geodeticAnchor);
  bool setFusionAnchor(const slam::GeodeticAnchor& geodeticAnchor);

  bool resetFusion();
  bool resetSlam();

  void loadMapFromFileServiceCallback(const std::shared_ptr<file_handling_ros2_msgs::srv::LoadFile::Request> request,
                                      std::shared_ptr<file_handling_ros2_msgs::srv::LoadFile::Response> response);
  void saveMapToFileServiceCallback(const std::shared_ptr<file_handling_ros2_msgs::srv::SaveFile::Request> request,
                                    std::shared_ptr<file_handling_ros2_msgs::srv::SaveFile::Response> response);
  void spinWorkflowBuildMapServiceCallback(const std::shared_ptr<slam_ros2_msgs::srv::WorkflowBuildMap::Request> request,
                                           std::shared_ptr<slam_ros2_msgs::srv::WorkflowBuildMap::Response> response);
  void spinWorkflowRelocalizeServiceCallback(const std::shared_ptr<slam_ros2_msgs::srv::WorkflowRelocalize::Request> request,
                                             std::shared_ptr<slam_ros2_msgs::srv::WorkflowRelocalize::Response> response);

 private:
  void initializeSystems();

  // Service servers
  rclcpp::CallbackGroup::SharedPtr serviceCallbackGroup_;
  rclcpp::Service<file_handling_ros2_msgs::srv::LoadFile>::SharedPtr loadMapFromFileService_;
  rclcpp::Service<file_handling_ros2_msgs::srv::SaveFile>::SharedPtr saveMapToFileService_;
  rclcpp::Service<slam_ros2_msgs::srv::WorkflowBuildMap>::SharedPtr spinWorkflowBuildMapService_;
  rclcpp::Service<slam_ros2_msgs::srv::WorkflowRelocalize>::SharedPtr spinWorkflowRelocalizeService_;

  // Service clients
  rclcpp::CallbackGroup::SharedPtr clientCallbackGroup_;
  rclcpp::Client<slam_ros2_msgs::srv::SwitchFusionAnchoringMode>::SharedPtr fusionSwitchAnchoringModeClient_;
  rclcpp::Client<slam_ros2_msgs::srv::SetGeodeticAnchor>::SharedPtr fusionSetAnchorClient_;
  rclcpp::Client<slam_ros2_msgs::srv::GetGeodeticAnchor>::SharedPtr fusionFetchAnchorClient_;
  rclcpp::Client<slam_ros2_msgs::srv::SwitchGenericOperationMode>::SharedPtr fusionSwitchOperationModeClient_;
  rclcpp::Client<slam_ros2_msgs::srv::SwitchOperationMode>::SharedPtr slamSwitchOperationModeClient_;
  rclcpp::Client<slam_ros2_msgs::srv::WorkflowRelocalize>::SharedPtr slamWorkflowRelocalizeClient_;
  rclcpp::Client<slam_ros2_msgs::srv::GetGeodeticAnchor>::SharedPtr slamFetchAnchorClient_;
  rclcpp::Client<slam_ros2_msgs::srv::SetGeodeticAnchor>::SharedPtr slamSetAnchorClient_;
  rclcpp::Client<file_handling_ros2_msgs::srv::LoadFile>::SharedPtr slamLoadMapFromFileClient_;
  rclcpp::Client<file_handling_ros2_msgs::srv::SaveFile>::SharedPtr slamSaveMapToFileClient_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr fusionResetClient_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr slamResetClient_;

  // Declared after the ROS clients so its destructor joins the worker before the clients are destroyed.
  std::jthread initializationThread_;

  // Constants
  const TimeDuration waitForServiceTimeout = std::chrono::seconds(3);
  const TimeDuration waitForResponseTimeout = std::chrono::seconds(10);
};

}  // namespace spatial_atlas::slam::ros2
