#include "slam_ros2/OrchestratorNode.hpp"

#include <chrono>
#include <filesystem>

#include <logging/EventSink.hpp>

#include <rclcpp/executors.hpp>
#include <rclcpp/future_return_code.hpp>

#include "slam_ros2/utilities/Ros2EventSinkBackend.hpp"
#include "slam_ros2/utilities/deserialization.hpp"
#include "slam_ros2/utilities/serialization.hpp"

namespace spatial_atlas::slam::ros2 {

OrchestratorNode::OrchestratorNode(const std::string& nodeName, const rclcpp::NodeOptions& options) : rclcpp::Node(nodeName, options) {
}

bool OrchestratorNode::readParameters() {
  if (!configureEventSink(*this)) {
    logging::log(logging::EventSeverity::kError, "Failed to configure event sink.");
    return false;
  }
  this->declare_parameter<std::string>("initial_state.map_file_path", "");

  return true;
}

void OrchestratorNode::initTransport() {
  // Keep orchestrator service servers and downstream service clients in separate callback groups.
  // Rationale: orchestrator callbacks synchronously wait on other services (service-in-service flow).
  // If both run in the same mutually-exclusive group, client response handling can be starved and
  // requests may time out even though downstream services completed successfully.
  serviceCallbackGroup_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  clientCallbackGroup_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

  const auto servicesQos = rmw_qos_profile_services_default;

  // Service clients
  /// Trajectory fusion
  fusionSwitchAnchoringModeClient_ = this->create_client<slam_ros2_msgs::srv::SwitchFusionAnchoringMode>(
      "/trajectory_fuser/switch_fusion_anchoring_mode", servicesQos, clientCallbackGroup_);
  fusionSetAnchorClient_ = this->create_client<slam_ros2_msgs::srv::SetGeodeticAnchor>("/trajectory_fuser/set_geodetic_anchor", servicesQos,
                                                                                       clientCallbackGroup_);
  fusionFetchAnchorClient_ = this->create_client<slam_ros2_msgs::srv::GetGeodeticAnchor>("/trajectory_fuser/get_geodetic_anchor",
                                                                                         servicesQos, clientCallbackGroup_);
  fusionSwitchOperationModeClient_ = this->create_client<slam_ros2_msgs::srv::SwitchGenericOperationMode>(
      "/trajectory_fuser/switch_operation_mode", servicesQos, clientCallbackGroup_);
  /// SLAM
  slamFetchAnchorClient_ =
      this->create_client<slam_ros2_msgs::srv::GetGeodeticAnchor>("/slam/get_geodetic_anchor", servicesQos, clientCallbackGroup_);
  slamSetAnchorClient_ =
      this->create_client<slam_ros2_msgs::srv::SetGeodeticAnchor>("/slam/set_geodetic_anchor", servicesQos, clientCallbackGroup_);
  slamLoadMapFromFileClient_ =
      this->create_client<file_handling_ros2_msgs::srv::LoadFile>("/slam/load_map_from_file", servicesQos, clientCallbackGroup_);
  slamSaveMapToFileClient_ =
      this->create_client<file_handling_ros2_msgs::srv::SaveFile>("/slam/save_map_to_file", servicesQos, clientCallbackGroup_);
  fusionResetClient_ = this->create_client<std_srvs::srv::Trigger>("/trajectory_fuser/reset", servicesQos, clientCallbackGroup_);
  slamResetClient_ = this->create_client<std_srvs::srv::Trigger>("/slam/reset", servicesQos, clientCallbackGroup_);
  slamSwitchOperationModeClient_ =
      this->create_client<slam_ros2_msgs::srv::SwitchOperationMode>("/slam/switch_operation_mode", servicesQos, clientCallbackGroup_);
  slamWorkflowRelocalizeClient_ =
      this->create_client<slam_ros2_msgs::srv::WorkflowRelocalize>("/slam/relocalize", servicesQos, clientCallbackGroup_);

  // Service servers
  loadMapFromFileService_ = this->create_service<file_handling_ros2_msgs::srv::LoadFile>(
      "/orchestrator/load_map_from_file",
      std::bind(&OrchestratorNode::loadMapFromFileServiceCallback, this, std::placeholders::_1, std::placeholders::_2), servicesQos,
      serviceCallbackGroup_);
  saveMapToFileService_ = this->create_service<file_handling_ros2_msgs::srv::SaveFile>(
      "/orchestrator/save_map_to_file",
      std::bind(&OrchestratorNode::saveMapToFileServiceCallback, this, std::placeholders::_1, std::placeholders::_2), servicesQos,
      serviceCallbackGroup_);
  spinWorkflowBuildMapService_ = this->create_service<slam_ros2_msgs::srv::WorkflowBuildMap>(
      "/orchestrator/workflow_build_map",
      std::bind(&OrchestratorNode::spinWorkflowBuildMapServiceCallback, this, std::placeholders::_1, std::placeholders::_2), servicesQos,
      serviceCallbackGroup_);
  spinWorkflowRelocalizeService_ = this->create_service<slam_ros2_msgs::srv::WorkflowRelocalize>(
      "/orchestrator/workflow_relocalize_in_prior_map",
      std::bind(&OrchestratorNode::spinWorkflowRelocalizeServiceCallback, this, std::placeholders::_1, std::placeholders::_2), servicesQos,
      serviceCallbackGroup_);

  initializationThread_ = std::jthread([this]() { initializeSystems(); });
}

void OrchestratorNode::initializeSystems() {
  const std::string startupMapFilePath = this->get_parameter("initial_state.map_file_path").as_string();
  if (startupMapFilePath.empty()) {
    logging::log(logging::EventSeverity::kDebug, "No startup map file path provided. Skipping map load.");
    return;
  }

  std::error_code fileSystemError;
  if (!std::filesystem::exists(startupMapFilePath, fileSystemError)) {
    const std::string errorDetails = fileSystemError ? ": " + fileSystemError.message() : ".";
    logging::log(logging::EventSeverity::kError, "Startup map file '" + startupMapFilePath + "' does not exist" + errorDetails);
    return;
  }

  auto request = std::make_shared<file_handling_ros2_msgs::srv::LoadFile::Request>();
  request->file_path = startupMapFilePath;
  auto response = std::make_shared<file_handling_ros2_msgs::srv::LoadFile::Response>();
  loadMapFromFileServiceCallback(request, response);
  if (!response->success) {
    logging::log(logging::EventSeverity::kError, "Failed to load startup map '" + startupMapFilePath + "': " + response->message);
  }
}

bool OrchestratorNode::switchFusionOperationMode(const slam::GenericOperationMode desiredOperationMode) {
  if (!fusionSwitchOperationModeClient_->wait_for_service(waitForServiceTimeout)) {
    logging::log(logging::EventSeverity::kError, "Fusion operation mode switch service is unavailable.");
    return false;
  }

  slam_ros2_msgs::srv::SwitchGenericOperationMode::Request request;
  request.desired_operation_mode = serialize(desiredOperationMode);

  auto future = fusionSwitchOperationModeClient_->async_send_request(
      std::make_shared<slam_ros2_msgs::srv::SwitchGenericOperationMode::Request>(request));
  if (future.wait_for(waitForResponseTimeout) != std::future_status::ready) {
    logging::log(logging::EventSeverity::kError, "Timed out waiting for fusion operation mode switch service response.");
    return false;
  }
  const auto response = future.get();
  if (response == nullptr) {
    logging::log(logging::EventSeverity::kError, "Received null response from fusion operation mode switch service.");
    return false;
  }
  if (!response->success) {
    logging::log(logging::EventSeverity::kError, "Failed to switch fusion operation mode: " + response->message);
    return false;
  }

  return true;
}

bool OrchestratorNode::switchSlamOperationMode(const slam::OperationMode desiredOperationMode) {
  if (!slamSwitchOperationModeClient_->wait_for_service(waitForServiceTimeout)) {
    logging::log(logging::EventSeverity::kError, "SLAM operation mode switch service is unavailable.");
    return false;
  }

  slam_ros2_msgs::srv::SwitchOperationMode::Request request;
  request.desired_operation_mode = serialize(desiredOperationMode);

  auto future =
      slamSwitchOperationModeClient_->async_send_request(std::make_shared<slam_ros2_msgs::srv::SwitchOperationMode::Request>(request));
  if (future.wait_for(waitForResponseTimeout) != std::future_status::ready) {
    logging::log(logging::EventSeverity::kError, "Timed out waiting for SLAM operation mode switch service response.");
    return false;
  }
  const auto response = future.get();
  if (response == nullptr) {
    logging::log(logging::EventSeverity::kError, "Received null response from SLAM operation mode switch service.");
    return false;
  }
  if (!response->success) {
    logging::log(logging::EventSeverity::kError, "Failed to switch SLAM operation mode: " + response->message);
    return false;
  }

  return true;
}

bool OrchestratorNode::switchFusionAnchoringMode(const slam::FusionAnchoringMode desiredAnchoringMode) {
  if (!fusionSwitchAnchoringModeClient_->wait_for_service(waitForServiceTimeout)) {
    logging::log(logging::EventSeverity::kError, "Fusion anchoring mode switch service is unavailable.");
    return false;
  }

  slam_ros2_msgs::srv::SwitchFusionAnchoringMode::Request request;
  request.desired_fusion_anchoring_mode = serialize(desiredAnchoringMode);

  auto future = fusionSwitchAnchoringModeClient_->async_send_request(
      std::make_shared<slam_ros2_msgs::srv::SwitchFusionAnchoringMode::Request>(request));
  if (future.wait_for(waitForResponseTimeout) != std::future_status::ready) {
    logging::log(logging::EventSeverity::kError, "Timed out waiting for fusion anchoring mode switch service response.");
    return false;
  }
  const auto response = future.get();
  if (response == nullptr) {
    logging::log(logging::EventSeverity::kError, "Received null response from fusion anchoring mode switch service.");
    return false;
  }
  if (!response->success) {
    logging::log(logging::EventSeverity::kError, "Failed to switch fusion anchoring mode: " + response->message);
    return false;
  }

  return true;
}

std::optional<slam::GeodeticAnchor> OrchestratorNode::fetchGeodeticAnchorFromFusion() {
  if (!fusionFetchAnchorClient_->wait_for_service(waitForServiceTimeout)) {
    logging::log(logging::EventSeverity::kError, "Fusion get geodetic anchor service is unavailable.");
    return std::nullopt;
  }

  slam_ros2_msgs::srv::GetGeodeticAnchor::Request request;
  auto future = fusionFetchAnchorClient_->async_send_request(std::make_shared<slam_ros2_msgs::srv::GetGeodeticAnchor::Request>(request));
  if (future.wait_for(waitForResponseTimeout) != std::future_status::ready) {
    logging::log(logging::EventSeverity::kError, "Timed out waiting for fusion get geodetic anchor service response.");
    return std::nullopt;
  }
  const auto response = future.get();
  if (response == nullptr) {
    logging::log(logging::EventSeverity::kError, "Received null response from fusion get geodetic anchor service.");
    return std::nullopt;
  }
  if (!response->success) {
    logging::log(logging::EventSeverity::kError, "Failed to fetch geodetic anchor from fusion: " + response->message);
    return std::nullopt;
  }
  const auto geodeticAnchor = deserialize(response->geodetic_anchor);
  if (!geodeticAnchor.has_value()) {
    logging::log(logging::EventSeverity::kError, "Failed to deserialize geodetic anchor from fusion response.");
    return std::nullopt;
  }
  return geodeticAnchor.value();
}

std::optional<slam::GeodeticAnchor> OrchestratorNode::fetchGeodeticAnchorFromSlam() {
  if (!slamFetchAnchorClient_->wait_for_service(waitForServiceTimeout)) {
    logging::log(logging::EventSeverity::kError, "SLAM get geodetic anchor service is unavailable.");
    return std::nullopt;
  }

  slam_ros2_msgs::srv::GetGeodeticAnchor::Request request;
  auto future = slamFetchAnchorClient_->async_send_request(std::make_shared<slam_ros2_msgs::srv::GetGeodeticAnchor::Request>(request));
  if (future.wait_for(waitForResponseTimeout) != std::future_status::ready) {
    logging::log(logging::EventSeverity::kError, "Timed out waiting for SLAM get geodetic anchor service response.");
    return std::nullopt;
  }

  const auto response = future.get();
  if (response == nullptr) {
    logging::log(logging::EventSeverity::kError, "Received null response from SLAM get geodetic anchor service.");
    return std::nullopt;
  }
  if (!response->success) {
    logging::log(logging::EventSeverity::kError, "Failed to fetch geodetic anchor from SLAM: " + response->message);
    return std::nullopt;
  }

  const auto geodeticAnchor = deserialize(response->geodetic_anchor);
  if (!geodeticAnchor.has_value()) {
    logging::log(logging::EventSeverity::kError, "Failed to deserialize geodetic anchor from SLAM response.");
    return std::nullopt;
  }

  return geodeticAnchor.value();
}

bool OrchestratorNode::setSlamAnchor(const slam::GeodeticAnchor& geodeticAnchor) {
  if (!slamSetAnchorClient_->wait_for_service(waitForServiceTimeout)) {
    logging::log(logging::EventSeverity::kError, "SLAM set geodetic anchor service is unavailable.");
    return false;
  }

  slam_ros2_msgs::srv::SetGeodeticAnchor::Request request;
  request.geodetic_anchor = serialize(geodeticAnchor);

  auto future = slamSetAnchorClient_->async_send_request(std::make_shared<slam_ros2_msgs::srv::SetGeodeticAnchor::Request>(request));
  if (future.wait_for(waitForResponseTimeout) != std::future_status::ready) {
    logging::log(logging::EventSeverity::kError, "Timed out waiting for SLAM set geodetic anchor service response.");
    return false;
  }
  const auto response = future.get();
  if (response == nullptr) {
    logging::log(logging::EventSeverity::kError, "Received null response from SLAM set geodetic anchor service.");
    return false;
  }
  if (!response->success) {
    logging::log(logging::EventSeverity::kError, "Failed to set geodetic anchor in SLAM: " + response->message);
    return false;
  }
  return true;
}

bool OrchestratorNode::setFusionAnchor(const slam::GeodeticAnchor& geodeticAnchor) {
  if (!fusionSetAnchorClient_->wait_for_service(waitForServiceTimeout)) {
    logging::log(logging::EventSeverity::kError, "Fusion set geodetic anchor service is unavailable.");
    return false;
  }

  slam_ros2_msgs::srv::SetGeodeticAnchor::Request request;
  request.geodetic_anchor = serialize(geodeticAnchor);

  auto future = fusionSetAnchorClient_->async_send_request(std::make_shared<slam_ros2_msgs::srv::SetGeodeticAnchor::Request>(request));
  if (future.wait_for(waitForResponseTimeout) != std::future_status::ready) {
    logging::log(logging::EventSeverity::kError, "Timed out waiting for fusion set anchor service response.");
    return false;
  }

  const auto response = future.get();
  if (response == nullptr) {
    logging::log(logging::EventSeverity::kError, "Received null response from fusion set anchor service.");
    return false;
  }
  if (!response->success) {
    logging::log(logging::EventSeverity::kError, "Failed to set fusion anchor: " + response->message);
    return false;
  }
  return true;
}

bool OrchestratorNode::resetFusion() {
  if (!fusionResetClient_->wait_for_service(waitForServiceTimeout)) {
    logging::log(logging::EventSeverity::kError, "Fusion reset service is unavailable.");
    return false;
  }

  std_srvs::srv::Trigger::Request request;

  auto future = fusionResetClient_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>(request));
  if (future.wait_for(waitForResponseTimeout) != std::future_status::ready) {
    logging::log(logging::EventSeverity::kError, "Timed out waiting for Fusion reset service response.");
    return false;
  }
  const auto response = future.get();
  if (response == nullptr) {
    logging::log(logging::EventSeverity::kError, "Received null response from Fusion reset service.");
    return false;
  }
  if (!response->success) {
    logging::log(logging::EventSeverity::kError, "Failed to reset Fusion: " + response->message);
    return false;
  }

  return true;
}

bool OrchestratorNode::resetSlam() {
  if (!slamResetClient_->wait_for_service(waitForServiceTimeout)) {
    logging::log(logging::EventSeverity::kError, "SLAM reset service is unavailable.");
    return false;
  }

  std_srvs::srv::Trigger::Request request;

  auto future = slamResetClient_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>(request));
  if (future.wait_for(waitForResponseTimeout) != std::future_status::ready) {
    logging::log(logging::EventSeverity::kError, "Timed out waiting for SLAM reset service response.");
    return false;
  }
  const auto response = future.get();
  if (response == nullptr) {
    logging::log(logging::EventSeverity::kError, "Received null response from SLAM reset service.");
    return false;
  }
  if (!response->success) {
    logging::log(logging::EventSeverity::kError, "Failed to reset SLAM: " + response->message);
    return false;
  }

  return true;
}

void OrchestratorNode::loadMapFromFileServiceCallback(const std::shared_ptr<file_handling_ros2_msgs::srv::LoadFile::Request> request,
                                                      std::shared_ptr<file_handling_ros2_msgs::srv::LoadFile::Response> response) {
  // Switch operation mode to inactive
  if (!switchFusionOperationMode(slam::GenericOperationMode::kInactive)) {
    response->message = "Failed to switch Trajectory Fusion to inactive mode before loading map.";
    response->success = false;
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }
  if (!switchSlamOperationMode(slam::OperationMode::kInactive)) {
    response->message = "Failed to switch SLAM to inactive mode before loading map.";
    response->success = false;
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }

  // Reset nodes
  if (!resetFusion()) {
    response->message = "Failed to reset Trajectory Fusion before loading map.";
    response->success = false;
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }
  if (!resetSlam()) {
    response->message = "Failed to reset SLAM before loading map.";
    response->success = false;
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }

  // Call load map
  if (!slamLoadMapFromFileClient_->wait_for_service(waitForServiceTimeout)) {
    response->message = "Map load service is unavailable.";
    response->success = false;
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }
  auto future = slamLoadMapFromFileClient_->async_send_request(request);
  if (future.wait_for(waitForResponseTimeout) != std::future_status::ready) {
    response->message = "Timed out waiting for map load service response.";
    response->success = false;
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }
  const auto slamResponse = future.get();
  if (slamResponse == nullptr) {
    response->message = "Received null response from map load service.";
    response->success = false;
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }
  if (!slamResponse->success) {
    response->message = "Map load failed: " + slamResponse->file_error.details;
    response->success = false;
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }

  // Fetch geodetic anchor from SLAM and set it as fusion anchor
  // TODO check whether such an anchor exists
  // before loading the map and only switch to external anchoring and set the anchor if the map contains an anchor
  const auto geodeticAnchor = fetchGeodeticAnchorFromSlam();
  if (!geodeticAnchor.has_value()) {
    response->message = "Map loaded, but failed to fetch geodetic anchor from SLAM.";
    response->success = false;
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }
  if (!switchFusionAnchoringMode(slam::FusionAnchoringMode::kExternalAnchor)) {
    response->message = "Failed to switch fusion anchoring mode to external anchor before loading map.";
    response->success = false;
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }
  if (!setFusionAnchor(geodeticAnchor.value())) {
    response->message = "Map loaded, but failed to set fusion anchor.";
    response->success = false;
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }

  response->success = true;
  response->message = "Map loaded and fusion anchor synchronized successfully.";
  logging::log(logging::EventSeverity::kInfo, response->message);
}

void OrchestratorNode::saveMapToFileServiceCallback(const std::shared_ptr<file_handling_ros2_msgs::srv::SaveFile::Request> request,
                                                    std::shared_ptr<file_handling_ros2_msgs::srv::SaveFile::Response> response) {
  // Fetch geodetic anchor from fusion
  const auto geodeticAnchor = fetchGeodeticAnchorFromFusion();
  if (!geodeticAnchor.has_value()) {
    response->success = false;
    response->message = "Failed to fetch geodetic anchor from trajectory fusion before saving map.";
    logging::log(logging::EventSeverity::kWarning, response->message);
    return;
  }

  // Set geodetic anchor in SLAM to ensure it gets saved with the map
  if (!setSlamAnchor(geodeticAnchor.value())) {
    response->success = false;
    response->message = "Failed to set geodetic anchor in SLAM before saving map.";
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }

  // Save the map
  if (!slamSaveMapToFileClient_->wait_for_service(waitForServiceTimeout)) {
    response->message = "Map save service is unavailable.";
    response->success = false;
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }
  auto future = slamSaveMapToFileClient_->async_send_request(request);
  if (future.wait_for(waitForResponseTimeout) != std::future_status::ready) {
    response->message = "Timed out waiting for map save service response.";
    response->success = false;
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }
  const auto slamResponse = future.get();
  if (slamResponse == nullptr) {
    response->message = "Received null response from map save service.";
    response->success = false;
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }
  *response = *slamResponse;

  if (!response->success) {
    response->message = "Map save failed: " + response->file_error.details;
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }
  response->message = "Map saved successfully.";
  logging::log(logging::EventSeverity::kInfo, response->message);
}

void OrchestratorNode::spinWorkflowBuildMapServiceCallback(const std::shared_ptr<slam_ros2_msgs::srv::WorkflowBuildMap::Request> request,
                                                           std::shared_ptr<slam_ros2_msgs::srv::WorkflowBuildMap::Response> response) {
  const auto requestedOperationMode = deserialize(request->operation_mode);
  if (!requestedOperationMode.has_value()) {
    response->success = false;
    response->message = "Build Map workflow failed: invalid SLAM operation mode in request.";
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }
  if (requestedOperationMode.value() != slam::OperationMode::kLocalizationAndMapping) {
    response->success = false;
    response->message = "Build Map workflow failed: allowed SLAM operation modes are [LocalizationAndMapping]";
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }

  // Switch operation modes to inactive
  if (!switchFusionOperationMode(slam::GenericOperationMode::kInactive)) {
    response->success = false;
    response->message = "Build Map workflow failed: could not switch Trajectory Fusion to inactive mode.";
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }
  if (!switchSlamOperationMode(slam::OperationMode::kInactive)) {
    response->success = false;
    response->message = "Build Map workflow failed: could not switch SLAM to inactive mode.";
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }

  // Reset nodes
  if (!resetFusion()) {
    response->success = false;
    response->message = "Build Map workflow failed: could not reset Trajectory Fusion.";
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }
  if (!resetSlam()) {
    response->success = false;
    response->message = "Build Map workflow failed: could not reset SLAM.";
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }

  // Switch fusion anchoring mode to auto
  if (!switchFusionAnchoringMode(slam::FusionAnchoringMode::kAutoAnchor)) {
    response->success = false;
    response->message = "Build Map workflow failed: could not switch Trajectory Fusion anchoring mode to auto.";
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }

  // Switch operation modes to active
  if (!switchSlamOperationMode(requestedOperationMode.value())) {
    response->success = false;
    response->message = "Build Map workflow failed: could not switch SLAM operation mode to requested mode.";
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }
  if (!switchFusionOperationMode(slam::GenericOperationMode::kActive)) {
    response->success = false;
    response->message = "Build Map workflow failed: could not switch Trajectory Fusion operation mode to active.";
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }

  response->success = true;
  response->message = "Build Map workflow started successfully!";
  logging::log(logging::EventSeverity::kInfo, response->message);
}

void OrchestratorNode::spinWorkflowRelocalizeServiceCallback(
    const std::shared_ptr<slam_ros2_msgs::srv::WorkflowRelocalize::Request> request,
    std::shared_ptr<slam_ros2_msgs::srv::WorkflowRelocalize::Response> response) {
  const auto requestedOperationMode = deserialize(request->operation_mode);
  if (!requestedOperationMode.has_value()) {
    response->success = false;
    response->message = "Relocalize workflow failed: invalid SLAM operation mode in request.";
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }
  if (requestedOperationMode.value() != slam::OperationMode::kLocalization &&
      requestedOperationMode.value() != slam::OperationMode::kLocalizationAndMapping) {
    response->success = false;
    response->message =
        "Relocalize workflow failed: allowed post-relocalization SLAM operation modes are [Localization, LocalizationAndMapping].";
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }

  if (!switchSlamOperationMode(slam::OperationMode::kInactive)) {
    response->success = false;
    response->message = "Relocalize workflow failed: could not switch SLAM to inactive mode.";
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }
  if (!switchFusionOperationMode(slam::GenericOperationMode::kActive)) {
    response->success = false;
    response->message = "Relocalize workflow failed: could not switch Trajectory Fusion to active mode.";
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }

  if (!slamWorkflowRelocalizeClient_->wait_for_service(waitForServiceTimeout)) {
    response->success = false;
    response->message = "Relocalize workflow failed: /slam/relocalize is unavailable.";
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }

  auto future = slamWorkflowRelocalizeClient_->async_send_request(request);
  if (future.wait_for(waitForResponseTimeout) != std::future_status::ready) {
    response->success = false;
    response->message = "Relocalize workflow failed: timed out waiting for /slam/relocalize.";
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }

  const auto slamResponse = future.get();
  if (slamResponse == nullptr) {
    response->success = false;
    response->message = "Relocalize workflow failed: null response from /slam/relocalize.";
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }

  response->success = slamResponse->success;
  response->message = slamResponse->message;
  if (!response->success) {
    logging::log(logging::EventSeverity::kError, "Relocalize workflow failed: " + response->message);
    return;
  }

  if (!switchSlamOperationMode(requestedOperationMode.value())) {
    response->success = false;
    response->message = "Relocalize workflow failed: relocalization succeeded but could not switch SLAM operation mode to requested mode.";
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }

  logging::log(logging::EventSeverity::kInfo, "Relocalize workflow completed successfully.");
}

}  // namespace spatial_atlas::slam::ros2
