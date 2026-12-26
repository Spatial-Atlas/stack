#include "wayfinder_api/WorkflowClient.hpp"

#include <stdexcept>

#include <logging/EventSink.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp/future_return_code.hpp>
#include <slam/enumerations/InitialGuessMethod.hpp>

#include "slam_ros2/utilities/serialization.hpp"
#include "wayfinder_api/ServiceRegistry.hpp"

namespace spatial_atlas::wayfinder_api {

WorkflowClient::WorkflowClient(const std::shared_ptr<rclcpp::Node>& node) : node_(node) {
  if (node_ == nullptr) {
    throw std::invalid_argument("WorkflowClient requires a non-null ROS2 node.");
  }

  const auto buildMapServiceName = findOrchestratorService(OrchestratorServices::workflow_build_map);
  if (!buildMapServiceName.has_value()) {
    throw std::runtime_error("WorkflowClient requires the orchestrator BuildMap workflow service to be registered.");
  }
  spinWorkflowBuildMapClient_ = node_->create_client<slam_ros2_msgs::srv::WorkflowBuildMap>(buildMapServiceName.value());

  const auto relocalizeServiceName = findOrchestratorService(OrchestratorServices::workflow_relocalize_in_prior_map);
  if (!relocalizeServiceName.has_value()) {
    throw std::runtime_error("WorkflowClient requires the orchestrator Relocalize workflow service to be registered.");
  }
  spinWorkflowRelocalizeClient_ = node_->create_client<slam_ros2_msgs::srv::WorkflowRelocalize>(relocalizeServiceName.value());
}

bool WorkflowClient::spinWorkflowBuildMap(const slam::OperationMode operationMode, const TimeoutDuration waitForServiceTimeout,
                                          const TimeoutDuration waitForResponseTimeout) {
  if (operationMode < spatial_atlas::slam::OperationMode::kLocalizationAndMapping) {
    std::cerr << "Invalid 'operation_mode': '" << spatial_atlas::slam::convertToString(operationMode)
              << "'. Allowed values: LocalizationAndMapping, LocalizationMappingAndLoopClosure." << std::endl;
    rclcpp::shutdown();
    return false;
  }

  if (!spinWorkflowBuildMapClient_->wait_for_service(waitForServiceTimeout)) {
    logging::log(logging::EventSeverity::kError, "BuildMap workflow service is unavailable.");
    return false;
  }

  auto request = std::make_shared<slam_ros2_msgs::srv::WorkflowBuildMap::Request>();
  request->operation_mode = spatial_atlas::slam::ros2::serialize(operationMode);

  auto future = spinWorkflowBuildMapClient_->async_send_request(request);
  if (rclcpp::spin_until_future_complete(node_, future, waitForResponseTimeout) != rclcpp::FutureReturnCode::SUCCESS) {
    logging::log(logging::EventSeverity::kError, "Timed out waiting for BuildMap workflow response.");
    return false;
  }

  const auto response = future.get();
  if (response == nullptr) {
    logging::log(logging::EventSeverity::kError, "Received null response from BuildMap workflow service.");
    return false;
  }

  if (!response->success) {
    logging::log(logging::EventSeverity::kError, "BuildMap workflow failed: " + response->message);
    return false;
  }

  return true;
}

bool WorkflowClient::spinWorkflowRelocalize(const RelocalizationOptions& options, const TimeoutDuration waitForServiceTimeout,
                                            const TimeoutDuration waitForResponseTimeout) {
  auto request = std::make_shared<slam_ros2_msgs::srv::WorkflowRelocalize::Request>();
  request->operation_mode = spatial_atlas::slam::ros2::serialize(options.operationMode_);

  if (const auto* manualInitialGuess = std::get_if<ManualInitialGuess>(&options.initialGuess_)) {
    request->initial_guess_method = spatial_atlas::slam::ros2::serialize(slam::InitialGuessMethod::kManualPose);
    request->manual_initial_guess =
        spatial_atlas::slam::ros2::convertToGeometryMsgsPoseStamped(manualInitialGuess->T_map_robot_, node_->now());
  } else if (std::holds_alternative<GnssInitialGuess>(options.initialGuess_)) {
    request->initial_guess_method = spatial_atlas::slam::ros2::serialize(slam::InitialGuessMethod::kGnss);
  } else {
    logging::log(logging::EventSeverity::kError, "Invalid relocalization initial guess.");
    return false;
  }

  if (!spinWorkflowRelocalizeClient_->wait_for_service(waitForServiceTimeout)) {
    logging::log(logging::EventSeverity::kError, "Relocalize workflow service is unavailable.");
    return false;
  }

  auto future = spinWorkflowRelocalizeClient_->async_send_request(request);
  if (rclcpp::spin_until_future_complete(node_, future, waitForResponseTimeout) != rclcpp::FutureReturnCode::SUCCESS) {
    logging::log(logging::EventSeverity::kError, "Timed out waiting for Relocalize workflow response.");
    return false;
  }

  const auto response = future.get();
  if (response == nullptr) {
    logging::log(logging::EventSeverity::kError, "Received null response from Relocalize workflow service.");
    return false;
  }
  if (!response->success) {
    logging::log(logging::EventSeverity::kError, "Relocalize workflow failed: " + response->message);
    return false;
  }

  return true;
}

}  // namespace spatial_atlas::wayfinder_api
