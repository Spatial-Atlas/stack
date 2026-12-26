#include "wayfinder_api/MapClient.hpp"

#include <stdexcept>
#include <string>

#include <logging/EventSink.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp/future_return_code.hpp>

#include "wayfinder_api/ServiceRegistry.hpp"

namespace spatial_atlas::wayfinder_api {

MapClient::MapClient(const std::shared_ptr<rclcpp::Node>& node) : node_(node) {
  if (node_ == nullptr) {
    throw std::invalid_argument("MapClient requires a non-null ROS2 node.");
  }

  const auto loadServiceName = findOrchestratorService(OrchestratorServices::load_map_from_file);
  const auto saveServiceName = findOrchestratorService(OrchestratorServices::save_map_to_file);
  const auto publishServiceName = findSlamService(SlamServices::publish_map);
  if (!loadServiceName.has_value() || !saveServiceName.has_value() || !publishServiceName.has_value()) {
    throw std::runtime_error("MapClient requires map IO and publish services to be registered.");
  }

  loadMapFromFileClient_ = node_->create_client<file_handling_ros2_msgs::srv::LoadFile>(loadServiceName.value());
  saveMapToFileClient_ = node_->create_client<file_handling_ros2_msgs::srv::SaveFile>(saveServiceName.value());
  publishMapClient_ = node_->create_client<std_srvs::srv::Trigger>(publishServiceName.value());
}

bool MapClient::loadMapFromFile(const std::string& filePath, const TimeoutDuration waitForServiceTimeout,
                                const TimeoutDuration waitForResponseTimeout) {
  if (!loadMapFromFileClient_->wait_for_service(waitForServiceTimeout)) {
    logging::log(logging::EventSeverity::kError, "Map load service is unavailable.");
    return false;
  }

  auto request = std::make_shared<file_handling_ros2_msgs::srv::LoadFile::Request>();
  request->file_path = filePath;

  auto future = loadMapFromFileClient_->async_send_request(request);
  if (rclcpp::spin_until_future_complete(node_, future, waitForResponseTimeout) != rclcpp::FutureReturnCode::SUCCESS) {
    logging::log(logging::EventSeverity::kError, "Timed out waiting for map load service response.");
    return false;
  }

  const auto response = future.get();
  if (response == nullptr) {
    logging::log(logging::EventSeverity::kError, "Received null response from map load service.");
    return false;
  }

  if (!response->success) {
    logging::log(logging::EventSeverity::kError, "Map load failed: " + response->file_error.details);
    return false;
  }

  return true;
}

bool MapClient::saveMapToFile(const std::string& filePath, const TimeoutDuration waitForServiceTimeout,
                              const TimeoutDuration waitForResponseTimeout) {
  if (!saveMapToFileClient_->wait_for_service(waitForServiceTimeout)) {
    logging::log(logging::EventSeverity::kError, "Map save service is unavailable.");
    return false;
  }

  auto request = std::make_shared<file_handling_ros2_msgs::srv::SaveFile::Request>();
  request->file_path = filePath;

  auto future = saveMapToFileClient_->async_send_request(request);
  if (rclcpp::spin_until_future_complete(node_, future, waitForResponseTimeout) != rclcpp::FutureReturnCode::SUCCESS) {
    logging::log(logging::EventSeverity::kError, "Timed out waiting for map save service response.");
    return false;
  }

  const auto response = future.get();
  if (response == nullptr) {
    logging::log(logging::EventSeverity::kError, "Received null response from map save service.");
    return false;
  }

  if (!response->success) {
    logging::log(logging::EventSeverity::kError, "Map save failed: " + response->file_error.details);
    return false;
  }

  return true;
}

bool MapClient::publishMap(const TimeoutDuration waitForServiceTimeout, const TimeoutDuration waitForResponseTimeout) {
  if (!publishMapClient_->wait_for_service(waitForServiceTimeout)) {
    logging::log(logging::EventSeverity::kError, "Map publish service is unavailable.");
    return false;
  }

  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
  auto future = publishMapClient_->async_send_request(request);
  if (rclcpp::spin_until_future_complete(node_, future, waitForResponseTimeout) != rclcpp::FutureReturnCode::SUCCESS) {
    logging::log(logging::EventSeverity::kError, "Timed out waiting for map publish service response.");
    return false;
  }

  const auto response = future.get();
  if (response == nullptr || !response->success) {
    logging::log(logging::EventSeverity::kError,
                 response == nullptr ? "Received null response from map publish service." : "Map publish failed: " + response->message);
    return false;
  }

  return true;
}

}  // namespace spatial_atlas::wayfinder_api
