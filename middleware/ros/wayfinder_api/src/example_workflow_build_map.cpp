#include <cstdlib>
#include <iostream>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <slam/enumerations/OperationMode.hpp>

#include "wayfinder_api/WayfinderClient.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("wayfinder_client_workflow_build_map");

  node->declare_parameter<std::string>("operation_mode", "LocalizationAndMapping");

  const auto operationModeString = node->get_parameter("operation_mode").as_string();

  const auto operationMode = spatial_atlas::slam::parseOperationModeFromString(operationModeString);
  if (!operationMode.has_value()) {
    std::cerr << "Unsupported operation_mode value: '" << operationModeString << "'" << std::endl;
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  spatial_atlas::wayfinder_api::WayfinderClient wayfinderClient(node);
  const bool workflowStarted = wayfinderClient.workflow_.spinWorkflowBuildMap(operationMode.value());

  if (!workflowStarted) {
    std::cerr << "Failed to start Build Map workflow." << std::endl;
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  std::cout << "Build Map workflow started successfully." << std::endl;

  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
