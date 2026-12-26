#include <cstdlib>
#include <iostream>
#include <memory>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <slam/enumerations/OperationMode.hpp>

#include "wayfinder_api/WayfinderClient.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("wayfinder_client_workflow_relocalize_in_prior_map_with_gnss");

  node->declare_parameter<std::string>("desired_operation_mode", "Localization");

  const auto operationModeString = node->get_parameter("desired_operation_mode").as_string();

  const auto operationMode = spatial_atlas::slam::parseOperationModeFromString(operationModeString);
  if (!operationMode.has_value()) {
    std::cerr << "Unsupported operation_mode value: '" << operationModeString << "'" << std::endl;
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  spatial_atlas::wayfinder_api::WayfinderClient wayfinderClient(node);
  const bool relocalizationSuccess = wayfinderClient.workflow_.spinWorkflowRelocalize(
      spatial_atlas::wayfinder_api::RelocalizationOptions{spatial_atlas::wayfinder_api::GnssInitialGuess{}, operationMode.value()});
  if (!relocalizationSuccess) {
    std::cerr << "Relocalize workflow failed." << std::endl;
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  std::cout << "Relocalize workflow request succeeded." << std::endl;
  
  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
