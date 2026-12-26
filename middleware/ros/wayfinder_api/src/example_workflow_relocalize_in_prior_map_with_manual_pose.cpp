#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <slam/data_structures/typedefs.hpp>
#include <slam/enumerations/OperationMode.hpp>

#include "wayfinder_api/WayfinderClient.hpp"

constexpr std::size_t kPositionSize{3};
constexpr std::size_t kOrientationXyzwSize{4};

bool validateManualInitialGuessParameterSizes(const std::vector<double>& position, const std::vector<double>& orientationXyzw) {
  if (position.size() != kPositionSize) {
    std::cerr << "Expected manual_initial_guess.position to contain exactly " << kPositionSize << " values, but got "
              << position.size() << "." << std::endl;
    return false;
  }
  if (orientationXyzw.size() != kOrientationXyzwSize) {
    std::cerr << "Expected manual_initial_guess.orientation_xyzw to contain exactly " << kOrientationXyzwSize
              << " values, but got " << orientationXyzw.size() << "." << std::endl;
    return false;
  }

  return true;
}

int main(int argc, char** argv) {
  const std::string kMapFrameId{"map"};
  const std::string kBaseFrameId{"base"};

  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("wayfinder_client_workflow_relocalize_in_prior_map_with_manual_pose");

  node->declare_parameter<std::string>("desired_operation_mode", "Localization");
  node->declare_parameter<std::vector<double>>("manual_initial_guess.position", {0.0, 0.0, 0.0});
  node->declare_parameter<std::vector<double>>("manual_initial_guess.orientation_xyzw", {0.0, 0.0, 0.0, 1.0});

  const auto operationModeString = node->get_parameter("desired_operation_mode").as_string();
  const auto operationMode = spatial_atlas::slam::parseOperationModeFromString(operationModeString);
  if (!operationMode.has_value()) {
    std::cerr << "Unsupported operation_mode value: '" << operationModeString << "'" << std::endl;
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  const auto position = node->get_parameter("manual_initial_guess.position").as_double_array();
  const auto orientationXyzw = node->get_parameter("manual_initial_guess.orientation_xyzw").as_double_array();
  if (!validateManualInitialGuessParameterSizes(position, orientationXyzw)) {
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  const spatial_atlas::slam::Vector3 translation{static_cast<spatial_atlas::slam::FloatingPointType>(position[0]),
                                                 static_cast<spatial_atlas::slam::FloatingPointType>(position[1]),
                                                 static_cast<spatial_atlas::slam::FloatingPointType>(position[2])};
  const spatial_atlas::slam::Quaternion rotation{static_cast<spatial_atlas::slam::FloatingPointType>(orientationXyzw[3]),
                                                 static_cast<spatial_atlas::slam::FloatingPointType>(orientationXyzw[0]),
                                                 static_cast<spatial_atlas::slam::FloatingPointType>(orientationXyzw[1]),
                                                 static_cast<spatial_atlas::slam::FloatingPointType>(orientationXyzw[2])};

  const spatial_atlas::slam::TransformSe3 initialGuess_T_map_robot{kMapFrameId, kBaseFrameId, translation, rotation};
  const spatial_atlas::wayfinder_api::RelocalizationOptions options{
      spatial_atlas::wayfinder_api::ManualInitialGuess{.T_map_robot_ = initialGuess_T_map_robot}, operationMode.value()};

  spatial_atlas::wayfinder_api::WayfinderClient wayfinderClient(node);
  if (!wayfinderClient.workflow_.spinWorkflowRelocalize(options)) {
    std::cerr << "Relocalize workflow failed." << std::endl;
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  std::cout << "Relocalize workflow request succeeded." << std::endl;

  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
