#include <cstdlib>

#include <logging/EventSink.hpp>
#include <rclcpp/rclcpp.hpp>

#include "slam_ros2/OrchestratorNode.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<spatial_atlas::slam::ros2::OrchestratorNode>("orchestrator_node");
  if (!node->readParameters()) {
    spatial_atlas::logging::log(spatial_atlas::logging::EventSeverity::kError, "Failed to read parameters for OrchestratorNode.");
    return EXIT_FAILURE;
  }

  node->initTransport();

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2U);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
