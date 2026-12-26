#include <cstdlib>

#include <logging/EventSink.hpp>
#include <rclcpp/rclcpp.hpp>

#include "slam_ros2/DenseMappingNode.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<spatial_atlas::slam::ros2::DenseMappingNode>("dense_mapper");
  if (!node->readParameters()) {
    spatial_atlas::logging::log(spatial_atlas::logging::EventSeverity::kError, "Failed to read parameters for DenseMappingNode.");
    return EXIT_FAILURE;
  }

  node->initTransport();

  rclcpp::spin(node);
  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
