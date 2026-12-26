

#include <cstdlib>
#include <logging/EventSink.hpp>
#include <rclcpp/rclcpp.hpp>

#include "slam_ros2/SequentialReplayer.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<spatial_atlas::slam::ros2::SequentialReplayer>("sequential_replayer");

  if (!node->readParameters()) {
    spatial_atlas::logging::log(spatial_atlas::logging::EventSeverity::kError, "Failed to read parameters for offline SLAM node");
    return EXIT_FAILURE;
  }

  if (!node->run()) {
    spatial_atlas::logging::log(spatial_atlas::logging::EventSeverity::kError, "Failed to run offline SLAM node");
    return EXIT_FAILURE;
  }

  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
