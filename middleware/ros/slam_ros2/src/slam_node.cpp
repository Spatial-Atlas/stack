

#include <cstdlib>
#include <logging/EventSink.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>

#include "slam_ros2/SlamNode.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<spatial_atlas::slam::ros2::SlamNode>("slam_node");
  if (!node->readParameters()) {
    spatial_atlas::logging::log(spatial_atlas::logging::EventSeverity::kError, "Failed to read parameters. Shutting down.");
    return EXIT_FAILURE;
  }

  node->initPublishers();
  node->initSubscribers();
  node->initServices();

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4U);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
