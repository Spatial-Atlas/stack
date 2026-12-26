#include <cstdlib>
#include <iostream>

#include <chrono>
#include <rclcpp/rclcpp.hpp>

#include "wayfinder_api/WayfinderClient.hpp"

// Callback invoked for each incoming T_map_robot message.
void handle_T_map_robot(const spatial_atlas::wayfinder_api::TransformSe3& T_map_robot) {
  std::cout << T_map_robot << std::endl;
}

int main(int argc, char** argv) {
  // Initialize ROS and create the external node consumed by the API.
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("wayfinder_client");

  // Instantiate the API client.
  spatial_atlas::wayfinder_api::WayfinderClient wayfinderClient(node);

  // Subscribe continuously to SLAM T_map_robot updates.
  if (!wayfinderClient.trajectory_.subscribe_T_map_robot(&handle_T_map_robot)) {
    std::cerr << "Failed to subscribe to T_map_robot." << std::endl;
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  // Spin so callbacks can be processed.
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  // Sleep for 3 seconds while processing incoming messages, then unsubscribe and shutdown.
  const auto timeout = rclcpp::Duration::from_seconds(3.0);
  const auto endTime = node->get_clock()->now() + timeout;
  while (rclcpp::ok() && node->get_clock()->now() < endTime) {
    executor.spin_some();
    node->get_clock()->sleep_for(std::chrono::milliseconds(50));
  }
  if (!wayfinderClient.trajectory_.unsubscribe_T_map_robot()) {
    std::cerr << "Failed to unsubscribe from T_map_robot." << std::endl;
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  rclcpp::shutdown();

  return EXIT_SUCCESS;
}
