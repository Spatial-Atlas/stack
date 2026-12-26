#include <cstdlib>
#include <iostream>

#include <chrono>
#include <rclcpp/rclcpp.hpp>

#include "wayfinder_api/WayfinderClient.hpp"

void handle_T_utm_robot(const spatial_atlas::sensors::GnssPoseUtm& T_utm_robot) {
  std::cout << T_utm_robot << std::endl;
}

int main(int argc, char** argv) {
  // Initialize ROS and create the external node consumed by the API.
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("wayfinder_client_wait_for_geodesy_then_subscribe");

  // Instantiate the API client.
  spatial_atlas::wayfinder_api::WayfinderClient wayfinderClient(node);

  // Wait for geodesy metadata to be available before subscribing to T_utm_robot.
  const auto geodeticFrameMetadata = wayfinderClient.trajectory_.waitForOne_geodesy_metadata(std::chrono::seconds(3));
  if (!geodeticFrameMetadata.has_value()) {
    std::cerr << "Failed to receive geodesy metadata within timeout." << std::endl;
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }
  std::cout << "Received geodesy metadata: " << geodeticFrameMetadata.value() << std::endl;
  std::cout << "Starting T_utm_robot subscription..." << std::endl;

  if (!wayfinderClient.trajectory_.subscribe_T_utm_robot(&handle_T_utm_robot)) {
    std::cerr << "Failed to subscribe to T_utm_robot." << std::endl;
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  rclcpp::spin(node);

  wayfinderClient.trajectory_.unsubscribe_T_utm_robot();
  
  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
