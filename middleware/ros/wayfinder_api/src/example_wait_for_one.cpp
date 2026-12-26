#include <cstdlib>
#include <iostream>

#include <chrono>
#include <rclcpp/rclcpp.hpp>

#include "wayfinder_api/WayfinderClient.hpp"

int main(int argc, char** argv) {
  // Initialize ROS and create the external node consumed by the API.
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("wayfinder_client_wait_for_one");

  // Instantiate the API client.
  spatial_atlas::wayfinder_api::WayfinderClient wayfinderClient(node);

  // Wait for one T_enu_robot message with a timeout of 2 seconds.
  const auto T_enu_robot = wayfinderClient.trajectory_.waitForOne_T_enu_robot(std::chrono::seconds(2));
  if (!T_enu_robot.has_value()) {
    std::cerr << "Failed to receive one T_enu_robot message within timeout." << std::endl;
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }
  std::cout << T_enu_robot.value() << std::endl;

  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
