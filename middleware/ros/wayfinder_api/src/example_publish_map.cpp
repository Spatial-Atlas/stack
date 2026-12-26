#include <cstdlib>
#include <iostream>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "wayfinder_api/WayfinderClient.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("wayfinder_client_publish_map");

  spatial_atlas::wayfinder_api::WayfinderClient wayfinderClient(node);
  const bool publishSuccess = wayfinderClient.map_.publishMap();
  if (!publishSuccess) {
    std::cerr << "Failed to publish map." << std::endl;
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  std::cout << "Map published successfully." << std::endl;

  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
