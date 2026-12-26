#include <cstdlib>
#include <iostream>

#include <rclcpp/rclcpp.hpp>

#include "wayfinder_api/WayfinderClient.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("wayfinder_client_save_map_to_file");

  node->declare_parameter<std::string>("file_path", "");

  const auto filePath = node->get_parameter("file_path").as_string();

  if (filePath.empty()) {
    std::cerr << "Parameter 'file_path' cannot be empty." << std::endl;
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  spatial_atlas::wayfinder_api::WayfinderClient wayfinderClient(node);
  const bool saveSuccess = wayfinderClient.map_.saveMapToFile(filePath);
  if (!saveSuccess) {
    std::cerr << "Failed to save map to file: " << filePath << std::endl;
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  std::cout << "Map saved successfully to: " << filePath << std::endl;

  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
