#include "wayfinder_api/WayfinderClient.hpp"

#include <stdexcept>

namespace spatial_atlas::wayfinder_api {

WayfinderClient::WayfinderClient(const std::shared_ptr<rclcpp::Node>& node) : trajectory_(node), map_(node), workflow_(node), node_(node) {
  if (node_ == nullptr) {
    throw std::invalid_argument("WayfinderClient requires a non-null ROS2 node.");
  }
}

}  // namespace spatial_atlas::wayfinder_api
