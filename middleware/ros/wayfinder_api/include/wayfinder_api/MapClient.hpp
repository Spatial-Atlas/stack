#pragma once

#include <chrono>
#include <memory>
#include <string>

#include <rclcpp/client.hpp>
#include <rclcpp/node.hpp>

#include <file_handling_ros2_msgs/srv/load_file.hpp>
#include <file_handling_ros2_msgs/srv/save_file.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "wayfinder_api/constants.hpp"
#include "wayfinder_api/typedefs.hpp"

namespace spatial_atlas::wayfinder_api {

struct MapClient {
  explicit MapClient(const std::shared_ptr<rclcpp::Node>& node);

  // TODO return detailed error descriptors.
  bool loadMapFromFile(const std::string& filePath, TimeoutDuration waitForServiceTimeout = kDefaultWaitForServiceTimeout,
                       TimeoutDuration waitForResponseTimeout = kDefaultWaitForResponseTimeout);
  bool saveMapToFile(const std::string& filePath, TimeoutDuration waitForServiceTimeout = kDefaultWaitForServiceTimeout,
                     TimeoutDuration waitForResponseTimeout = kDefaultWaitForResponseTimeout);
  bool publishMap(TimeoutDuration waitForServiceTimeout = kDefaultWaitForServiceTimeout,
                  TimeoutDuration waitForResponseTimeout = kDefaultWaitForResponseTimeout);

 private:
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Client<file_handling_ros2_msgs::srv::LoadFile>::SharedPtr loadMapFromFileClient_;
  rclcpp::Client<file_handling_ros2_msgs::srv::SaveFile>::SharedPtr saveMapToFileClient_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr publishMapClient_;
};

}  // namespace spatial_atlas::wayfinder_api
