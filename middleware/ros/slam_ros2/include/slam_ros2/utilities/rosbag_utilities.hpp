#pragma once

#include <string>
#include <utility>
#include <vector>

#include <rclcpp/time.hpp>
#include <rosbag2_cpp/readers/sequential_reader.hpp>

namespace spatial_atlas::slam::ros2 {

std::pair<rclcpp::Time, rclcpp::Time> extractBagTimeRange(const std::string& bagPath, const std::vector<std::string>& topics);

bool validateTopicsInRosbag(const std::string& bagPath, const std::vector<std::string>& topics);

}  // namespace spatial_atlas::slam::ros2
