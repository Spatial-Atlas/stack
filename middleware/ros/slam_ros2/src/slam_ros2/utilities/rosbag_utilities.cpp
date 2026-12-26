
#include "slam_ros2/utilities/rosbag_utilities.hpp"

#include <set>

#include <logging/EventSink.hpp>
#include <rclcpp/time.hpp>

#include <rosbag2_cpp/readers/sequential_reader.hpp>

namespace spatial_atlas::slam::ros2 {

std::pair<rclcpp::Time, rclcpp::Time> extractBagTimeRange(const std::string& bag_path, const std::vector<std::string>& /*topics*/) {
  rosbag2_cpp::readers::SequentialReader reader;
  try {
    rosbag2_storage::StorageOptions storageOptions;
    storageOptions.uri = bag_path;
    storageOptions.storage_id = "mcap";
    rosbag2_cpp::ConverterOptions converter_options;
    converter_options.input_serialization_format = "";
    converter_options.output_serialization_format = "";
    reader.open(storageOptions, converter_options);
  } catch (...) {
    logging::log(logging::EventSeverity::kWarning, "Cannot open bag: " + bag_path);
    return {rclcpp::Time(0), rclcpp::Time(0)};
  }

  // Use metadata for efficient extraction
  try {
    const auto metadata = reader.get_metadata();
    auto startTimeInNanoseconds = std::chrono::duration_cast<std::chrono::nanoseconds>(metadata.starting_time.time_since_epoch()).count();
    auto endTimeInNanoseconds =
        std::chrono::duration_cast<std::chrono::nanoseconds>((metadata.starting_time + metadata.duration).time_since_epoch()).count();
    rclcpp::Time start(startTimeInNanoseconds, RCL_SYSTEM_TIME);
    rclcpp::Time end(endTimeInNanoseconds, RCL_SYSTEM_TIME);
    return std::make_pair(start, end);
  } catch (...) {
    logging::log(logging::EventSeverity::kWarning, "Failed to extract bag metadata: " + bag_path);
    return {rclcpp::Time(0), rclcpp::Time(0)};
  }
}

bool validateTopicsInRosbag(const std::string& bag_path, const std::vector<std::string>& topics) {
  rosbag2_cpp::readers::SequentialReader reader;
  try {
    rosbag2_storage::StorageOptions storageOptions;
    storageOptions.uri = bag_path;
    storageOptions.storage_id = "mcap";
    rosbag2_cpp::ConverterOptions converterOptions;
    converterOptions.input_serialization_format = "";
    converterOptions.output_serialization_format = "";
    reader.open(storageOptions, converterOptions);
  } catch (...) {
    logging::log(logging::EventSeverity::kWarning, "Cannot open bag: " + bag_path);
    return false;
  }

  // Use metadata to get topics efficiently
  try {
    const auto metadata = reader.get_metadata();
    std::set<std::string> found_topics;
    for (const auto& topic_info : metadata.topics_with_message_count) {
      found_topics.insert(topic_info.topic_metadata.name);
    }
    for (const auto& t : topics) {
      if (!found_topics.count(t)) {
        return false;
      }
    }
    return true;
  } catch (...) {
    logging::log(logging::EventSeverity::kWarning, "Failed to extract bag metadata: " + bag_path);
    return false;
  }
}

}  // namespace spatial_atlas::slam::ros2
