#pragma once

#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <logging/EventSink.hpp>

#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>

#include <logging_ros2_msgs/msg/latency_aggregate.hpp>

namespace spatial_atlas::slam::ros2 {

class Ros2EventSinkBackend final : public logging::IEventSinkBackend {
 public:
  explicit Ros2EventSinkBackend(rclcpp::Node& node, std::vector<std::string> identifiers);

  void publish(const std::string& identifier, const std::vector<logging::LatencyMeasurement>& events) override;

  void log(const logging::ConsoleLogEvent& event) override;

 private:
  using LatencyPublisher = rclcpp::Publisher<logging_ros2_msgs::msg::LatencyAggregate>::SharedPtr;

  std::string buildTopicIdForEvent(const std::string& nodeName, const std::string& identifier) const;

  LatencyPublisher findPublisher(const std::string& identifier) const;

  rclcpp::Logger logger_;
  std::unordered_map<std::string, LatencyPublisher> latencyPublishers_;
};

bool configureEventSink(rclcpp::Node& node);

}  // namespace spatial_atlas::slam::ros2
