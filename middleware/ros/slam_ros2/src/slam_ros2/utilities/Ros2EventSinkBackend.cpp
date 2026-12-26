#include "slam_ros2/utilities/Ros2EventSinkBackend.hpp"

#include <algorithm>
#include <utility>

#include <rcutils/logging.h>

#include "slam_ros2/utilities/serialization.hpp"

namespace spatial_atlas::slam::ros2 {

Ros2EventSinkBackend::Ros2EventSinkBackend(rclcpp::Node& node, std::vector<std::string> identifiers) : logger_(node.get_logger()) {
  rclcpp::QoS qos(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_sensor_data));
  qos.keep_last(1);
  qos.best_effort();
  qos.transient_local();
  for (const auto& identifier : identifiers) {
    latencyPublishers_.emplace(identifier, node.create_publisher<logging_ros2_msgs::msg::LatencyAggregate>(
                                               buildTopicIdForEvent(node.get_name(), identifier), qos));
  }
}

void Ros2EventSinkBackend::publish(const std::string& identifier, const std::vector<logging::LatencyMeasurement>& events) {
  if (identifier.empty()) {
    logging::log(logging::EventSeverity::kError, "Latency measurements could not be published. Identifier is empty.");
    return;
  }
  auto publisher = findPublisher(identifier);
  if (!publisher) {
    logging::log(logging::EventSeverity::kError,
                 "No latency publisher configured for identifier '" + identifier + "'. Add it to event_sink.identifiers.");
    return;
  }
  publisher->publish(serialize(identifier, events));
}

void Ros2EventSinkBackend::log(const logging::ConsoleLogEvent& event) {
  switch (event.severity_) {
    case logging::EventSeverity::kDebug:
      RCLCPP_DEBUG(logger_, "%s", event.message_.c_str());
      break;
    case logging::EventSeverity::kInfo:
      RCLCPP_INFO(logger_, "%s", event.message_.c_str());
      break;
    case logging::EventSeverity::kWarning:
      RCLCPP_WARN(logger_, "%s", event.message_.c_str());
      break;
    case logging::EventSeverity::kError:
      RCLCPP_ERROR(logger_, "%s", event.message_.c_str());
      break;
    case logging::EventSeverity::kFatal:
      RCLCPP_FATAL(logger_, "%s", event.message_.c_str());
      break;
  }
}

std::string Ros2EventSinkBackend::buildTopicIdForEvent(const std::string& nodeName, const std::string& identifier) const {
  return nodeName + "/latency/" + identifier;
}

Ros2EventSinkBackend::LatencyPublisher Ros2EventSinkBackend::findPublisher(const std::string& identifier) const {
  const auto it = latencyPublishers_.find(identifier);
  if (it == latencyPublishers_.end()) {
    return nullptr;
  }
  return it->second;
}

bool configureEventSink(rclcpp::Node& node) {
  std::vector<std::string> identifiers{"active_estimation", "active_estimation"};
  logging::EventSink::instance().setBackendForContext(node.get_name(),
                                                      std::make_unique<Ros2EventSinkBackend>(node, std::move(identifiers)));
  return true;
}

}  // namespace spatial_atlas::slam::ros2
