#include "slam_ros2/utilities/SensorConfiguration.hpp"

#include <cmath>

#include <logging/EventSink.hpp>

namespace spatial_atlas::slam::ros2 {
namespace detail {

constexpr char kPointCloud2Type[] = "sensor_msgs/msg/PointCloud2";
constexpr char kImuType[] = "sensor_msgs/msg/Imu";
constexpr char kGnssTopicNavSatFixType[] = "sensor_msgs/msg/NavSatFix";
constexpr char kGnssTopicGpsFixType[] = "gps_msgs/msg/GPSFix";
constexpr char kGnssModeSingle[] = "single";
constexpr char kGnssModeDual[] = "dual";
constexpr char kDualBaselineAxisForward[] = "forward";
constexpr char kDualBaselineAxisLateral[] = "lateral";
constexpr char kLidarPointTimestampSeconds[] = "seconds";
constexpr char kLidarPointTimestampMilliseconds[] = "milliseconds";
constexpr char kLidarPointTimestampMicroseconds[] = "microseconds";
constexpr char kLidarCummulativeTimestampStartSpin[] = "start_spin";
constexpr char kLidarCummulativeTimestampMiddleSpin[] = "middle_spin";
constexpr char kLidarCummulativeTimestampEndSpin[] = "end_spin";
constexpr char kLidarDeskewAnchorStart[] = "start";
constexpr char kLidarDeskewAnchorEnd[] = "end";

template <typename T>
std::optional<T> declareAndReadRequiredParameter(rclcpp::Node& node, const std::string& key) {
  try {
    if (!node.has_parameter(key)) {
      node.declare_parameter<T>(key);
    }
  } catch (const rclcpp::exceptions::ParameterUninitializedException&) {
    logging::log(logging::EventSeverity::kWarning, "Required parameter '" + key + "' is missing.");
    return std::nullopt;
  } catch (const std::exception& e) {
    logging::log(logging::EventSeverity::kWarning, "Failed to declare parameter '" + key + "': " + std::string(e.what()));
    return std::nullopt;
  }

  T value;
  if (!node.get_parameter(key, value)) {
    logging::log(logging::EventSeverity::kWarning, "Failed to read required parameter '" + key + "'.");
    return std::nullopt;
  }

  return value;
}

std::optional<std::string> declareAndReadRequiredStringParameter(rclcpp::Node& node, const std::string& key) {
  auto value = declareAndReadRequiredParameter<std::string>(node, key);
  if (!value.has_value()) {
    return std::nullopt;
  }
  if (value->empty()) {
    logging::log(logging::EventSeverity::kWarning, "Required parameter '" + key + "' is empty.");
    return std::nullopt;
  }
  return value;
}

std::optional<double> declareAndReadRequiredPositiveDoubleParameter(rclcpp::Node& node, const std::string& key) {
  auto value = declareAndReadRequiredParameter<double>(node, key);
  if (!value.has_value()) {
    return std::nullopt;
  }
  if (!std::isfinite(*value) || *value <= 0.0) {
    logging::log(logging::EventSeverity::kWarning, "Required parameter '" + key + "' must be finite and > 0.");
    return std::nullopt;
  }
  return value;
}

std::optional<GnssMode> parseGnssMode(const std::string& mode) {
  if (mode == kGnssModeSingle) {
    return GnssMode::kSingle;
  }
  if (mode == kGnssModeDual) {
    return GnssMode::kDual;
  }
  return std::nullopt;
}

std::optional<GnssDualBaselineAxis> parseDualBaselineAxis(const std::string& baselineAxis) {
  if (baselineAxis == kDualBaselineAxisForward) {
    return GnssDualBaselineAxis::kForward;
  }
  if (baselineAxis == kDualBaselineAxisLateral) {
    return GnssDualBaselineAxis::kLateral;
  }
  return std::nullopt;
}

std::optional<LidarSensorConfiguration::PointTimestampType> parseLidarPointTimestampType(const std::string& value) {
  if (value == kLidarPointTimestampSeconds) {
    return LidarSensorConfiguration::PointTimestampType::kRelativeSeconds;
  }
  if (value == kLidarPointTimestampMilliseconds) {
    return LidarSensorConfiguration::PointTimestampType::kRelativeMilliseconds;
  }
  if (value == kLidarPointTimestampMicroseconds) {
    return LidarSensorConfiguration::PointTimestampType::kRelativeMicroseconds;
  }
  return std::nullopt;
}

std::optional<LidarSensorConfiguration::CumulativeTimestampType> parseLidarCummulativeTimestampType(const std::string& value) {
  if (value == kLidarCummulativeTimestampStartSpin) {
    return LidarSensorConfiguration::CumulativeTimestampType::kStartScan;
  }
  if (value == kLidarCummulativeTimestampMiddleSpin) {
    return LidarSensorConfiguration::CumulativeTimestampType::kMiddleScan;
  }
  if (value == kLidarCummulativeTimestampEndSpin) {
    return LidarSensorConfiguration::CumulativeTimestampType::kEndScan;
  }
  return std::nullopt;
}

std::optional<LidarSensorConfiguration::DeskewAnchor> parseLidarDeskewAnchor(const std::string& value) {
  if (value == kLidarDeskewAnchorStart) {
    return LidarSensorConfiguration::DeskewAnchor::kStartScan;
  }
  if (value == kLidarDeskewAnchorEnd) {
    return LidarSensorConfiguration::DeskewAnchor::kEndScan;
  }
  return std::nullopt;
}

std::unique_ptr<slam::sensors::TransportConfigInterface> makeRos2Transport(const std::string& topic, const std::string& type) {
  auto transport = std::make_unique<Ros2TransportConfig>();
  transport->topic_ = topic;
  transport->type_ = type;
  return transport;
}

std::optional<LidarSensorConfiguration> loadLidarConfiguration(rclcpp::Node& node, const std::string& parameterKey) {
  LidarSensorConfiguration configuration;

  const auto topic = declareAndReadRequiredStringParameter(node, parameterKey + ".lidar.transport.topic");
  const auto type = declareAndReadRequiredStringParameter(node, parameterKey + ".lidar.transport.msg_type");
  const auto frequency = declareAndReadRequiredPositiveDoubleParameter(node, parameterKey + ".lidar.frequency");
  const auto pointTimestampType = declareAndReadRequiredStringParameter(node, parameterKey + ".lidar.point_timestamp_type");
  const auto cummulativeTimestampType = declareAndReadRequiredStringParameter(node, parameterKey + ".lidar.cummulative_timestamp_type");
  const std::string deskewAnchorKey = parameterKey + ".lidar.deskew_anchor";
  if (!node.has_parameter(deskewAnchorKey)) {
    node.declare_parameter<std::string>(deskewAnchorKey, kLidarDeskewAnchorEnd);
  }
  const std::string deskewAnchor = node.get_parameter(deskewAnchorKey).as_string();

  if (!topic.has_value() || !type.has_value() || !frequency.has_value() || !pointTimestampType.has_value() ||
      !cummulativeTimestampType.has_value()) {
    return std::nullopt;
  }

  if (!isPointCloud2TopicType(*type)) {
    logging::log(logging::EventSeverity::kWarning,
                 "Unsupported lidar type '" + *type + "'. Expected '" + std::string(kPointCloud2Type) + "'.");
    return std::nullopt;
  }

  const auto parsedPointTimestampType = parseLidarPointTimestampType(*pointTimestampType);
  if (!parsedPointTimestampType.has_value()) {
    logging::log(logging::EventSeverity::kWarning, "Invalid parameter '" + parameterKey + ".lidar.point_timestamp_type': '" +
                                                       *pointTimestampType +
                                                       "'. Supported values are 'seconds', 'milliseconds', 'microseconds'.");
    return std::nullopt;
  }
  const auto parsedCummulativeTimestampType = parseLidarCummulativeTimestampType(*cummulativeTimestampType);
  if (!parsedCummulativeTimestampType.has_value()) {
    logging::log(logging::EventSeverity::kWarning, "Invalid parameter '" + parameterKey + ".lidar.cummulative_timestamp_type': '" +
                                                       *cummulativeTimestampType +
                                                       "'. Supported values are 'start_spin', 'middle_spin', 'end_spin'.");
    return std::nullopt;
  }
  const auto parsedDeskewAnchor = parseLidarDeskewAnchor(deskewAnchor);
  if (!parsedDeskewAnchor.has_value()) {
    logging::log(logging::EventSeverity::kWarning,
                 "Invalid parameter '" + deskewAnchorKey + "': '" + deskewAnchor + "'. Supported values are 'start' and 'end'.");
    return std::nullopt;
  }

  configuration.frequency_ = *frequency;
  configuration.pointTimestampType_ = parsedPointTimestampType.value();
  configuration.cummulativeTimestampType_ = parsedCummulativeTimestampType.value();
  configuration.deskewAnchor_ = parsedDeskewAnchor.value();
  configuration.transport_ = makeRos2Transport(*topic, *type);

  return configuration;
}

std::optional<ImuSensorConfiguration> loadImuConfiguration(rclcpp::Node& node, const std::string& parameterKey) {
  ImuSensorConfiguration configuration;

  const auto topic = declareAndReadRequiredStringParameter(node, parameterKey + ".imu.transport.topic");
  const auto type = declareAndReadRequiredStringParameter(node, parameterKey + ".imu.transport.msg_type");
  const auto frequency = declareAndReadRequiredPositiveDoubleParameter(node, parameterKey + ".imu.frequency");
  const auto gravityMagnitude = declareAndReadRequiredPositiveDoubleParameter(node, parameterKey + ".imu.gravity_magnitude");
  const auto gravityDirection = declareAndReadRequiredStringParameter(node, parameterKey + ".imu.gravity_direction");
  const auto frameConvention = declareAndReadRequiredStringParameter(node, parameterKey + ".imu.frame_convention");

  if (!topic.has_value() || !type.has_value() || !frequency.has_value() || !gravityMagnitude.has_value() || !gravityDirection.has_value() ||
      !frameConvention.has_value()) {
    return std::nullopt;
  }

  if (!isImuTopicType(*type)) {
    logging::log(logging::EventSeverity::kWarning, "Unsupported IMU type '" + *type + "'. Expected '" + std::string(kImuType) + "'.");
    return std::nullopt;
  }
  const auto parsedGravityDirection = slam::sensors::parseGravityDirectionFromString(*gravityDirection);
  if (!parsedGravityDirection.has_value()) {
    const std::string gravityDirectionKey = parameterKey + ".imu.gravity_direction";
    logging::log(logging::EventSeverity::kWarning,
                 "Invalid parameter '" + gravityDirectionKey + "': '" + *gravityDirection + "'. Supported values are 'up' and 'down'.");
    return std::nullopt;
  }
  const auto parsedFrameConvention = slam::sensors::parseFrameConventionFromString(*frameConvention);
  if (!parsedFrameConvention.has_value()) {
    const std::string frameConventionKey = parameterKey + ".imu.frame_convention";
    logging::log(logging::EventSeverity::kWarning,
                 "Invalid parameter '" + frameConventionKey + "': '" + *frameConvention + "'. Supported values are 'flu' and 'frd'.");
    return std::nullopt;
  }

  configuration.frequency_ = *frequency;
  configuration.gravityMagnitude_ = *gravityMagnitude;
  configuration.gravityDirection_ = parsedGravityDirection.value();
  configuration.frameConvention_ = parsedFrameConvention.value();
  configuration.transport_ = makeRos2Transport(*topic, *type);

  return configuration;
}

std::optional<GnssSensorConfiguration> loadGnssConfiguration(rclcpp::Node& node, const std::string& parameterKey) {
  GnssSensorConfiguration configuration;

  const std::string modeKey = parameterKey + ".gnss.mode";
  const auto modeString = declareAndReadRequiredStringParameter(node, modeKey);
  if (!modeString.has_value()) {
    return std::nullopt;
  }

  const auto mode = parseGnssMode(*modeString);
  if (!mode.has_value()) {
    logging::log(logging::EventSeverity::kWarning,
                 "Invalid parameter '" + modeKey + "': '" + *modeString + "'. Supported values are 'single' and 'dual'.");
    return std::nullopt;
  }
  configuration.mode_ = *mode;

  if (configuration.mode_ == GnssMode::kDual) {
    const std::string axisKey = parameterKey + ".gnss.dual_baseline_axis";
    const auto axisString = declareAndReadRequiredStringParameter(node, axisKey);
    if (!axisString.has_value()) {
      logging::log(logging::EventSeverity::kWarning, "Required parameter '" + axisKey + "' is missing for dual GNSS mode.");
      return std::nullopt;
    }
    const auto axis = parseDualBaselineAxis(*axisString);
    if (!axis.has_value()) {
      logging::log(logging::EventSeverity::kWarning,
                   "Invalid parameter '" + axisKey + "': '" + *axisString + "'. Supported values are 'forward' and 'lateral'.");
      return std::nullopt;
    }
    configuration.dualBaselineAxis_ = *axis;
  }

  const auto frequency = declareAndReadRequiredPositiveDoubleParameter(node, parameterKey + ".gnss.frequency");
  const auto msgType = declareAndReadRequiredStringParameter(node, parameterKey + ".gnss.transport.msg_type");
  if (!frequency.has_value() || !msgType.has_value()) {
    return std::nullopt;
  }

  if (!isNavSatFixTopicType(*msgType) && !isGpsFixTopicType(*msgType)) {
    logging::log(logging::EventSeverity::kWarning, "Unsupported GNSS type '" + *msgType + "'. Expected '" +
                                                       std::string(kGnssTopicNavSatFixType) + "' or '" + std::string(kGnssTopicGpsFixType) +
                                                       "'.");
    return std::nullopt;
  }

  configuration.frequency_ = *frequency;

  if (configuration.mode_ == GnssMode::kSingle) {
    const auto gnss1Topic = declareAndReadRequiredStringParameter(node, parameterKey + ".gnss.transport.topic");
    if (!gnss1Topic.has_value()) {
      return std::nullopt;
    }
    configuration.transport_.insert_or_assign("gnss1", makeRos2Transport(*gnss1Topic, *msgType));
    return configuration;
  }

  const auto gnss1Topic = declareAndReadRequiredStringParameter(node, parameterKey + ".gnss.transport.gnss1_topic");
  const auto gnss2Topic = declareAndReadRequiredStringParameter(node, parameterKey + ".gnss.transport.gnss2_topic");
  if (!gnss1Topic.has_value() || !gnss2Topic.has_value()) {
    return std::nullopt;
  }

  configuration.transport_.insert_or_assign("gnss1", makeRos2Transport(*gnss1Topic, *msgType));
  configuration.transport_.insert_or_assign("gnss2", makeRos2Transport(*gnss2Topic, *msgType));

  return configuration;
}

}  // namespace detail

Ros2TransportConfig* tryGetRos2TransportConfig(const std::unique_ptr<slam::sensors::TransportConfigInterface>& transport) {
  if (!transport) {
    return nullptr;
  }
  return dynamic_cast<Ros2TransportConfig*>(transport.get());
}

Ros2TransportConfig* tryFindGnssRos2TransportConfig(const slam::sensors::GnssConfig& gnssConfiguration, const std::string& key) {
  const auto it = gnssConfiguration.transport_.find(key);
  if (it == gnssConfiguration.transport_.end()) {
    return nullptr;
  }
  return tryGetRos2TransportConfig(it->second);
}

std::optional<SensorsConfiguration> loadSensorsConfiguration(rclcpp::Node& node, const std::string& parameterKey,
                                                             const SensorMask requiredSensorsMask) {
  SensorsConfiguration sensorsConfiguration;

  if (hasRequiredSensor(requiredSensorsMask, SensorMask::kLidar)) {
    auto lidarConfiguration = detail::loadLidarConfiguration(node, parameterKey);
    if (!lidarConfiguration.has_value()) {
      logging::log(logging::EventSeverity::kWarning, "Failed to load required lidar configuration from '" + parameterKey + ".lidar'.");
      return std::nullopt;
    }
    sensorsConfiguration.lidar_ = std::move(*lidarConfiguration);
  }

  if (hasRequiredSensor(requiredSensorsMask, SensorMask::kImu)) {
    auto imuConfiguration = detail::loadImuConfiguration(node, parameterKey);
    if (!imuConfiguration.has_value()) {
      logging::log(logging::EventSeverity::kWarning, "Failed to load required IMU configuration from '" + parameterKey + ".imu'.");
      return std::nullopt;
    }
    sensorsConfiguration.imu_ = std::move(*imuConfiguration);
  }

  if (hasRequiredSensor(requiredSensorsMask, SensorMask::kGnss)) {
    auto gnssConfiguration = detail::loadGnssConfiguration(node, parameterKey);
    if (!gnssConfiguration.has_value()) {
      logging::log(logging::EventSeverity::kWarning, "Failed to load required GNSS configuration from '" + parameterKey + ".gnss'.");
      return std::nullopt;
    }
    sensorsConfiguration.gnss_ = std::move(*gnssConfiguration);
  }

  return sensorsConfiguration;
}

TopicVector extractTopicNames(const SensorsConfiguration& sensors) {
  TopicVector topicNames;
  if (sensors.lidar_.has_value()) {
    const auto* transport = tryGetRos2TransportConfig(sensors.lidar_->transport_);
    if (transport != nullptr && !transport->topic_.empty()) {
      topicNames.push_back(transport->topic_);
    }
  }
  if (sensors.imu_.has_value()) {
    const auto* transport = tryGetRos2TransportConfig(sensors.imu_->transport_);
    if (transport != nullptr && !transport->topic_.empty()) {
      topicNames.push_back(transport->topic_);
    }
  }
  if (sensors.gnss_.has_value()) {
    const auto* gnss1Transport = tryFindGnssRos2TransportConfig(*sensors.gnss_, "gnss1");
    if (gnss1Transport != nullptr && !gnss1Transport->topic_.empty()) {
      topicNames.push_back(gnss1Transport->topic_);
    }
    const auto* gnss2Transport = tryFindGnssRos2TransportConfig(*sensors.gnss_, "gnss2");
    if (gnss2Transport != nullptr && !gnss2Transport->topic_.empty()) {
      topicNames.push_back(gnss2Transport->topic_);
    }
  }
  return topicNames;
}

bool isPointCloud2TopicType(const std::string& topicType) {
  return topicType == detail::kPointCloud2Type;
}

bool isImuTopicType(const std::string& topicType) {
  return topicType == detail::kImuType;
}

bool isNavSatFixTopicType(const std::string& topicType) {
  return topicType == detail::kGnssTopicNavSatFixType;
}

bool isGpsFixTopicType(const std::string& topicType) {
  return topicType == detail::kGnssTopicGpsFixType;
}

}  // namespace spatial_atlas::slam::ros2
