#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <slam/sensors/SensorConfig.hpp>

namespace spatial_atlas::slam::ros2 {

using TopicVector = std::vector<std::string>;

struct Ros2TransportConfig final : public slam::sensors::TransportConfigInterface {
  std::string topic_;
  std::string type_;
};

using SensorMask = slam::sensors::SensorMask;
using GnssMode = slam::sensors::GnssConfig::Mode;
using GnssDualBaselineAxis = slam::sensors::GnssConfig::DualBaselineAxis;
using slam::sensors::hasRequiredSensor;
using LidarSensorConfiguration = slam::sensors::LidarConfig;
using ImuSensorConfiguration = slam::sensors::ImuConfig;
using GnssSensorConfiguration = slam::sensors::GnssConfig;
using SensorsConfiguration = slam::sensors::SensorSuiteConfig;

Ros2TransportConfig* tryGetRos2TransportConfig(const std::unique_ptr<slam::sensors::TransportConfigInterface>& transport);
Ros2TransportConfig* tryFindGnssRos2TransportConfig(const slam::sensors::GnssConfig& gnssConfiguration, const std::string& key);

std::optional<SensorsConfiguration> loadSensorsConfiguration(rclcpp::Node& node, const std::string& parameterKey,
                                                             SensorMask requiredSensorsMask);

TopicVector extractTopicNames(const SensorsConfiguration& sensors);

bool isPointCloud2TopicType(const std::string& topicType);
bool isImuTopicType(const std::string& topicType);
bool isNavSatFixTopicType(const std::string& topicType);
bool isGpsFixTopicType(const std::string& topicType);

}  // namespace spatial_atlas::slam::ros2
