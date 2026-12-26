#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "slam_ros2/utilities/SensorConfiguration.hpp"

namespace spatial_atlas::slam::ros2 {

class SensorConfigurationTest : public ::testing::Test {
 protected:
  static constexpr char kSensorsParameterKey[] = "sensors";

  static void SetUpTestSuite() {
    int argc = 0;
    rclcpp::init(argc, nullptr);
  }

  static void TearDownTestSuite() {
    rclcpp::shutdown();
  }

  static std::shared_ptr<rclcpp::Node> makeNode(const std::string& name, const std::vector<rclcpp::Parameter>& parameterOverrides) {
    rclcpp::NodeOptions options;
    options.parameter_overrides(parameterOverrides);
    return std::make_shared<rclcpp::Node>(name, options);
  }
};

TEST_F(SensorConfigurationTest, LoadSensorsConfigurationSucceedsForRequiredLidarAndImu) {
  constexpr double kLidarFrequency = 10.0;
  constexpr double kImuFrequency = 200.0;
  constexpr double kImuGravityMagnitude = 9.81;
  const std::string kLidarTopic = "/lidar/points";
  const std::string kLidarType = "sensor_msgs/msg/PointCloud2";
  const std::string kImuTopic = "/imu/data";
  const std::string kImuType = "sensor_msgs/msg/Imu";
  const std::string kImuGravityDirection = "up";
  const std::string kImuFrameConvention = "flu";

  auto node =
      makeNode("sensor_configuration_load_success_test", {
                                                             rclcpp::Parameter("sensors.lidar.transport.topic", kLidarTopic),
                                                             rclcpp::Parameter("sensors.lidar.transport.msg_type", kLidarType),
                                                             rclcpp::Parameter("sensors.lidar.frequency", kLidarFrequency),
                                                             rclcpp::Parameter("sensors.lidar.point_timestamp_type", "seconds"),
                                                             rclcpp::Parameter("sensors.lidar.cummulative_timestamp_type", "start_spin"),
                                                             rclcpp::Parameter("sensors.imu.transport.topic", kImuTopic),
                                                             rclcpp::Parameter("sensors.imu.transport.msg_type", kImuType),
                                                             rclcpp::Parameter("sensors.imu.frequency", kImuFrequency),
                                                             rclcpp::Parameter("sensors.imu.gravity_magnitude", kImuGravityMagnitude),
                                                             rclcpp::Parameter("sensors.imu.gravity_direction", kImuGravityDirection),
                                                             rclcpp::Parameter("sensors.imu.frame_convention", kImuFrameConvention),
                                                         });

  const SensorMask requiredSensorsMask = SensorMask::kLidar | SensorMask::kImu;
  const auto sensorsConfiguration = loadSensorsConfiguration(*node, kSensorsParameterKey, requiredSensorsMask);

  ASSERT_TRUE(sensorsConfiguration.has_value());
  EXPECT_FALSE(sensorsConfiguration->gnss_.has_value());
  ASSERT_TRUE(sensorsConfiguration->lidar_.has_value());
  ASSERT_TRUE(sensorsConfiguration->imu_.has_value());

  const auto* lidarTransport = tryGetRos2TransportConfig(sensorsConfiguration->lidar_->transport_);
  const auto* imuTransport = tryGetRos2TransportConfig(sensorsConfiguration->imu_->transport_);
  ASSERT_NE(lidarTransport, nullptr);
  ASSERT_NE(imuTransport, nullptr);

  EXPECT_EQ(lidarTransport->topic_, kLidarTopic);
  EXPECT_EQ(lidarTransport->type_, kLidarType);
  EXPECT_DOUBLE_EQ(sensorsConfiguration->lidar_->frequency_, kLidarFrequency);
  EXPECT_EQ(sensorsConfiguration->lidar_->pointTimestampType_, LidarSensorConfiguration::PointTimestampType::kRelativeSeconds);
  EXPECT_EQ(sensorsConfiguration->lidar_->cummulativeTimestampType_, LidarSensorConfiguration::CumulativeTimestampType::kStartScan);
  EXPECT_EQ(sensorsConfiguration->lidar_->deskewAnchor_, LidarSensorConfiguration::DeskewAnchor::kEndScan);

  EXPECT_EQ(imuTransport->topic_, kImuTopic);
  EXPECT_EQ(imuTransport->type_, kImuType);
  EXPECT_DOUBLE_EQ(sensorsConfiguration->imu_->frequency_, kImuFrequency);
  EXPECT_DOUBLE_EQ(sensorsConfiguration->imu_->gravityMagnitude_, kImuGravityMagnitude);
  EXPECT_EQ(sensorsConfiguration->imu_->gravityDirection_, ImuSensorConfiguration::GravityDirection::kUp);
  EXPECT_EQ(sensorsConfiguration->imu_->frameConvention_, ImuSensorConfiguration::FrameConvention::kFlu);
}

TEST_F(SensorConfigurationTest, LoadSensorsConfigurationParsesFrdImuFrameConvention) {
  auto node = makeNode("sensor_configuration_imu_frd_frame_convention_test",
                       {
                           rclcpp::Parameter("sensors.imu.transport.topic", "/imu/data"),
                           rclcpp::Parameter("sensors.imu.transport.msg_type", "sensor_msgs/msg/Imu"),
                           rclcpp::Parameter("sensors.imu.frequency", 100.0),
                           rclcpp::Parameter("sensors.imu.gravity_magnitude", 9.80665),
                           rclcpp::Parameter("sensors.imu.gravity_direction", "up"),
                           rclcpp::Parameter("sensors.imu.frame_convention", "frd"),
                       });

  const auto sensorsConfiguration = loadSensorsConfiguration(*node, kSensorsParameterKey, SensorMask::kImu);

  ASSERT_TRUE(sensorsConfiguration.has_value());
  ASSERT_TRUE(sensorsConfiguration->imu_.has_value());
  EXPECT_EQ(sensorsConfiguration->imu_->frameConvention_, ImuSensorConfiguration::FrameConvention::kFrd);
}

TEST_F(SensorConfigurationTest, LoadSensorsConfigurationRejectsInvalidImuFrameConvention) {
  auto node = makeNode("sensor_configuration_invalid_imu_frame_convention_test",
                       {
                           rclcpp::Parameter("sensors.imu.transport.topic", "/imu/data"),
                           rclcpp::Parameter("sensors.imu.transport.msg_type", "sensor_msgs/msg/Imu"),
                           rclcpp::Parameter("sensors.imu.frequency", 100.0),
                           rclcpp::Parameter("sensors.imu.gravity_magnitude", 9.80665),
                           rclcpp::Parameter("sensors.imu.gravity_direction", "up"),
                           rclcpp::Parameter("sensors.imu.frame_convention", "ned"),
                       });

  const auto sensorsConfiguration = loadSensorsConfiguration(*node, kSensorsParameterKey, SensorMask::kImu);

  EXPECT_FALSE(sensorsConfiguration.has_value());
}

TEST_F(SensorConfigurationTest, LoadSensorsConfigurationReturnsNulloptWhenRequiredImuFrequencyMissing) {
  auto node = makeNode("sensor_configuration_missing_required_parameter_test",
                       {
                           rclcpp::Parameter("sensors.lidar.transport.topic", "/lidar/points"),
                           rclcpp::Parameter("sensors.lidar.transport.msg_type", "sensor_msgs/msg/PointCloud2"),
                           rclcpp::Parameter("sensors.lidar.frequency", 10.0),
                           rclcpp::Parameter("sensors.lidar.point_timestamp_type", "seconds"),
                           rclcpp::Parameter("sensors.lidar.cummulative_timestamp_type", "start_spin"),
                           rclcpp::Parameter("sensors.imu.transport.topic", "/imu/data"),
                           rclcpp::Parameter("sensors.imu.transport.msg_type", "sensor_msgs/msg/Imu"),
                           rclcpp::Parameter("sensors.imu.gravity_magnitude", 9.80665),
                           rclcpp::Parameter("sensors.imu.gravity_direction", "up"),
                           rclcpp::Parameter("sensors.imu.frame_convention", "flu"),
                       });

  const SensorMask requiredSensorsMask = SensorMask::kLidar | SensorMask::kImu;
  const auto sensorsConfiguration = loadSensorsConfiguration(*node, kSensorsParameterKey, requiredSensorsMask);

  EXPECT_FALSE(sensorsConfiguration.has_value());
}

TEST_F(SensorConfigurationTest, LoadSensorsConfigurationReturnsNulloptWhenLidarDeskewAnchorIsInvalid) {
  auto node = makeNode("sensor_configuration_invalid_lidar_deskew_anchor_test",
                       {
                           rclcpp::Parameter("sensors.lidar.transport.topic", "/lidar/points"),
                           rclcpp::Parameter("sensors.lidar.transport.msg_type", "sensor_msgs/msg/PointCloud2"),
                           rclcpp::Parameter("sensors.lidar.frequency", 10.0),
                           rclcpp::Parameter("sensors.lidar.point_timestamp_type", "seconds"),
                           rclcpp::Parameter("sensors.lidar.cummulative_timestamp_type", "start_spin"),
                           rclcpp::Parameter("sensors.lidar.deskew_anchor", "invalid"),
                           rclcpp::Parameter("sensors.imu.transport.topic", "/imu/data"),
                           rclcpp::Parameter("sensors.imu.transport.msg_type", "sensor_msgs/msg/Imu"),
                           rclcpp::Parameter("sensors.imu.frequency", 100.0),
                           rclcpp::Parameter("sensors.imu.gravity_magnitude", 9.80665),
                           rclcpp::Parameter("sensors.imu.gravity_direction", "up"),
                           rclcpp::Parameter("sensors.imu.frame_convention", "flu"),
                       });

  const auto sensorsConfiguration = loadSensorsConfiguration(*node, kSensorsParameterKey, SensorMask::kLidar | SensorMask::kImu);

  EXPECT_FALSE(sensorsConfiguration.has_value());
}

TEST_F(SensorConfigurationTest, LoadSensorsConfigurationSucceedsForRequiredSingleGnss) {
  constexpr double kGnssFrequency = 5.0;
  const std::string kGnssTopic = "/gnss1/fix";
  const std::string kGnssType = "gps_msgs/msg/GPSFix";

  auto node = makeNode("sensor_configuration_gnss_single_test", {
                                                                    rclcpp::Parameter("sensors.gnss.mode", "single"),
                                                                    rclcpp::Parameter("sensors.gnss.frequency", kGnssFrequency),
                                                                    rclcpp::Parameter("sensors.gnss.transport.msg_type", kGnssType),
                                                                    rclcpp::Parameter("sensors.gnss.transport.topic", kGnssTopic),
                                                                });

  const auto sensorsConfiguration = loadSensorsConfiguration(*node, kSensorsParameterKey, SensorMask::kGnss);

  ASSERT_TRUE(sensorsConfiguration.has_value());
  ASSERT_TRUE(sensorsConfiguration->gnss_.has_value());
  EXPECT_EQ(sensorsConfiguration->gnss_->mode_, GnssMode::kSingle);
  EXPECT_FALSE(sensorsConfiguration->gnss_->dualBaselineAxis_.has_value());
  EXPECT_DOUBLE_EQ(sensorsConfiguration->gnss_->frequency_, kGnssFrequency);

  const auto* gnss1Transport = tryFindGnssRos2TransportConfig(*sensorsConfiguration->gnss_, "gnss1");
  ASSERT_NE(gnss1Transport, nullptr);
  EXPECT_EQ(gnss1Transport->topic_, kGnssTopic);
  EXPECT_EQ(gnss1Transport->type_, kGnssType);
  EXPECT_EQ(tryFindGnssRos2TransportConfig(*sensorsConfiguration->gnss_, "gnss2"), nullptr);
}

TEST_F(SensorConfigurationTest, LoadSensorsConfigurationReturnsNulloptWhenGnssModeIsMissing) {
  auto node = makeNode("sensor_configuration_missing_gnss_mode_test",
                       {
                           rclcpp::Parameter("sensors.gnss.frequency", 5.0),
                           rclcpp::Parameter("sensors.gnss.transport.msg_type", "sensor_msgs/msg/NavSatFix"),
                           rclcpp::Parameter("sensors.gnss.transport.topic", "/gnss1/fix"),
                       });

  const auto sensorsConfiguration = loadSensorsConfiguration(*node, kSensorsParameterKey, SensorMask::kGnss);

  EXPECT_FALSE(sensorsConfiguration.has_value());
}

TEST_F(SensorConfigurationTest, LoadSensorsConfigurationReturnsNulloptInDualModeWhenDualBaselineAxisIsMissing) {
  auto node = makeNode("sensor_configuration_missing_dual_baseline_axis_test",
                       {
                           rclcpp::Parameter("sensors.gnss.mode", "dual"),
                           rclcpp::Parameter("sensors.gnss.frequency", 5.0),
                           rclcpp::Parameter("sensors.gnss.transport.msg_type", "sensor_msgs/msg/NavSatFix"),
                           rclcpp::Parameter("sensors.gnss.transport.gnss1_topic", "/gnss1/fix"),
                           rclcpp::Parameter("sensors.gnss.transport.gnss2_topic", "/gnss2/fix"),
                       });

  const auto sensorsConfiguration = loadSensorsConfiguration(*node, kSensorsParameterKey, SensorMask::kGnss);

  EXPECT_FALSE(sensorsConfiguration.has_value());
}

TEST_F(SensorConfigurationTest, LoadSensorsConfigurationSucceedsForDualGnss) {
  constexpr double kGnssFrequency = 5.0;
  const std::string kGnss1Topic = "/gnss1/fix";
  const std::string kGnss2Topic = "/gnss2/fix";
  const std::string kGnssType = "sensor_msgs/msg/NavSatFix";

  auto node = makeNode("sensor_configuration_dual_gnss_test", {
                                                                  rclcpp::Parameter("sensors.gnss.mode", "dual"),
                                                                  rclcpp::Parameter("sensors.gnss.dual_baseline_axis", "forward"),
                                                                  rclcpp::Parameter("sensors.gnss.frequency", kGnssFrequency),
                                                                  rclcpp::Parameter("sensors.gnss.transport.msg_type", kGnssType),
                                                                  rclcpp::Parameter("sensors.gnss.transport.gnss1_topic", kGnss1Topic),
                                                                  rclcpp::Parameter("sensors.gnss.transport.gnss2_topic", kGnss2Topic),
                                                              });

  const auto sensorsConfiguration = loadSensorsConfiguration(*node, kSensorsParameterKey, SensorMask::kGnss);

  ASSERT_TRUE(sensorsConfiguration.has_value());
  ASSERT_TRUE(sensorsConfiguration->gnss_.has_value());
  EXPECT_EQ(sensorsConfiguration->gnss_->mode_, GnssMode::kDual);
  ASSERT_TRUE(sensorsConfiguration->gnss_->dualBaselineAxis_.has_value());
  EXPECT_EQ(sensorsConfiguration->gnss_->dualBaselineAxis_.value(), GnssDualBaselineAxis::kForward);
  EXPECT_DOUBLE_EQ(sensorsConfiguration->gnss_->frequency_, kGnssFrequency);

  const auto* gnss1Transport = tryFindGnssRos2TransportConfig(*sensorsConfiguration->gnss_, "gnss1");
  const auto* gnss2Transport = tryFindGnssRos2TransportConfig(*sensorsConfiguration->gnss_, "gnss2");
  ASSERT_NE(gnss1Transport, nullptr);
  ASSERT_NE(gnss2Transport, nullptr);
  EXPECT_EQ(gnss1Transport->topic_, kGnss1Topic);
  EXPECT_EQ(gnss2Transport->topic_, kGnss2Topic);
  EXPECT_EQ(gnss1Transport->type_, kGnssType);
  EXPECT_EQ(gnss2Transport->type_, kGnssType);
}

TEST_F(SensorConfigurationTest, ExtractTopicNamesReturnsConfiguredTopicsInLidarImuGnssOrder) {
  const std::string kLidarTopic = "/lidar/points";
  const std::string kImuTopic = "/imu/data";
  const std::string kGnss1Topic = "/gnss1/fix";
  const std::string kGnss2Topic = "/gnss2/fix";

  SensorsConfiguration sensors;

  LidarSensorConfiguration lidarConfiguration;
  lidarConfiguration.transport_ = std::make_unique<Ros2TransportConfig>();
  auto* lidarTransport = dynamic_cast<Ros2TransportConfig*>(lidarConfiguration.transport_.get());
  ASSERT_NE(lidarTransport, nullptr);
  lidarTransport->topic_ = kLidarTopic;
  lidarTransport->type_ = "sensor_msgs/msg/PointCloud2";
  sensors.lidar_ = std::move(lidarConfiguration);

  ImuSensorConfiguration imuConfiguration;
  imuConfiguration.transport_ = std::make_unique<Ros2TransportConfig>();
  auto* imuTransport = dynamic_cast<Ros2TransportConfig*>(imuConfiguration.transport_.get());
  ASSERT_NE(imuTransport, nullptr);
  imuTransport->topic_ = kImuTopic;
  imuTransport->type_ = "sensor_msgs/msg/Imu";
  sensors.imu_ = std::move(imuConfiguration);

  GnssSensorConfiguration gnssConfiguration;
  gnssConfiguration.transport_.insert_or_assign("gnss1", std::make_unique<Ros2TransportConfig>());
  gnssConfiguration.transport_.insert_or_assign("gnss2", std::make_unique<Ros2TransportConfig>());
  auto* gnss1Transport = dynamic_cast<Ros2TransportConfig*>(gnssConfiguration.transport_.at("gnss1").get());
  auto* gnss2Transport = dynamic_cast<Ros2TransportConfig*>(gnssConfiguration.transport_.at("gnss2").get());
  ASSERT_NE(gnss1Transport, nullptr);
  ASSERT_NE(gnss2Transport, nullptr);
  gnss1Transport->topic_ = kGnss1Topic;
  gnss1Transport->type_ = "gps_msgs/msg/GPSFix";
  gnss2Transport->topic_ = kGnss2Topic;
  gnss2Transport->type_ = "gps_msgs/msg/GPSFix";
  sensors.gnss_ = std::move(gnssConfiguration);

  const TopicVector topicNames = extractTopicNames(sensors);
  const TopicVector expectedTopicNames{kLidarTopic, kImuTopic, kGnss1Topic, kGnss2Topic};

  EXPECT_EQ(topicNames, expectedTopicNames);
}

}  // namespace spatial_atlas::slam::ros2
