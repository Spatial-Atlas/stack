#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <slam/kinematics/CoordinateFramesManager.hpp>

#include "slam_ros2/TrajectoryFusionNode.hpp"

namespace spatial_atlas::slam::ros2 {

class GlobalInertialLocalizerNodeTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    int argc = 0;
    rclcpp::init(argc, nullptr);
  }

  static void TearDownTestSuite() {
    rclcpp::shutdown();
  }

  void SetUp() override {
    slam::CoordinateFramesManager::instance().clear();
  }

  void TearDown() override {
    slam::CoordinateFramesManager::instance().clear();
  }

  static std::vector<rclcpp::Parameter> baseOverrides() {
    return {
        rclcpp::Parameter("coordinate_frames.provider_backend", "tf2"),
        rclcpp::Parameter("coordinate_frames.robot.imu", "imu"),
        rclcpp::Parameter("coordinate_frames.robot.lidar", "lidar"),
        rclcpp::Parameter("coordinate_frames.robot.base", "base"),
        rclcpp::Parameter("coordinate_frames.robot.gnss1", "gnss1"),
        rclcpp::Parameter("coordinate_frames.robot.estimation", "base"),
        rclcpp::Parameter("coordinate_frames.inertial.odometry", "odom"),
        rclcpp::Parameter("coordinate_frames.inertial.map", "map"),
        rclcpp::Parameter("coordinate_frames.inertial.enu", "enu"),
        rclcpp::Parameter("coordinate_frames.inertial.utm", "utm"),
        rclcpp::Parameter("sensors.imu.transport.topic", "/imu"),
        rclcpp::Parameter("sensors.imu.transport.msg_type", "sensor_msgs/msg/Imu"),
        rclcpp::Parameter("sensors.imu.frequency", 100.0),
        rclcpp::Parameter("sensors.gnss.frequency", 5.0),
        rclcpp::Parameter("sensors.gnss.transport.msg_type", "gps_msgs/msg/GPSFix"),
        rclcpp::Parameter("sensors.gnss.transport.topic", "/gnss1/fix"),
    };
  }

  static std::shared_ptr<TrajectoryFusionNode> makeNode(const std::string& name, const std::vector<rclcpp::Parameter>& overrides) {
    rclcpp::NodeOptions options;
    options.parameter_overrides(overrides);
    return std::make_shared<TrajectoryFusionNode>(name, options);
  }
};

TEST_F(GlobalInertialLocalizerNodeTest, ReadParametersFailsWhenGnssModeIsMissing) {
  auto node = makeNode("global_inertial_localizer_node_missing_mode_test", baseOverrides());

  EXPECT_FALSE(node->readParameters());
}

TEST_F(GlobalInertialLocalizerNodeTest, ReadParametersFailsWhenGnssModeIsInvalid) {
  auto overrides = baseOverrides();
  overrides.emplace_back("sensors.gnss.mode", "invalid");
  auto node = makeNode("global_inertial_localizer_node_invalid_mode_test", overrides);

  EXPECT_FALSE(node->readParameters());
}

TEST_F(GlobalInertialLocalizerNodeTest, ReadParametersFailsInDualModeWhenDualBaselineAxisIsMissing) {
  auto overrides = baseOverrides();
  overrides.emplace_back("sensors.gnss.mode", "dual");
  overrides.emplace_back("coordinate_frames.robot.gnss2", "gnss2");
  overrides.emplace_back("sensors.gnss.transport.gnss1_topic", "/gnss1/fix");
  overrides.emplace_back("sensors.gnss.transport.gnss2_topic", "/gnss2/fix");
  auto node = makeNode("global_inertial_localizer_node_missing_axis_test", overrides);

  EXPECT_FALSE(node->readParameters());
}

TEST_F(GlobalInertialLocalizerNodeTest, ReadParametersFailsInDualModeWhenGnss2IsMissing) {
  auto overrides = baseOverrides();
  overrides.emplace_back("sensors.gnss.mode", "dual");
  overrides.emplace_back("sensors.gnss.dual_baseline_axis", "forward");
  overrides.emplace_back("coordinate_frames.robot.gnss2", "gnss2");
  overrides.emplace_back("sensors.gnss.transport.gnss1_topic", "/gnss1/fix");
  auto node = makeNode("global_inertial_localizer_node_missing_gnss2_test", overrides);

  EXPECT_FALSE(node->readParameters());
}

TEST_F(GlobalInertialLocalizerNodeTest, ReadParametersFailsInSingleMode) {
  auto overrides = baseOverrides();
  overrides.emplace_back("sensors.gnss.mode", "single");
  auto node = makeNode("global_inertial_localizer_node_single_mode_test", overrides);

  EXPECT_FALSE(node->readParameters());
}

TEST_F(GlobalInertialLocalizerNodeTest, ReadParametersSucceedsInDualModeWithRequiredParameters) {
  auto overrides = baseOverrides();
  overrides.emplace_back("sensors.gnss.mode", "dual");
  overrides.emplace_back("sensors.gnss.dual_baseline_axis", "forward");
  overrides.emplace_back("coordinate_frames.robot.gnss2", "gnss2");
  overrides.emplace_back("sensors.gnss.transport.gnss1_topic", "/gnss1/fix");
  overrides.emplace_back("sensors.gnss.transport.gnss2_topic", "/gnss2/fix");
  auto node = makeNode("global_inertial_localizer_node_dual_mode_test", overrides);

  EXPECT_TRUE(node->readParameters());
}

}  // namespace spatial_atlas::slam::ros2
