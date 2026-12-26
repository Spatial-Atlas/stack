#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <geometry_msgs/msg/transform_stamped.hpp>

#include <slam/kinematics/CoordinateFramesManager.hpp>

#include "slam_ros2/utilities/coordinate_frames_backend.hpp"

namespace spatial_atlas::slam::ros2 {

class CoordinateFramesBackendTest : public ::testing::Test {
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
    tfBuffer_ = std::make_unique<tf2_ros::Buffer>(std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME));
    tfListener_ = std::make_unique<tf2_ros::TransformListener>(*tfBuffer_);
  }

  void TearDown() override {
    slam::CoordinateFramesManager::instance().clear();
    tfListener_.reset();
    tfBuffer_.reset();
  }

  static std::filesystem::path writeYamlConfigFile() {
    const auto timestamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const std::filesystem::path filePath =
        std::filesystem::temp_directory_path() / ("slam_ros2_yaml_provider_test_" + std::to_string(timestamp) + ".yaml");

    std::ofstream output(filePath);
    output << R"(slam:
  ros__parameters:
    transforms:
      T_base_imu:
        rotation:
          [
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
          ]
        translation: [1.0, 0.0, 0.0]
      T_base_lidar:
        rotation:
          [
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
          ]
        translation: [0.0, 2.0, 0.0]
)";
    return filePath;
  }

  std::unique_ptr<tf2_ros::Buffer> tfBuffer_;
  std::unique_ptr<tf2_ros::TransformListener> tfListener_;
};

TEST_F(CoordinateFramesBackendTest, UnsupportedBackendIsRejected) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      rclcpp::Parameter("coordinate_frames.provider_backend", "unsupported_backend"),
      rclcpp::Parameter("coordinate_frames.robot.imu", "imu"),
      rclcpp::Parameter("coordinate_frames.robot.lidar", "lidar"),
      rclcpp::Parameter("coordinate_frames.robot.base", "base"),
      rclcpp::Parameter("coordinate_frames.robot.estimation", "base"),
      rclcpp::Parameter("coordinate_frames.inertial.odometry", "odom"),
      rclcpp::Parameter("coordinate_frames.inertial.map", "map"),
  });
  auto node = std::make_shared<rclcpp::Node>("coordinate_frames_backend_unsupported_backend_test", options);

  EXPECT_FALSE(configureCoordinateFramesManager(*node, *tfBuffer_));
}

TEST_F(CoordinateFramesBackendTest, YamlBackendWithoutConfigPathIsRejected) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      rclcpp::Parameter("coordinate_frames.provider_backend", "yaml"),
      rclcpp::Parameter("coordinate_frames.robot.imu", "imu"),
      rclcpp::Parameter("coordinate_frames.robot.lidar", "lidar"),
      rclcpp::Parameter("coordinate_frames.robot.base", "base"),
      rclcpp::Parameter("coordinate_frames.robot.estimation", "base"),
      rclcpp::Parameter("coordinate_frames.inertial.odometry", "odom"),
      rclcpp::Parameter("coordinate_frames.inertial.map", "map"),
  });
  auto node = std::make_shared<rclcpp::Node>("coordinate_frames_backend_yaml_missing_config_test", options);

  EXPECT_FALSE(configureCoordinateFramesManager(*node, *tfBuffer_));
}

TEST_F(CoordinateFramesBackendTest, YamlBackendConfiguresCoordinateFramesManager) {
  const auto yamlFilePath = writeYamlConfigFile();

  rclcpp::NodeOptions options;
  options.parameter_overrides({
      rclcpp::Parameter("coordinate_frames.provider_backend", "yaml"),
      rclcpp::Parameter("coordinate_frames.transforms_file", yamlFilePath.string()),
      rclcpp::Parameter("coordinate_frames.robot.imu", "my_imu"),
      rclcpp::Parameter("coordinate_frames.robot.lidar", "my_lidar"),
      rclcpp::Parameter("coordinate_frames.robot.base", "my_base"),
      rclcpp::Parameter("coordinate_frames.robot.gnss1", "my_gnss1"),
      rclcpp::Parameter("coordinate_frames.robot.gnss2", "my_gnss2"),
      rclcpp::Parameter("coordinate_frames.robot.estimation", "my_base"),
      rclcpp::Parameter("coordinate_frames.inertial.odometry", "my_odom"),
      rclcpp::Parameter("coordinate_frames.inertial.map", "my_map"),
      rclcpp::Parameter("coordinate_frames.inertial.enu", "my_enu"),
      rclcpp::Parameter("coordinate_frames.inertial.utm", "my_utm"),
  });
  auto node = std::make_shared<rclcpp::Node>("coordinate_frames_backend_valid_yaml_test", options);

  ASSERT_TRUE(configureCoordinateFramesManager(*node, *tfBuffer_));

  const auto coordinateFrames = slam::CoordinateFramesManager::instance().coordinateFrames();
  EXPECT_EQ(coordinateFrames.imuFrameId_, "my_imu");
  EXPECT_EQ(coordinateFrames.lidarFrameId_, "my_lidar");
  EXPECT_EQ(coordinateFrames.baseFrameId_, "my_base");
  EXPECT_EQ(coordinateFrames.estimationFrameId_, "my_base");
  EXPECT_EQ(coordinateFrames.gnss1FrameId_, "my_gnss1");
  EXPECT_EQ(coordinateFrames.gnss2FrameId_, "my_gnss2");
  EXPECT_EQ(coordinateFrames.enuFrameId_, "my_enu");
  EXPECT_EQ(coordinateFrames.utmFrameId_, "my_utm");

  const auto T_base_lidar = slam::CoordinateFramesManager::instance().lookupStaticTransform("my_base", "my_lidar");
  ASSERT_TRUE(T_base_lidar.has_value());
  EXPECT_FLOAT_EQ(T_base_lidar->translation_.x(), 0.0F);
  EXPECT_FLOAT_EQ(T_base_lidar->translation_.y(), 2.0F);
  EXPECT_FLOAT_EQ(T_base_lidar->translation_.z(), 0.0F);

  const auto T_lidar_base = slam::CoordinateFramesManager::instance().lookupStaticTransform("my_lidar", "my_base");
  ASSERT_TRUE(T_lidar_base.has_value());
  EXPECT_FLOAT_EQ(T_lidar_base->translation_.x(), 0.0F);
  EXPECT_FLOAT_EQ(T_lidar_base->translation_.y(), -2.0F);
  EXPECT_FLOAT_EQ(T_lidar_base->translation_.z(), 0.0F);

  std::filesystem::remove(yamlFilePath);
}

TEST_F(CoordinateFramesBackendTest, Tf2BackendWithoutTransformsStillConfiguresFrames) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      rclcpp::Parameter("coordinate_frames.provider_backend", "tf2"),
      rclcpp::Parameter("coordinate_frames.robot.imu", "imu"),
      rclcpp::Parameter("coordinate_frames.robot.lidar", "lidar"),
      rclcpp::Parameter("coordinate_frames.robot.base", "base"),
      rclcpp::Parameter("coordinate_frames.robot.estimation", "base"),
      rclcpp::Parameter("coordinate_frames.inertial.odometry", "odom"),
      rclcpp::Parameter("coordinate_frames.inertial.map", "map"),
  });
  auto node = std::make_shared<rclcpp::Node>("coordinate_frames_backend_missing_tf_test", options);

  ASSERT_TRUE(configureCoordinateFramesManager(*node, *tfBuffer_));
  EXPECT_FALSE(slam::CoordinateFramesManager::instance().lookupStaticTransform("base", "lidar").has_value());
  const auto coordinateFrames = slam::CoordinateFramesManager::instance().coordinateFrames();
  EXPECT_TRUE(coordinateFrames.gnss1FrameId_.empty());
  EXPECT_TRUE(coordinateFrames.gnss2FrameId_.empty());
  EXPECT_TRUE(coordinateFrames.enuFrameId_.empty());
  EXPECT_TRUE(coordinateFrames.utmFrameId_.empty());
}

TEST_F(CoordinateFramesBackendTest, Tf2BackendRequiresCoordinateFrames) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      rclcpp::Parameter("coordinate_frames.provider_backend", "tf2"),
  });
  auto node = std::make_shared<rclcpp::Node>("coordinate_frames_backend_missing_frames_test", options);

  EXPECT_FALSE(configureCoordinateFramesManager(*node, *tfBuffer_));
}

TEST_F(CoordinateFramesBackendTest, Tf2BackendConfiguresCoordinateFramesManager) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      rclcpp::Parameter("coordinate_frames.provider_backend", "tf2"),
      rclcpp::Parameter("coordinate_frames.robot.imu", "my_imu"),
      rclcpp::Parameter("coordinate_frames.robot.lidar", "my_lidar"),
      rclcpp::Parameter("coordinate_frames.robot.base", "my_base"),
      rclcpp::Parameter("coordinate_frames.robot.gnss1", "my_gnss1"),
      rclcpp::Parameter("coordinate_frames.robot.gnss2", "my_gnss2"),
      rclcpp::Parameter("coordinate_frames.robot.estimation", "my_base"),
      rclcpp::Parameter("coordinate_frames.inertial.odometry", "my_odom"),
      rclcpp::Parameter("coordinate_frames.inertial.map", "my_map"),
      rclcpp::Parameter("coordinate_frames.inertial.enu", "my_enu"),
      rclcpp::Parameter("coordinate_frames.inertial.utm", "my_utm"),
  });
  auto node = std::make_shared<rclcpp::Node>("coordinate_frames_backend_valid_tf2_test", options);

  geometry_msgs::msg::TransformStamped T_base_imu;
  T_base_imu.header.frame_id = "my_base";
  T_base_imu.child_frame_id = "my_imu";
  T_base_imu.transform.rotation.w = 1.0;
  T_base_imu.transform.translation.x = 1.0;
  ASSERT_TRUE(tfBuffer_->setTransform(T_base_imu, "coordinate_frames_backend_test", true));

  geometry_msgs::msg::TransformStamped T_base_lidar;
  T_base_lidar.header.frame_id = "my_base";
  T_base_lidar.child_frame_id = "my_lidar";
  T_base_lidar.transform.rotation.w = 1.0;
  T_base_lidar.transform.translation.y = 2.0;
  ASSERT_TRUE(tfBuffer_->setTransform(T_base_lidar, "coordinate_frames_backend_test", true));

  ASSERT_TRUE(configureCoordinateFramesManager(*node, *tfBuffer_));

  const auto coordinateFrames = slam::CoordinateFramesManager::instance().coordinateFrames();
  EXPECT_EQ(coordinateFrames.imuFrameId_, "my_imu");
  EXPECT_EQ(coordinateFrames.lidarFrameId_, "my_lidar");
  EXPECT_EQ(coordinateFrames.baseFrameId_, "my_base");
  EXPECT_EQ(coordinateFrames.estimationFrameId_, "my_base");
  EXPECT_EQ(coordinateFrames.odometryFrameId_, "my_odom");
  EXPECT_EQ(coordinateFrames.mapFrameId_, "my_map");
  EXPECT_EQ(coordinateFrames.gnss1FrameId_, "my_gnss1");
  EXPECT_EQ(coordinateFrames.gnss2FrameId_, "my_gnss2");
  EXPECT_EQ(coordinateFrames.enuFrameId_, "my_enu");
  EXPECT_EQ(coordinateFrames.utmFrameId_, "my_utm");
}

}  // namespace spatial_atlas::slam::ros2
