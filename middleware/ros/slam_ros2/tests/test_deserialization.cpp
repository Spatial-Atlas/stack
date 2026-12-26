#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <string>

#include <pointmatcher_ros/serialization.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <gps_msgs/msg/gps_fix.hpp>
#include <gps_msgs/msg/gps_status.hpp>
#include <rclcpp/time.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>

#include "slam_ros2/utilities/deserialization.hpp"

namespace spatial_atlas::slam::ros2 {

constexpr double kTolerance{1e-6};

slam::TimePoint makeTimePoint(const int32_t seconds, const uint32_t nanoseconds) {
  return slam::TimePoint(std::chrono::seconds(seconds) + std::chrono::nanoseconds(nanoseconds));
}

sensor_msgs::msg::Imu makeValidImuMessage() {
  sensor_msgs::msg::Imu imuMsg;
  imuMsg.header.stamp.sec = 12;
  imuMsg.header.stamp.nanosec = 345U;
  imuMsg.header.frame_id = "imu_link";
  imuMsg.linear_acceleration.x = 1.0;
  imuMsg.linear_acceleration.y = 2.0;
  imuMsg.linear_acceleration.z = 3.0;
  imuMsg.angular_velocity.x = 4.0;
  imuMsg.angular_velocity.y = 5.0;
  imuMsg.angular_velocity.z = 6.0;
  imuMsg.orientation.w = 2.0;
  imuMsg.orientation.x = 0.0;
  imuMsg.orientation.y = 0.0;
  imuMsg.orientation.z = 0.0;
  return imuMsg;
}

kinematics_ros2_msgs::msg::TrajPoint makeValidTrajPointMessage() {
  kinematics_ros2_msgs::msg::TrajPoint msg;
  msg.stamp.sec = 101;
  msg.stamp.nanosec = 234U;
  msg.parent_frame_id = "map";
  msg.child_frame_id = "base";
  msg.position.x = 1.0;
  msg.position.y = -2.0;
  msg.position.z = 3.0;
  msg.orientation.w = 2.0;
  msg.orientation.x = 0.0;
  msg.orientation.y = 0.0;
  msg.orientation.z = 0.0;
  msg.linear_velocity.x = 0.1;
  msg.linear_velocity.y = 0.2;
  msg.linear_velocity.z = 0.3;
  msg.angular_velocity.x = 0.4;
  msg.angular_velocity.y = 0.5;
  msg.angular_velocity.z = 0.6;
  msg.accelerometer_bias.x = 0.7;
  msg.accelerometer_bias.y = 0.8;
  msg.accelerometer_bias.z = 0.9;
  msg.gyroscope_bias.x = -0.1;
  msg.gyroscope_bias.y = -0.2;
  msg.gyroscope_bias.z = -0.3;
  return msg;
}

sensor_msgs::msg::NavSatFix makeValidNavSatFixMessage() {
  sensor_msgs::msg::NavSatFix msg;
  msg.header.frame_id = "gnss_frame";
  msg.header.stamp.sec = 123;
  msg.header.stamp.nanosec = 456789000U;
  msg.status.status = sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX;
  msg.latitude = 46.53172246723324;
  msg.longitude = 6.60060139070338;
  msg.altitude = 490.4927372752118;
  msg.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_KNOWN;
  msg.position_covariance = {0.1, 0.01, 0.02, 0.03, 0.2, 0.04, 0.05, 0.06, 0.3};
  return msg;
}

gps_msgs::msg::GPSFix makeValidGpsFixMessage() {
  gps_msgs::msg::GPSFix msg;
  msg.header.frame_id = "gps_fix_frame";
  msg.header.stamp.sec = 321;
  msg.header.stamp.nanosec = 12000000U;
  msg.status.status = gps_msgs::msg::GPSStatus::STATUS_RTK_FLOAT;
  msg.latitude = 47.1;
  msg.longitude = 8.2;
  msg.altitude = 501.2;
  msg.position_covariance_type = gps_msgs::msg::GPSFix::COVARIANCE_TYPE_KNOWN;
  msg.position_covariance = {1.0, 0.1, 0.2, 0.3, 2.0, 0.4, 0.5, 0.6, 3.0};
  return msg;
}

slam::DataPoints makeSinglePointCloud() {
  slam::Pm::Matrix features(4, 1);
  features(0, 0) = 1.25F;
  features(1, 0) = -2.5F;
  features(2, 0) = 3.75F;
  features(3, 0) = 1.0F;

  slam::DataPoints::Labels labels;
  labels.emplace_back("x", 1U);
  labels.emplace_back("y", 1U);
  labels.emplace_back("z", 1U);
  labels.emplace_back("pad", 1U);
  return slam::DataPoints(features, labels);
}

sensor_msgs::msg::PointCloud2 makePointCloud2Message() {
  const auto pointCloud = makeSinglePointCloud();
  const rclcpp::Time stamp(10, 20U);
  return pointmatcher_ros::pointMatcherCloudToRosMsg<slam::FloatingPointType>(pointCloud, "lidar", stamp);
}

TEST(DeserializationTest, DeserializeRosTimePreservesNanoseconds) {
  const rclcpp::Time rosTime(42, 987654321U);
  const slam::TimePoint expected = makeTimePoint(42, 987654321U);

  const auto deserialized = deserialize(rosTime);

  EXPECT_EQ(deserialized, expected);
}

TEST(DeserializationTest, DeserializeTransformStampedNormalizesQuaternion) {
  geometry_msgs::msg::TransformStamped transformMsg;
  transformMsg.header.frame_id = "parent";
  transformMsg.child_frame_id = "child";
  transformMsg.transform.translation.x = 1.2;
  transformMsg.transform.translation.y = -3.4;
  transformMsg.transform.translation.z = 5.6;
  transformMsg.transform.rotation.w = 0.9;
  transformMsg.transform.rotation.x = 0.2;
  transformMsg.transform.rotation.y = -0.3;
  transformMsg.transform.rotation.z = 0.1;
  const slam::Quaternion expectedNormalized(0.9F, 0.2F, -0.3F, 0.1F);

  const auto deserialized = deserialize(transformMsg);

  EXPECT_EQ(deserialized.parentFrameId_, "parent");
  EXPECT_EQ(deserialized.childFrameId_, "child");
  EXPECT_NEAR(deserialized.translation_.x(), 1.2F, kTolerance);
  EXPECT_NEAR(deserialized.translation_.y(), -3.4F, kTolerance);
  EXPECT_NEAR(deserialized.translation_.z(), 5.6F, kTolerance);
  EXPECT_TRUE(deserialized.rotation_.coeffs().isApprox(expectedNormalized.normalized().coeffs(), static_cast<float>(kTolerance)));
}

TEST(DeserializationTest, DeserializePoseStampedUsesProvidedChildFrameId) {
  geometry_msgs::msg::PoseStamped poseMsg;
  poseMsg.header.frame_id = "map";
  poseMsg.pose.position.x = 7.0;
  poseMsg.pose.position.y = -8.0;
  poseMsg.pose.position.z = 9.0;
  poseMsg.pose.orientation.w = 1.0;

  const auto deserialized = deserialize(poseMsg, "base");

  ASSERT_TRUE(deserialized.has_value());
  EXPECT_EQ(deserialized->parentFrameId_, "map");
  EXPECT_EQ(deserialized->childFrameId_, "base");
  EXPECT_NEAR(deserialized->translation_.x(), 7.0F, kTolerance);
  EXPECT_NEAR(deserialized->translation_.y(), -8.0F, kTolerance);
  EXPECT_NEAR(deserialized->translation_.z(), 9.0F, kTolerance);
  EXPECT_TRUE(deserialized->rotation_.coeffs().isApprox(slam::Quaternion::Identity().coeffs()));
}

TEST(DeserializationTest, DeserializePoseStampedRejectsNonFinitePosition) {
  geometry_msgs::msg::PoseStamped poseMsg;
  poseMsg.header.frame_id = "map";
  poseMsg.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  poseMsg.pose.orientation.w = 1.0;

  const auto deserialized = deserialize(poseMsg, "base");

  EXPECT_FALSE(deserialized.has_value());
}

TEST(DeserializationTest, DeserializePoseStampedRejectsZeroNormQuaternion) {
  geometry_msgs::msg::PoseStamped poseMsg;
  poseMsg.header.frame_id = "map";
  poseMsg.pose.orientation.w = 0.0;

  const auto deserialized = deserialize(poseMsg, "base");

  EXPECT_FALSE(deserialized.has_value());
}

TEST(DeserializationTest, DeserializeTrajPointMessageCopiesFieldsAndNormalizesQuaternion) {
  const auto trajPointMsg = makeValidTrajPointMessage();

  const auto deserialized = deserialize(trajPointMsg);

  ASSERT_TRUE(deserialized.has_value());
  EXPECT_EQ(deserialized->stamp_, makeTimePoint(101, 234U));
  EXPECT_EQ(deserialized->parentFrameId_, "map");
  EXPECT_EQ(deserialized->childFrameId_, "base");
  EXPECT_TRUE(deserialized->translation_.isApprox(slam::Vector3(1.0F, -2.0F, 3.0F)));
  EXPECT_TRUE(deserialized->linearVelocity_.isApprox(slam::Vector3(0.1F, 0.2F, 0.3F)));
  EXPECT_TRUE(deserialized->angularVelocity_.isApprox(slam::Vector3(0.4F, 0.5F, 0.6F)));
  EXPECT_TRUE(deserialized->accelerometerBias_.isApprox(slam::Vector3(0.7F, 0.8F, 0.9F)));
  EXPECT_TRUE(deserialized->gyroscopeBias_.isApprox(slam::Vector3(-0.1F, -0.2F, -0.3F)));
  EXPECT_TRUE(deserialized->rotation_.coeffs().isApprox(slam::Quaternion::Identity().coeffs()));
}

TEST(DeserializationTest, DeserializeTrajPointRejectsMissingFrameIds) {
  auto trajPointMsg = makeValidTrajPointMessage();
  trajPointMsg.parent_frame_id.clear();

  const auto deserialized = deserialize(trajPointMsg);

  EXPECT_FALSE(deserialized.has_value());
}

TEST(DeserializationTest, DeserializeTrajPointRejectsInvalidQuaternion) {
  auto trajPointMsg = makeValidTrajPointMessage();
  trajPointMsg.orientation.w = 0.0;
  trajPointMsg.orientation.x = 0.0;
  trajPointMsg.orientation.y = 0.0;
  trajPointMsg.orientation.z = 0.0;

  const auto deserialized = deserialize(trajPointMsg);

  EXPECT_FALSE(deserialized.has_value());
}

TEST(DeserializationTest, DeserializeImuCopiesFieldsAndNormalizesOrientation) {
  const auto imuMsg = makeValidImuMessage();

  const auto deserializedImu = deserialize(imuMsg);

  ASSERT_TRUE(deserializedImu.has_value());
  EXPECT_EQ(deserializedImu->stamp_, makeTimePoint(12, 345U));
  EXPECT_EQ(deserializedImu->frameId_, "imu_link");
  EXPECT_TRUE(deserializedImu->acceleration_.isApprox(slam::Vector3(1.0F, 2.0F, 3.0F)));
  EXPECT_TRUE(deserializedImu->angularVelocity_.isApprox(slam::Vector3(4.0F, 5.0F, 6.0F)));
  EXPECT_TRUE(deserializedImu->orientation_.coeffs().isApprox(slam::Quaternion::Identity().coeffs()));
  EXPECT_TRUE(deserializedImu->hasValidOrientation());
}

TEST(DeserializationTest, DeserializeImuReplacesInvalidOrientationWithNaNs) {
  auto imuMsg = makeValidImuMessage();
  imuMsg.orientation.w = 0.0;
  imuMsg.orientation.x = 0.0;
  imuMsg.orientation.y = 0.0;
  imuMsg.orientation.z = 0.0;

  const auto deserializedImu = deserialize(imuMsg);

  ASSERT_TRUE(deserializedImu.has_value());
  EXPECT_FALSE(deserializedImu->hasValidOrientation());
  EXPECT_TRUE(std::isnan(deserializedImu->orientation_.w()));
  EXPECT_TRUE(std::isnan(deserializedImu->orientation_.x()));
  EXPECT_TRUE(std::isnan(deserializedImu->orientation_.y()));
  EXPECT_TRUE(std::isnan(deserializedImu->orientation_.z()));
}

TEST(DeserializationTest, DeserializeNavSatFixToLlaGnssStamped) {
  const auto navSatFixMsg = makeValidNavSatFixMessage();

  const auto deserialized = deserialize(navSatFixMsg);

  ASSERT_TRUE(deserialized.has_value());
  EXPECT_EQ(deserialized->stamp_, makeTimePoint(123, 456789000U));
  EXPECT_EQ(deserialized->frameId_, "gnss_frame");
  EXPECT_DOUBLE_EQ(deserialized->position_.latitudeDeg_, navSatFixMsg.latitude);
  EXPECT_DOUBLE_EQ(deserialized->position_.longitudeDeg_, navSatFixMsg.longitude);
  EXPECT_DOUBLE_EQ(deserialized->position_.altitudeMeters_, navSatFixMsg.altitude);
  EXPECT_EQ(deserialized->fixType_, slam::GnssFixType::kGbasFix);
  EXPECT_DOUBLE_EQ(deserialized->positionCovariance_(0, 0), navSatFixMsg.position_covariance[0]);
  EXPECT_DOUBLE_EQ(deserialized->positionCovariance_(1, 1), navSatFixMsg.position_covariance[4]);
  EXPECT_DOUBLE_EQ(deserialized->positionCovariance_(2, 2), navSatFixMsg.position_covariance[8]);
}

TEST(DeserializationTest, DeserializeNavSatFixRejectsUnknownStatus) {
  auto navSatFixMsg = makeValidNavSatFixMessage();
  navSatFixMsg.status.status = static_cast<decltype(navSatFixMsg.status.status)>(42);

  const auto deserialized = deserialize(navSatFixMsg);

  EXPECT_FALSE(deserialized.has_value());
}

TEST(DeserializationTest, DeserializeNavSatFixRejectsMissingFrameId) {
  auto navSatFixMsg = makeValidNavSatFixMessage();
  navSatFixMsg.header.frame_id.clear();

  const auto deserialized = deserialize(navSatFixMsg);

  EXPECT_FALSE(deserialized.has_value());
}

TEST(DeserializationTest, DeserializeNavSatFixRejectsNonFiniteCoordinates) {
  auto navSatFixMsg = makeValidNavSatFixMessage();
  navSatFixMsg.latitude = std::numeric_limits<double>::quiet_NaN();

  const auto deserialized = deserialize(navSatFixMsg);

  EXPECT_FALSE(deserialized.has_value());
}

TEST(DeserializationTest, DeserializeGpsFixToLlaGnssStamped) {
  const auto gpsFixMsg = makeValidGpsFixMessage();

  const auto deserialized = deserialize(gpsFixMsg);

  ASSERT_TRUE(deserialized.has_value());
  EXPECT_EQ(deserialized->stamp_, makeTimePoint(321, 12000000U));
  EXPECT_EQ(deserialized->frameId_, "gps_fix_frame");
  EXPECT_DOUBLE_EQ(deserialized->position_.latitudeDeg_, gpsFixMsg.latitude);
  EXPECT_DOUBLE_EQ(deserialized->position_.longitudeDeg_, gpsFixMsg.longitude);
  EXPECT_DOUBLE_EQ(deserialized->position_.altitudeMeters_, gpsFixMsg.altitude);
  EXPECT_EQ(deserialized->fixType_, slam::GnssFixType::kRtkFloat);
  EXPECT_DOUBLE_EQ(deserialized->positionCovariance_(0, 0), gpsFixMsg.position_covariance[0]);
  EXPECT_DOUBLE_EQ(deserialized->positionCovariance_(1, 1), gpsFixMsg.position_covariance[4]);
  EXPECT_DOUBLE_EQ(deserialized->positionCovariance_(2, 2), gpsFixMsg.position_covariance[8]);
}

TEST(DeserializationTest, DeserializeGpsFixRejectsUnknownStatus) {
  auto gpsFixMsg = makeValidGpsFixMessage();
  gpsFixMsg.status.status = static_cast<decltype(gpsFixMsg.status.status)>(42);

  const auto deserialized = deserialize(gpsFixMsg);

  EXPECT_FALSE(deserialized.has_value());
}

TEST(DeserializationTest, DeserializeGpsFixRejectsMissingFrameId) {
  auto gpsFixMsg = makeValidGpsFixMessage();
  gpsFixMsg.header.frame_id.clear();

  const auto deserialized = deserialize(gpsFixMsg);

  EXPECT_FALSE(deserialized.has_value());
}

TEST(DeserializationTest, DeserializeGpsFixRejectsNonFiniteCoordinates) {
  auto gpsFixMsg = makeValidGpsFixMessage();
  gpsFixMsg.longitude = std::numeric_limits<double>::infinity();

  const auto deserialized = deserialize(gpsFixMsg);

  EXPECT_FALSE(deserialized.has_value());
}

TEST(DeserializationTest, DeserializePointCloud2ProducesStampedPointCloud) {
  const auto pointCloudMsg = makePointCloud2Message();
  const auto expectedPointCloud = makeSinglePointCloud();
  const auto expectedStamp = makeTimePoint(10, 20U);

  const auto deserialized = deserialize(pointCloudMsg);

  ASSERT_TRUE(deserialized.has_value());
  EXPECT_EQ(deserialized->stamp_, expectedStamp);
  EXPECT_EQ(deserialized->frameId_, "lidar");
  EXPECT_EQ(deserialized->points_, expectedPointCloud);
}

}  // namespace spatial_atlas::slam::ros2
