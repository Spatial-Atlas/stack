#include <gtest/gtest.h>

#include <chrono>
#include <string>
#include <vector>

#include <rclcpp/time.hpp>

#include <slam/gnss/gnss_utilities.hpp>

#include "slam_ros2/utilities/serialization.hpp"

namespace spatial_atlas::slam::ros2 {

constexpr double kTolerance{1e-6};

slam::TimePoint makeTimePoint(const int32_t seconds, const uint32_t nanoseconds) {
  return slam::TimePoint(std::chrono::seconds(seconds) + std::chrono::nanoseconds(nanoseconds));
}

TrajPoint makeTrajPoint() {
  const auto stamp = makeTimePoint(9, 123U);
  const slam::Vector3 t_parent_child(1.0F, -2.0F, 3.0F);
  const slam::Quaternion q_parent_child(2.0F, 0.0F, 0.0F, 0.0F);
  const slam::Vector3 v_parent_child_in_child(0.1F, 0.2F, 0.3F);
  const slam::Vector3 w_parent_child_in_child(0.4F, 0.5F, 0.6F);
  const slam::Vector3 b_accel(0.7F, 0.8F, 0.9F);
  const slam::Vector3 b_gyro(-0.1F, -0.2F, -0.3F);
  return TrajPoint(stamp, "map", "base", t_parent_child, q_parent_child, v_parent_child_in_child, w_parent_child_in_child, b_accel, b_gyro);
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

PointCloudStamped makePointCloudStamped() {
  return PointCloudStamped(makeTimePoint(10, 20U), "lidar", makeSinglePointCloud());
}

slam::GeodeticFrameMetadata makeGeodeticFrameMetadata() {
  slam::GeodeticFrameMetadata geodeticFrameMetadata;
  geodeticFrameMetadata.stamp_ = makeTimePoint(42, 1000U);
  geodeticFrameMetadata.T_lla_enu_ = {46.5317, 6.6006, 490.49};
  geodeticFrameMetadata.crs_ = "EPSG:4979";
  geodeticFrameMetadata.datum_ = "WGS84";
  geodeticFrameMetadata.verticalDatum_ = "ellipsoidal";
  return geodeticFrameMetadata;
}

TEST(SerializationTest, serializePreservesNanoseconds) {
  const auto stamp = makeTimePoint(42, 987654321U);

  const auto rosTime = serialize(stamp);

  EXPECT_EQ(rosTime.nanoseconds(), rclcpp::Time(42, 987654321U).nanoseconds());
}

TEST(SerializationTest, ConvertVector3ToGeometryVector3) {
  const slam::Vector3 p_xyz(1.0F, -2.0F, 3.0F);
  const double expectedX{1.0};
  const double expectedY{-2.0};
  const double expectedZ{3.0};

  const auto rosVector = convertToGeometryMsgsVector3(p_xyz);

  EXPECT_NEAR(rosVector.x, expectedX, kTolerance);
  EXPECT_NEAR(rosVector.y, expectedY, kTolerance);
  EXPECT_NEAR(rosVector.z, expectedZ, kTolerance);
}

TEST(SerializationTest, ConvertVector3AndGeoVector3ToGeometryPoint) {
  const slam::Vector3 p_xyz(7.0F, 8.0F, 9.0F);
  const slam::GeoVector3 p_geo(-1.0, -2.0, -3.0);

  const auto rosPointFromVector3 = serialize(p_xyz);
  const auto rosPointFromGeoVector3 = serialize(p_geo);

  EXPECT_NEAR(rosPointFromVector3.x, 7.0, kTolerance);
  EXPECT_NEAR(rosPointFromVector3.y, 8.0, kTolerance);
  EXPECT_NEAR(rosPointFromVector3.z, 9.0, kTolerance);
  EXPECT_NEAR(rosPointFromGeoVector3.x, -1.0, kTolerance);
  EXPECT_NEAR(rosPointFromGeoVector3.y, -2.0, kTolerance);
  EXPECT_NEAR(rosPointFromGeoVector3.z, -3.0, kTolerance);
}

TEST(SerializationTest, ConvertQuaternionAndGeoQuaternionToGeometryQuaternion) {
  const slam::Quaternion q_ab(0.5F, 0.1F, -0.2F, 0.3F);
  const slam::GeoQuaternion q_geo(0.6, -0.1, 0.2, -0.3);

  const auto rosQuaternion = serialize(q_ab);
  const auto rosGeoQuaternion = serialize(q_geo);

  EXPECT_NEAR(rosQuaternion.w, 0.5, kTolerance);
  EXPECT_NEAR(rosQuaternion.x, 0.1, kTolerance);
  EXPECT_NEAR(rosQuaternion.y, -0.2, kTolerance);
  EXPECT_NEAR(rosQuaternion.z, 0.3, kTolerance);
  EXPECT_NEAR(rosGeoQuaternion.w, 0.6, kTolerance);
  EXPECT_NEAR(rosGeoQuaternion.x, -0.1, kTolerance);
  EXPECT_NEAR(rosGeoQuaternion.y, 0.2, kTolerance);
  EXPECT_NEAR(rosGeoQuaternion.z, -0.3, kTolerance);
}

TEST(SerializationTest, ConvertTrajPointToPoseStamped) {
  const auto T_parent_child = makeTrajPoint();
  const rclcpp::Time stamp = serialize(T_parent_child.stamp_);

  const auto poseMsg = convertToGeometryMsgsPoseStamped(T_parent_child);

  EXPECT_EQ(poseMsg.header.frame_id, "map");
  EXPECT_EQ(rclcpp::Time(poseMsg.header.stamp).nanoseconds(), stamp.nanoseconds());
  EXPECT_NEAR(poseMsg.pose.position.x, 1.0, kTolerance);
  EXPECT_NEAR(poseMsg.pose.position.y, -2.0, kTolerance);
  EXPECT_NEAR(poseMsg.pose.position.z, 3.0, kTolerance);
}

TEST(SerializationTest, ConvertTrajPointToKinematicsTrajPoint) {
  const auto T_parent_child = makeTrajPoint();

  const auto trajPointMsg = serialize(T_parent_child);

  EXPECT_EQ(rclcpp::Time(trajPointMsg.stamp).nanoseconds(), serialize(T_parent_child.stamp_).nanoseconds());
  EXPECT_EQ(trajPointMsg.parent_frame_id, "map");
  EXPECT_EQ(trajPointMsg.child_frame_id, "base");
  EXPECT_NEAR(trajPointMsg.position.x, 1.0, kTolerance);
  EXPECT_NEAR(trajPointMsg.position.y, -2.0, kTolerance);
  EXPECT_NEAR(trajPointMsg.position.z, 3.0, kTolerance);
  EXPECT_NEAR(trajPointMsg.linear_velocity.x, 0.1, kTolerance);
  EXPECT_NEAR(trajPointMsg.angular_velocity.y, 0.5, kTolerance);
  EXPECT_NEAR(trajPointMsg.accelerometer_bias.z, 0.9, kTolerance);
  EXPECT_NEAR(trajPointMsg.gyroscope_bias.x, -0.1, kTolerance);
}

TEST(SerializationTest, ConvertEnuGnssToPoseStamped) {
  const auto stamp = makeTimePoint(5, 250000000U);
  const slam::GnssEnuStamped p_enu_gnss(stamp, "enu", slam::GeoVector3(12.5, -4.25, 3.0), slam::GnssFixType::kFix);

  const auto poseMsg = convertToGeometryMsgsPoseStamped(p_enu_gnss);

  EXPECT_EQ(poseMsg.header.frame_id, "enu");
  EXPECT_EQ(rclcpp::Time(poseMsg.header.stamp).nanoseconds(), serialize(stamp).nanoseconds());
  EXPECT_NEAR(poseMsg.pose.position.x, 12.5, kTolerance);
  EXPECT_NEAR(poseMsg.pose.position.y, -4.25, kTolerance);
  EXPECT_NEAR(poseMsg.pose.position.z, 3.0, kTolerance);
  EXPECT_DOUBLE_EQ(poseMsg.pose.orientation.w, 1.0);
  EXPECT_DOUBLE_EQ(poseMsg.pose.orientation.x, 0.0);
  EXPECT_DOUBLE_EQ(poseMsg.pose.orientation.y, 0.0);
  EXPECT_DOUBLE_EQ(poseMsg.pose.orientation.z, 0.0);
}

TEST(SerializationTest, ConvertTransformSe3ToTransformStamped) {
  const slam::TransformSe3 T_parent_child("map", "odom", slam::Vector3(2.0F, 3.0F, 4.0F), slam::Quaternion::Identity());
  const rclcpp::Time stamp(9, 12U);

  const auto transformMsg = convertToGeometryMsgsTransformStamped(T_parent_child, stamp);

  EXPECT_EQ(transformMsg.header.frame_id, "map");
  EXPECT_EQ(transformMsg.child_frame_id, "odom");
  EXPECT_EQ(rclcpp::Time(transformMsg.header.stamp).nanoseconds(), stamp.nanoseconds());
  EXPECT_NEAR(transformMsg.transform.translation.x, 2.0, kTolerance);
  EXPECT_NEAR(transformMsg.transform.translation.y, 3.0, kTolerance);
  EXPECT_NEAR(transformMsg.transform.translation.z, 4.0, kTolerance);
  EXPECT_NEAR(transformMsg.transform.rotation.w, 1.0, kTolerance);
}

TEST(SerializationTest, ConvertGeodeticFrameMetadataToGeodeticMetadata) {
  const auto geodeticFrameMetadata = makeGeodeticFrameMetadata();

  const auto metadataMsg = serialize(geodeticFrameMetadata);

  EXPECT_EQ(rclcpp::Time(metadataMsg.stamp).nanoseconds(), serialize(geodeticFrameMetadata.stamp_).nanoseconds());
  EXPECT_DOUBLE_EQ(metadataMsg.t_lla_enu.latitude_deg, geodeticFrameMetadata.T_lla_enu_.latitudeDeg_);
  EXPECT_DOUBLE_EQ(metadataMsg.t_lla_enu.longitude_deg, geodeticFrameMetadata.T_lla_enu_.longitudeDeg_);
  EXPECT_DOUBLE_EQ(metadataMsg.t_lla_enu.altitude_m, geodeticFrameMetadata.T_lla_enu_.altitudeMeters_);
  EXPECT_EQ(metadataMsg.crs, geodeticFrameMetadata.crs_);
  EXPECT_EQ(metadataMsg.datum, geodeticFrameMetadata.datum_);
  EXPECT_EQ(metadataMsg.vertical_datum, geodeticFrameMetadata.verticalDatum_);
}

TEST(SerializationTest, ConvertTrajectoryToPathUsesLatestPointAsHeader) {
  Trajectory trajectory;
  const auto T_parent_child_k = TrajPoint(makeTimePoint(1, 100U), "map", "base", slam::Vector3(1.0F, 0.0F, 0.0F));
  const auto T_parent_child_kp1 = TrajPoint(makeTimePoint(2, 200U), "map", "base", slam::Vector3(2.0F, 1.0F, 0.0F));
  trajectory.add(T_parent_child_k);
  trajectory.add(T_parent_child_kp1);

  const auto pathMsg = convertToNavMsgsPath(trajectory);

  ASSERT_EQ(pathMsg.poses.size(), 2U);
  EXPECT_EQ(pathMsg.header.frame_id, "map");
  EXPECT_EQ(rclcpp::Time(pathMsg.header.stamp).nanoseconds(), serialize(T_parent_child_kp1.stamp_).nanoseconds());
  EXPECT_NEAR(pathMsg.poses[0].pose.position.x, 1.0, kTolerance);
  EXPECT_NEAR(pathMsg.poses[1].pose.position.x, 2.0, kTolerance);
}

TEST(SerializationTest, ConvertEmptyTrajectoryReturnsEmptyPath) {
  Trajectory trajectory;

  const auto pathMsg = convertToNavMsgsPath(trajectory);

  EXPECT_TRUE(pathMsg.poses.empty());
  EXPECT_TRUE(pathMsg.header.frame_id.empty());
}

TEST(SerializationTest, AppendToNavMsgsPathUpdatesHeaderAndAppendsPoses) {
  nav_msgs::msg::Path pathMsg;
  const auto stamp_k = makeTimePoint(10, 0U);
  const auto stamp_kp1 = makeTimePoint(11, 0U);
  const slam::GnssEnuStamped p_enu_gnss_k(stamp_k, "enu", slam::GeoVector3(1.0, 2.0, 3.0), slam::GnssFixType::kFix);
  const slam::GnssEnuStamped p_enu_gnss_kp1(stamp_kp1, "enu", slam::GeoVector3(4.0, 5.0, 6.0), slam::GnssFixType::kFix);

  appendToNavMsgsPath(p_enu_gnss_k, pathMsg);
  appendToNavMsgsPath(p_enu_gnss_kp1, pathMsg);

  ASSERT_EQ(pathMsg.poses.size(), 2U);
  EXPECT_EQ(pathMsg.header.frame_id, "enu");
  EXPECT_EQ(rclcpp::Time(pathMsg.header.stamp).nanoseconds(), serialize(stamp_kp1).nanoseconds());
  EXPECT_NEAR(pathMsg.poses[0].pose.position.x, 1.0, kTolerance);
  EXPECT_NEAR(pathMsg.poses[1].pose.position.x, 4.0, kTolerance);
}

TEST(SerializationTest, ConvertPointCloudToRosPointCloud2PreservesHeader) {
  const auto pointCloud = makePointCloudStamped();

  const auto pointCloudMsg = serialize(pointCloud);

  EXPECT_EQ(pointCloudMsg.header.frame_id, pointCloud.frameId_);
  EXPECT_EQ(rclcpp::Time(pointCloudMsg.header.stamp).nanoseconds(), serialize(pointCloud.stamp_).nanoseconds());
  EXPECT_GT(pointCloudMsg.width, 0U);
}

TEST(SerializationTest, ConvertLatencyMeasurementUsesMilliseconds) {
  slam::LatencyMeasurement event;
  event.identifier_ = "icp";
  event.value_ = std::chrono::milliseconds(25);

  const auto latencyMsg = serialize(event);

  EXPECT_EQ(latencyMsg.identifier, "icp");
  EXPECT_DOUBLE_EQ(latencyMsg.value_ms, 25.0);
}

TEST(SerializationTest, ConvertLatencyAggregateCopiesIdentifierAndEvents) {
  slam::LatencyMeasurement eventA;
  eventA.identifier_ = "a";
  eventA.value_ = std::chrono::milliseconds(10);
  slam::LatencyMeasurement eventB;
  eventB.identifier_ = "b";
  eventB.value_ = std::chrono::milliseconds(30);

  const auto aggregateMsg = serialize("pipeline", std::vector<slam::LatencyMeasurement>{eventA, eventB});

  EXPECT_EQ(aggregateMsg.identifier, "pipeline");
  ASSERT_EQ(aggregateMsg.events.size(), 2U);
  EXPECT_EQ(aggregateMsg.events[0].identifier, "a");
  EXPECT_EQ(aggregateMsg.events[1].identifier, "b");
  EXPECT_DOUBLE_EQ(aggregateMsg.events[0].value_ms, 10.0);
  EXPECT_DOUBLE_EQ(aggregateMsg.events[1].value_ms, 30.0);
}

TEST(SerializationTest, SerializeLocalizationQualityCoversAllValues) {
  EXPECT_EQ(serialize(slam::behavior::LocalizationQuality::kOk).value, slam_ros2_msgs::msg::LocalizationQuality::OK);
  EXPECT_EQ(serialize(slam::behavior::LocalizationQuality::kDegradedScarceFeatures).value,
            slam_ros2_msgs::msg::LocalizationQuality::DEGRADED_SCARCE_FEATURES);
  EXPECT_EQ(serialize(slam::behavior::LocalizationQuality::kDegradedSmallJump).value,
            slam_ros2_msgs::msg::LocalizationQuality::DEGRADED_SMALL_JUMP);
  EXPECT_EQ(serialize(slam::behavior::LocalizationQuality::kRejectedRegistrationDivergence).value,
            slam_ros2_msgs::msg::LocalizationQuality::REJECTED_REGISTRATION_DIVERGENCE);
  EXPECT_EQ(serialize(slam::behavior::LocalizationQuality::kRejectedLargeJump).value,
            slam_ros2_msgs::msg::LocalizationQuality::REJECTED_LARGE_JUMP);
  EXPECT_EQ(serialize(slam::behavior::LocalizationQuality::kRejectedLargeVelocity).value,
            slam_ros2_msgs::msg::LocalizationQuality::REJECTED_LARGE_VELOCITY);
  EXPECT_EQ(serialize(slam::behavior::LocalizationQuality::kRejectedUninitialized).value,
            slam_ros2_msgs::msg::LocalizationQuality::REJECTED_UNINITIALIZED);
}

}  // namespace spatial_atlas::slam::ros2
