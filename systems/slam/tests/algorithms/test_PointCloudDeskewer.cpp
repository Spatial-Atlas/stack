#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <numbers>
#include <string>

#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/navigation/NavState.h>

#include "slam/algorithms/PointCloudDeskewer.hpp"

namespace spatial_atlas::slam::algorithms {

TimePoint makeTimePointFromSeconds(const int64_t seconds) {
  return TimePoint(std::chrono::seconds(seconds));
}

PointCloudStamped makePointCloudWithTimeDescriptor(const TimePoint& stamp, const std::string& descriptorName = "time") {
  Pm::Matrix features(4, 2);
  features << 1.0F, 0.0F,  // x
      0.0F, 1.0F,          // y
      0.0F, 0.0F,          // z
      1.0F, 1.0F;          // pad

  DataPoints::Labels featureLabels;
  featureLabels.emplace_back("x", 1U);
  featureLabels.emplace_back("y", 1U);
  featureLabels.emplace_back("z", 1U);
  featureLabels.emplace_back("pad", 1U);
  DataPoints cloud(features, featureLabels);

  Pm::Matrix timeDescriptor(1, 2);
  timeDescriptor << 0.0F, 1.0F;
  cloud.addDescriptor(descriptorName, timeDescriptor);

  return PointCloudStamped(stamp, "base", std::move(cloud));
}

PointCloudStamped makeUnsortedPointCloudWithTimeDescriptor(const TimePoint& stamp, const std::string& descriptorName = "time") {
  Pm::Matrix features(4, 2);
  features << 10.0F, 20.0F,  // x
      1.0F, 2.0F,            // y
      0.0F, 0.0F,            // z
      1.0F, 1.0F;            // pad

  DataPoints::Labels featureLabels;
  featureLabels.emplace_back("x", 1U);
  featureLabels.emplace_back("y", 1U);
  featureLabels.emplace_back("z", 1U);
  featureLabels.emplace_back("pad", 1U);
  DataPoints cloud(features, featureLabels);

  Pm::Matrix timeDescriptor(1, 2);
  timeDescriptor << 1.0F, 0.0F;
  cloud.addDescriptor(descriptorName, timeDescriptor);

  return PointCloudStamped(stamp, "base", std::move(cloud));
}

PointCloudStamped makeEmptyPointCloudWithTimeDescriptor(const TimePoint& stamp, const std::string& descriptorName = "time") {
  Pm::Matrix features(4, 0);

  DataPoints::Labels featureLabels;
  featureLabels.emplace_back("x", 1U);
  featureLabels.emplace_back("y", 1U);
  featureLabels.emplace_back("z", 1U);
  featureLabels.emplace_back("pad", 1U);
  DataPoints cloud(features, featureLabels);

  Pm::Matrix timeDescriptor(1, 0);
  cloud.addDescriptor(descriptorName, timeDescriptor);

  return PointCloudStamped(stamp, "base", std::move(cloud));
}

gtsam::NavState convertTrajPointToGtsamNavState(const TrajPoint& trajPoint) {
  const gtsam::Pose3 pose(gtsam::Quaternion(trajPoint.rotation_.normalized().cast<double>()),
                          gtsam::Point3(trajPoint.translation_.cast<double>()));
  const gtsam::Velocity3 velocity(trajPoint.linearVelocity_.cast<double>());
  return gtsam::NavState(pose, velocity);
}

TrajPoint propagateWithGtsamReference(const TrajPoint& startState, const TimePoint& targetStamp, const ImuStamped& imuAtStart) {
  // TODO(imu): Move this reference to realistic gravity once test IMU samples are physically consistent.
  // Recommendation: configure matching gravity in both GTSAM and ImuForwardIntegrator, and generate synthetic
  // specific force with a_measured = -R^T * g_world for stationary-motion scenarios.
  auto params = gtsam::PreintegrationParams::MakeSharedU(0.0);
  params->accelerometerCovariance = gtsam::I_3x3 * 1e-6;
  params->gyroscopeCovariance = gtsam::I_3x3 * 1e-6;
  params->integrationCovariance = gtsam::I_3x3 * 1e-8;
  params->omegaCoriolis = gtsam::Vector3::Zero();

  const gtsam::imuBias::ConstantBias bias(startState.accelerometerBias_.cast<double>(), startState.gyroscopeBias_.cast<double>());
  gtsam::PreintegratedImuMeasurements preintegrator(params, bias);
  const double dtSeconds = std::chrono::duration<double>(targetStamp - startState.stamp_).count();
  preintegrator.integrateMeasurement(imuAtStart.acceleration_.cast<double>(), imuAtStart.angularVelocity_.cast<double>(), dtSeconds);
  const gtsam::NavState predictedState = preintegrator.predict(convertTrajPointToGtsamNavState(startState), bias);

  TrajPoint predicted = startState;
  predicted.stamp_ = targetStamp;
  predicted.rotation_ = predictedState.pose().rotation().toQuaternion().normalized().cast<FloatingPointType>();
  predicted.translation_ = predictedState.pose().translation().cast<FloatingPointType>();
  predicted.linearVelocity_ = predictedState.v().cast<FloatingPointType>();
  predicted.angularVelocity_ = imuAtStart.angularVelocity_;
  return predicted;
}

TEST(PointCloudDeskewerTest, SortPointCloudByTimeDescriptorInPlaceReordersColumns) {
  PointCloudDeskewer point_cloud_deskewing;
  PointCloudDeskewer::Parameters parameters;
  parameters.timeDescriptorName_ = "capture_time";
  ASSERT_TRUE(point_cloud_deskewing.configure(parameters, ImuForwardIntegrator::Parameters{}));

  PointCloudStamped pointCloud = makeUnsortedPointCloudWithTimeDescriptor(makeTimePointFromSeconds(1), parameters.timeDescriptorName_);
  point_cloud_deskewing.sortPointCloudByTimeInPlace(pointCloud);

  const auto descriptorView = pointCloud.points_.getDescriptorViewByName(parameters.timeDescriptorName_);
  EXPECT_FLOAT_EQ(descriptorView(0, 0), 0.0F);
  EXPECT_FLOAT_EQ(descriptorView(0, 1), 1.0F);

  const auto features = pointCloud.points_.features.topRows(2);
  EXPECT_FLOAT_EQ(features(0, 0), 20.0F);
  EXPECT_FLOAT_EQ(features(1, 0), 2.0F);
  EXPECT_FLOAT_EQ(features(0, 1), 10.0F);
  EXPECT_FLOAT_EQ(features(1, 1), 1.0F);
}

TEST(PointCloudDeskewerTest, DeskewMatchesGtsamReferenceForConstantYawRate) {
  PointCloudDeskewer point_cloud_deskewing;
  PointCloudDeskewer::Parameters parameters;
  parameters.anchorTime_ = PointCloudDeskewer::AnchorTime::kStartScan;
  parameters.timeDescriptorName_ = "relative_capture_time";
  ASSERT_TRUE(point_cloud_deskewing.configure(parameters, ImuForwardIntegrator::Parameters{}));

  const TimePoint scanStart = makeTimePointFromSeconds(10);
  PointCloudStamped pointCloud = makePointCloudWithTimeDescriptor(scanStart, parameters.timeDescriptorName_);

  ImuBuffer imuBuffer;
  const FloatingPointType yawRate = static_cast<FloatingPointType>(std::numbers::pi_v<double> * 0.5);  // 90deg/s
  const ImuStamped imu0(scanStart, "base", Vector3::Zero(), Vector3(0.0F, 0.0F, yawRate));
  imuBuffer.addMeasurement(imu0);
  imuBuffer.addMeasurement(ImuStamped(scanStart + std::chrono::seconds(1), "base", Vector3::Zero(), Vector3(0.0F, 0.0F, yawRate)));

  const auto imuPropagatedTrajectory = point_cloud_deskewing.deskewInPlace(imuBuffer, pointCloud);
  ASSERT_TRUE(imuPropagatedTrajectory.has_value());

  const TrajPoint startState(scanStart, "base", "base");
  const TrajPoint expectedEndState = propagateWithGtsamReference(startState, scanStart + std::chrono::seconds(1), imu0);
  const Vector3 expectedPoint0(1.0F, 0.0F, 0.0F);
  const Vector3 expectedPoint1 = expectedEndState.rotation_.toRotationMatrix() * Vector3(0.0F, 1.0F, 0.0F) + expectedEndState.translation_;

  const auto features = pointCloud.points_.features.topRows(3);
  EXPECT_NEAR(features(0, 0), expectedPoint0.x(), 5e-3F);
  EXPECT_NEAR(features(1, 0), expectedPoint0.y(), 5e-3F);
  EXPECT_NEAR(features(2, 0), expectedPoint0.z(), 5e-3F);
  EXPECT_NEAR(features(0, 1), expectedPoint1.x(), 5e-3F);
  EXPECT_NEAR(features(1, 1), expectedPoint1.y(), 5e-3F);
  EXPECT_NEAR(features(2, 1), expectedPoint1.z(), 5e-3F);
}

TEST(PointCloudDeskewerTest, MissingTimeDescriptorReturnsFalseAndLeavesCloudUnchanged) {
  PointCloudDeskewer point_cloud_deskewing;
  PointCloudDeskewer::Parameters parameters;
  parameters.timeDescriptorName_ = "missing_time_descriptor";
  ASSERT_TRUE(point_cloud_deskewing.configure(parameters, ImuForwardIntegrator::Parameters{}));

  const TimePoint stamp = makeTimePointFromSeconds(5);
  Pm::Matrix features(4, 2);
  features << 1.0F, 2.0F,  // x
      3.0F, 4.0F,          // y
      5.0F, 6.0F,          // z
      1.0F, 1.0F;          // pad

  DataPoints::Labels featureLabels;
  featureLabels.emplace_back("x", 1U);
  featureLabels.emplace_back("y", 1U);
  featureLabels.emplace_back("z", 1U);
  featureLabels.emplace_back("pad", 1U);
  PointCloudStamped pointCloud(stamp, "base", DataPoints(features, featureLabels));
  const Pm::Matrix before = pointCloud.points_.features;

  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(ImuStamped(stamp, "base", Vector3::Zero(), Vector3::Zero()));
  imuBuffer.addMeasurement(ImuStamped(stamp + std::chrono::seconds(1), "base", Vector3::Zero(), Vector3::Zero()));

  const auto imuPropagatedTrajectory = point_cloud_deskewing.deskewInPlace(imuBuffer, pointCloud);
  ASSERT_FALSE(imuPropagatedTrajectory.has_value());
  EXPECT_TRUE(pointCloud.points_.features.isApprox(before));
}

TEST(PointCloudDeskewerTest, ZeroAngularVelocityDoesNotProduceInvalidValues) {
  PointCloudDeskewer point_cloud_deskewing;
  PointCloudDeskewer::Parameters parameters;
  parameters.anchorTime_ = PointCloudDeskewer::AnchorTime::kEndScan;
  parameters.timeDescriptorName_ = "relative_capture_time";
  ASSERT_TRUE(point_cloud_deskewing.configure(parameters, ImuForwardIntegrator::Parameters{}));

  const TimePoint scanStart = makeTimePointFromSeconds(20);
  PointCloudStamped pointCloud = makePointCloudWithTimeDescriptor(scanStart, parameters.timeDescriptorName_);

  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(ImuStamped(scanStart - std::chrono::seconds(1), "base", Vector3::Zero(), Vector3::Zero()));
  imuBuffer.addMeasurement(ImuStamped(scanStart, "base", Vector3::Zero(), Vector3::Zero()));

  const auto imuPropagatedTrajectory = point_cloud_deskewing.deskewInPlace(imuBuffer, pointCloud);
  ASSERT_TRUE(imuPropagatedTrajectory.has_value());

  const auto features = pointCloud.points_.features.topRows(3);
  for (DataPoints::Index col = 0; col < features.cols(); ++col) {
    EXPECT_TRUE(std::isfinite(features(0, col)));
    EXPECT_TRUE(std::isfinite(features(1, col)));
    EXPECT_TRUE(std::isfinite(features(2, col)));
  }
}

TEST(PointCloudDeskewerTest, DeskewSingleIntervalMatchesGtsamReference) {
  PointCloudDeskewer deskewer;
  PointCloudDeskewer::Parameters parameters;
  parameters.anchorTime_ = PointCloudDeskewer::AnchorTime::kStartScan;
  parameters.timeDescriptorName_ = "relative_capture_time";
  ASSERT_TRUE(deskewer.configure(parameters, ImuForwardIntegrator::Parameters{}));

  const TimePoint scanStart = makeTimePointFromSeconds(100);
  PointCloudStamped pointCloud = makePointCloudWithTimeDescriptor(scanStart, parameters.timeDescriptorName_);

  ImuBuffer imuBuffer;
  const Vector3 angularVelocity(0.0F, 0.0F, 1.0F);
  const Vector3 acceleration(2.0F, 0.0F, 0.0F);
  const ImuStamped imu0(scanStart, "base", acceleration, angularVelocity);
  const ImuStamped imu1(scanStart + std::chrono::seconds(1), "base", acceleration, angularVelocity);
  imuBuffer.addMeasurement(imu0);
  imuBuffer.addMeasurement(imu1);

  const auto trajectory = deskewer.deskewInPlace(imuBuffer, pointCloud);
  ASSERT_TRUE(trajectory.has_value());
  ASSERT_FALSE(trajectory->empty());

  const TrajPoint startState(scanStart, "base", "base");
  const TrajPoint expectedPointAtEnd = propagateWithGtsamReference(startState, scanStart + std::chrono::seconds(1), imu0);
  const Vector3 rawPointAtEnd(0.0F, 1.0F, 0.0F);
  const Vector3 expectedDeskewedPoint = expectedPointAtEnd.rotation_.toRotationMatrix() * rawPointAtEnd + expectedPointAtEnd.translation_;

  const auto features = pointCloud.points_.features.topRows(3);
  EXPECT_NEAR(features(0, 1), expectedDeskewedPoint.x(), 1e-3F);
  EXPECT_NEAR(features(1, 1), expectedDeskewedPoint.y(), 1e-3F);
  EXPECT_NEAR(features(2, 1), expectedDeskewedPoint.z(), 1e-3F);
}

TEST(PointCloudDeskewerTest, EmptyPointCloudReturnsNullopt) {
  PointCloudDeskewer deskewer;
  PointCloudDeskewer::Parameters parameters;
  parameters.timeDescriptorName_ = "relative_capture_time";
  ASSERT_TRUE(deskewer.configure(parameters, ImuForwardIntegrator::Parameters{}));

  const TimePoint scanStart = makeTimePointFromSeconds(50);
  PointCloudStamped pointCloud = makeEmptyPointCloudWithTimeDescriptor(scanStart, parameters.timeDescriptorName_);

  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(ImuStamped(scanStart, "base", Vector3::Zero(), Vector3::Zero()));
  imuBuffer.addMeasurement(ImuStamped(scanStart + std::chrono::seconds(1), "base", Vector3::Zero(), Vector3::Zero()));

  const auto trajectory = deskewer.deskewInPlace(imuBuffer, pointCloud);
  EXPECT_FALSE(trajectory.has_value());
}

TEST(PointCloudDeskewerTest, MissingLeftBracketImuUsesFirstInRangeMeasurement) {
  PointCloudDeskewer deskewer;
  PointCloudDeskewer::Parameters parameters;
  parameters.anchorTime_ = PointCloudDeskewer::AnchorTime::kStartScan;
  parameters.timeDescriptorName_ = "relative_capture_time";
  ASSERT_TRUE(deskewer.configure(parameters, ImuForwardIntegrator::Parameters{}));

  const TimePoint scanStart = makeTimePointFromSeconds(60);
  PointCloudStamped pointCloud = makePointCloudWithTimeDescriptor(scanStart, parameters.timeDescriptorName_);

  ImuBuffer imuBuffer;
  const FloatingPointType yawRateRadPerSec = 1.0F;
  imuBuffer.addMeasurement(
      ImuStamped(scanStart + std::chrono::milliseconds(100), "base", Vector3::Zero(), Vector3(0.0F, 0.0F, yawRateRadPerSec)));
  imuBuffer.addMeasurement(
      ImuStamped(scanStart + std::chrono::milliseconds(1200), "base", Vector3::Zero(), Vector3(0.0F, 0.0F, yawRateRadPerSec)));

  const auto trajectory = deskewer.deskewInPlace(imuBuffer, pointCloud);
  ASSERT_TRUE(trajectory.has_value());
  ASSERT_FALSE(trajectory->empty());

  const FloatingPointType expectedAngleRad = 0.9F * yawRateRadPerSec;  // Integration starts at t=0.1s.
  const Vector3 expectedPointAtScanEnd(-std::sin(expectedAngleRad), std::cos(expectedAngleRad), 0.0F);
  const auto features = pointCloud.points_.features.topRows(3);
  EXPECT_FLOAT_EQ(features(0, 0), 1.0F);
  EXPECT_FLOAT_EQ(features(1, 0), 0.0F);
  EXPECT_FLOAT_EQ(features(2, 0), 0.0F);
  EXPECT_NEAR(features(0, 1), expectedPointAtScanEnd.x(), 5e-3F);
  EXPECT_NEAR(features(1, 1), expectedPointAtScanEnd.y(), 5e-3F);
  EXPECT_NEAR(features(2, 1), expectedPointAtScanEnd.z(), 5e-3F);
}

TEST(PointCloudDeskewerTest, ExtrapolatesTailWithoutRightBracketMeasurement) {
  PointCloudDeskewer deskewer;
  PointCloudDeskewer::Parameters parameters;
  parameters.anchorTime_ = PointCloudDeskewer::AnchorTime::kStartScan;
  parameters.timeDescriptorName_ = "relative_capture_time";
  ASSERT_TRUE(deskewer.configure(parameters, ImuForwardIntegrator::Parameters{}));

  const TimePoint scanStart = makeTimePointFromSeconds(70);
  PointCloudStamped pointCloud = makePointCloudWithTimeDescriptor(scanStart, parameters.timeDescriptorName_);

  ImuBuffer imuBuffer;
  const FloatingPointType yawRateRadPerSec = 1.0F;
  imuBuffer.addMeasurement(ImuStamped(scanStart, "base", Vector3::Zero(), Vector3(0.0F, 0.0F, yawRateRadPerSec)));
  imuBuffer.addMeasurement(
      ImuStamped(scanStart + std::chrono::milliseconds(500), "base", Vector3::Zero(), Vector3(0.0F, 0.0F, yawRateRadPerSec)));

  const auto trajectory = deskewer.deskewInPlace(imuBuffer, pointCloud);
  ASSERT_TRUE(trajectory.has_value());
  ASSERT_FALSE(trajectory->empty());
  EXPECT_EQ(trajectory->points().back().stamp_, scanStart + std::chrono::seconds(1));

  const FloatingPointType expectedAngleRad = yawRateRadPerSec;
  const Vector3 expectedPointAtScanEnd(-std::sin(expectedAngleRad), std::cos(expectedAngleRad), 0.0F);
  const auto features = pointCloud.points_.features.topRows(3);
  EXPECT_NEAR(features(0, 1), expectedPointAtScanEnd.x(), 5e-3F);
  EXPECT_NEAR(features(1, 1), expectedPointAtScanEnd.y(), 5e-3F);
  EXPECT_NEAR(features(2, 1), expectedPointAtScanEnd.z(), 5e-3F);
}

}  // namespace spatial_atlas::slam::algorithms
