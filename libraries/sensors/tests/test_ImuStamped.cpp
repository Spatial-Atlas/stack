#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <numbers>
#include <sstream>

#include <Eigen/Geometry>

#include "sensors/ImuStamped.hpp"

namespace spatial_atlas::sensors {

TimePoint makeTimePoint(const int64_t timestampNanoseconds) {
  return TimePoint(std::chrono::nanoseconds(timestampNanoseconds));
}

ImuStamped makeImuMeasurement(const Quaternion& orientation = Quaternion(ImuStamped::kNaN_, ImuStamped::kNaN_, ImuStamped::kNaN_,
                                                                         ImuStamped::kNaN_)) {
  return ImuStamped(makeTimePoint(42), "imu", Vector3(1.0F, 2.0F, 3.0F), Vector3(4.0F, 5.0F, 6.0F), orientation);
}

TEST(ImuStampedTest, ConstructionStoresProvidedFields) {
  const Quaternion orientation{Eigen::AngleAxis<FloatingPointType>(0.5F, Vector3::UnitX())};
  const ImuStamped imu = makeImuMeasurement(orientation);

  EXPECT_EQ(imu.stamp_, makeTimePoint(42));
  EXPECT_EQ(imu.frameId_, "imu");
  EXPECT_TRUE(imu.acceleration_.isApprox(Vector3(1.0F, 2.0F, 3.0F)));
  EXPECT_TRUE(imu.angularVelocity_.isApprox(Vector3(4.0F, 5.0F, 6.0F)));
  EXPECT_TRUE(imu.orientation_.coeffs().isApprox(orientation.coeffs()));
}

TEST(ImuStampedTest, HasValidOrientationRejectsDefaultAndZeroQuaternions) {
  const ImuStamped defaultOrientationImu = makeImuMeasurement();
  const ImuStamped zeroOrientationImu = makeImuMeasurement(Quaternion(0.0F, 0.0F, 0.0F, 0.0F));

  EXPECT_FALSE(defaultOrientationImu.hasValidOrientation());
  EXPECT_FALSE(zeroOrientationImu.hasValidOrientation());
}

TEST(ImuStampedTest, HasValidOrientationAcceptsFiniteNonZeroQuaternion) {
  const ImuStamped imu{makeImuMeasurement(Quaternion(Eigen::AngleAxis<FloatingPointType>(0.25F, Vector3::UnitY())))};

  EXPECT_TRUE(imu.hasValidOrientation());
}

TEST(ImuStampedTest, MultiplyOnTheLeftRejectsMismatchedChildFrame) {
  ImuStamped imu = makeImuMeasurement(Quaternion::Identity());
  const TransformSe3 transform("base", "other_imu", Vector3(10.0F, 20.0F, 30.0F), Quaternion::Identity());

  EXPECT_FALSE(imu.multiplyOnTheLeft(transform));
  EXPECT_EQ(imu.frameId_, "imu");
  EXPECT_TRUE(imu.acceleration_.isApprox(Vector3(1.0F, 2.0F, 3.0F)));
  EXPECT_TRUE(imu.angularVelocity_.isApprox(Vector3(4.0F, 5.0F, 6.0F)));
  EXPECT_TRUE(imu.orientation_.coeffs().isApprox(Quaternion::Identity().coeffs()));
}

TEST(ImuStampedTest, MultiplyOnTheLeftReturnsTrueWithoutChangesWhenAlreadyInParentFrame) {
  ImuStamped imu(makeTimePoint(42), "base", Vector3(1.0F, 2.0F, 3.0F), Vector3(4.0F, 5.0F, 6.0F), Quaternion::Identity());
  const TransformSe3 transform("base", "base", Vector3::Zero(), Quaternion(Eigen::AngleAxis<FloatingPointType>(0.5F, Vector3::UnitZ())));

  EXPECT_TRUE(imu.multiplyOnTheLeft(transform));
  EXPECT_EQ(imu.frameId_, "base");
  EXPECT_TRUE(imu.acceleration_.isApprox(Vector3(1.0F, 2.0F, 3.0F)));
  EXPECT_TRUE(imu.angularVelocity_.isApprox(Vector3(4.0F, 5.0F, 6.0F)));
  EXPECT_TRUE(imu.orientation_.coeffs().isApprox(Quaternion::Identity().coeffs()));
}

TEST(ImuStampedTest, MultiplyOnTheLeftRotatesVectorsAndOrientationAndUpdatesFrame) {
  const Quaternion initialOrientation{Eigen::AngleAxis<FloatingPointType>(0.5F, Vector3::UnitX())};
  ImuStamped imu = makeImuMeasurement(initialOrientation);
  const Quaternion rotation{Eigen::AngleAxis<FloatingPointType>(1.57079632679F, Vector3::UnitZ())};
  const TransformSe3 transform("base", "imu", Vector3(10.0F, 20.0F, 30.0F), rotation);

  ASSERT_TRUE(imu.multiplyOnTheLeft(transform));

  EXPECT_EQ(imu.frameId_, "base");
  EXPECT_TRUE(imu.acceleration_.isApprox(Vector3(-2.0F, 1.0F, 3.0F), 1e-5F));
  EXPECT_TRUE(imu.angularVelocity_.isApprox(Vector3(-5.0F, 4.0F, 6.0F), 1e-5F));

  const Quaternion expectedOrientation = (rotation.normalized() * initialOrientation).normalized();
  EXPECT_TRUE(imu.orientation_.coeffs().isApprox(expectedOrientation.coeffs(), 1e-5F));
}

TEST(ImuStampedTest, StreamOperatorPrintsKeyFields) {
  const ImuStamped imu = makeImuMeasurement(Quaternion::Identity());
  std::ostringstream stream;

  stream << imu;

  const std::string formatted = stream.str();
  EXPECT_NE(formatted.find("ImuStamped(Stamp:"), std::string::npos);
  EXPECT_NE(formatted.find("Frame ID: imu"), std::string::npos);
  EXPECT_NE(formatted.find("Acceleration: [1 2 3]"), std::string::npos);
  EXPECT_NE(formatted.find("Angular Velocity: [4 5 6]"), std::string::npos);
}

TEST(ImuStampedTest, FindClosestOrInterpolatedImuMeasurementReturnsNulloptForEmptyBuffer) {
  ImuBuffer imuBuffer;

  const auto result = findClosestOrInterpolatedImuMeasurement(imuBuffer, makeTimePoint(10));

  EXPECT_FALSE(result.has_value());
}

TEST(ImuStampedTest, InterpolateImuMeasurementInterpolatesOrientationAndMotionFields) {
  const TimePoint kOlderStamp = makeTimePoint(0);
  const TimePoint kNewerStamp = makeTimePoint(200);
  const TimePoint kTargetStamp = makeTimePoint(100);
  const Vector3 kOlderAcceleration(0.0F, 0.0F, 0.0F);
  const Vector3 kNewerAcceleration(2.0F, 4.0F, 6.0F);
  const Vector3 kOlderAngularVelocity(0.0F, 0.0F, 0.0F);
  const Vector3 kNewerAngularVelocity(2.0F, 2.0F, 2.0F);
  const Quaternion kOlderOrientation = Quaternion::Identity();
  const Quaternion kNewerOrientation{
      Eigen::AngleAxis<FloatingPointType>(static_cast<FloatingPointType>(std::numbers::pi), Vector3::UnitZ())};

  const ImuStamped older(kOlderStamp, "imu", kOlderAcceleration, kOlderAngularVelocity, kOlderOrientation);
  const ImuStamped newer(kNewerStamp, "imu", kNewerAcceleration, kNewerAngularVelocity, kNewerOrientation);
  const auto interpolatedMeasurement = interpolate(older, newer, kTargetStamp);

  EXPECT_EQ(interpolatedMeasurement.stamp_, kTargetStamp);
  EXPECT_EQ(interpolatedMeasurement.frameId_, "imu");
  EXPECT_TRUE(interpolatedMeasurement.acceleration_.isApprox(Vector3(1.0F, 2.0F, 3.0F), 1e-6F));
  EXPECT_TRUE(interpolatedMeasurement.angularVelocity_.isApprox(Vector3(1.0F, 1.0F, 1.0F), 1e-6F));

  const Vector3 rotatedX = interpolatedMeasurement.orientation_.toRotationMatrix() * Vector3::UnitX();
  EXPECT_NEAR(rotatedX.x(), 0.0F, 1e-5F);
  EXPECT_NEAR(std::abs(rotatedX.y()), 1.0F, 1e-5F);
}

TEST(ImuStampedTest, FindClosestOrInterpolatedImuMeasurementReturnsLatestWhenTargetIsNewerThanBuffer) {
  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(ImuStamped(makeTimePoint(100), "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity()));

  const auto result = findClosestOrInterpolatedImuMeasurement(imuBuffer, makeTimePoint(200));

  ASSERT_TRUE(result.has_value());
  EXPECT_TRUE(result->orientation_.coeffs().isApprox(Quaternion::Identity().coeffs()));
}

TEST(ImuStampedTest, FindClosestOrInterpolatedImuMeasurementInterpolatesBetweenMeasurements) {
  ImuBuffer imuBuffer;
  const Quaternion q0 = Quaternion::Identity();
  const Quaternion q1{Eigen::AngleAxis<FloatingPointType>(static_cast<FloatingPointType>(std::numbers::pi), Vector3::UnitZ())};
  imuBuffer.addMeasurement(ImuStamped(makeTimePoint(0), "imu", Vector3::Zero(), Vector3::Zero(), q0));
  imuBuffer.addMeasurement(ImuStamped(makeTimePoint(200), "imu", Vector3::Zero(), Vector3::Zero(), q1));

  const auto result = findClosestOrInterpolatedImuMeasurement(imuBuffer, makeTimePoint(100));

  ASSERT_TRUE(result.has_value());
  const Vector3 rotatedX = result->orientation_.normalized().toRotationMatrix() * Vector3::UnitX();
  EXPECT_NEAR(rotatedX.x(), 0.0F, 1e-5F);
  EXPECT_NEAR(std::abs(rotatedX.y()), 1.0F, 1e-5F);
}

}  // namespace spatial_atlas::sensors
