#include <gtest/gtest.h>

#include <numbers>

#include <sensors/GnssEnuStamped.hpp>
#include <sensors/ImuStamped.hpp>

namespace spatial_atlas::sensors {

TEST(ImuStampedTest, MultiplyOnTheLeftRotatesVectorsAndUpdatesFrame) {
  ImuStamped imuMeasurement(TimePoint{}, "imu", Vector3(1.0F, 0.0F, 0.0F), Vector3(0.0F, 1.0F, 0.0F), Quaternion::Identity());
  const Quaternion rotation(Eigen::AngleAxisf(static_cast<float>(std::numbers::pi_v<double> / 2.0), Vector3::UnitZ()));
  const TransformSe3 T_estimation_imu("estimation", "imu", Vector3::Zero(), rotation);

  ASSERT_TRUE(imuMeasurement.multiplyOnTheLeft(T_estimation_imu));
  EXPECT_EQ(imuMeasurement.frameId_, "estimation");
  EXPECT_NEAR(imuMeasurement.acceleration_.x(), 0.0F, 1e-5F);
  EXPECT_NEAR(imuMeasurement.acceleration_.y(), 1.0F, 1e-5F);
  EXPECT_NEAR(imuMeasurement.angularVelocity_.x(), -1.0F, 1e-5F);
  EXPECT_NEAR(imuMeasurement.angularVelocity_.y(), 0.0F, 1e-5F);
  EXPECT_NEAR(imuMeasurement.orientation_.w(), rotation.w(), 1e-5F);
  EXPECT_NEAR(imuMeasurement.orientation_.x(), rotation.x(), 1e-5F);
  EXPECT_NEAR(imuMeasurement.orientation_.y(), rotation.y(), 1e-5F);
  EXPECT_NEAR(imuMeasurement.orientation_.z(), rotation.z(), 1e-5F);
}

TEST(ImuStampedTest, MultiplyOnTheLeftRejectsMismatchedFrame) {
  ImuStamped imuMeasurement(TimePoint{}, "imu", Vector3::Zero(), Vector3::Zero());
  const TransformSe3 T_estimation_base("estimation", "base", Vector3::Zero(), Quaternion::Identity());

  EXPECT_FALSE(imuMeasurement.multiplyOnTheLeft(T_estimation_base));
}

TEST(ImuStampedTest, OrientationIsNotAvailableByDefault) {
  const ImuStamped imuMeasurement(TimePoint{}, "imu", Vector3::Zero(), Vector3::Zero());
  EXPECT_FALSE(imuMeasurement.hasValidOrientation());
}

}  // namespace spatial_atlas::sensors
