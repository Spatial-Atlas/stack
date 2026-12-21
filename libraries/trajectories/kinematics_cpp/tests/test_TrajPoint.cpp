#include <gtest/gtest.h>

#include <chrono>
#include <numbers>

#include <logging/typedefs.hpp>

#include "kinematics_cpp/TrajPoint.hpp"

namespace spatial_atlas::kinematics {

constexpr FloatingPointType kTolerance{1e-5F};
const Vector3 kInitialTranslation{1.0F, 0.0F, 0.0F};
const Vector3 kInitialLinearVelocity{1.0F, 0.0F, 0.0F};
const Vector3 kInitialAngularVelocity{0.0F, 1.0F, 0.0F};
const Vector3 kTransformTranslation{10.0F, 0.0F, 0.0F};
const Vector3 kExpectedTranslationAfterTransform{10.0F, 1.0F, 0.0F};
const Vector3 kExpectedLinearVelocityAfterTransform{0.0F, 1.0F, 0.0F};
const Vector3 kExpectedAngularVelocityAfterTransform{-1.0F, 0.0F, 0.0F};

TEST(TrajPointTest, Construction) {
  const std::string parentFrameId{"odom"};
  const std::string childFrameId{"robot"};
  const logging::TimePoint now{logging::Clock::now()};
  TrajPoint trajPoint(now, parentFrameId, childFrameId);
  EXPECT_EQ(trajPoint.parentFrameId_, parentFrameId);
  EXPECT_EQ(trajPoint.childFrameId_, childFrameId);
  EXPECT_EQ(trajPoint.stamp_, now);
  EXPECT_EQ(trajPoint.translation_, Vector3::Zero());
  EXPECT_EQ(trajPoint.rotation_, Quaternion::Identity());
  EXPECT_EQ(trajPoint.linearVelocity_, Vector3::Zero());
  EXPECT_EQ(trajPoint.angularVelocity_, Vector3::Zero());
}

TEST(TrajPointTest, MultiplyOnTheLeftRejectsMismatchedFrames) {
  const Vector3 kTranslation{1.0F, 2.0F, 3.0F};
  const Vector3 kLinearVelocity{4.0F, 5.0F, 6.0F};
  const Vector3 kAngularVelocity{0.1F, 0.2F, 0.3F};
  TrajPoint trajPoint(logging::Clock::now(), "map", "base", kTranslation, Quaternion::Identity(), kLinearVelocity, kAngularVelocity);
  const TransformSe3 transform("odom", "other", Vector3::Zero(), Quaternion::Identity());

  EXPECT_FALSE(trajPoint.multiplyOnTheLeft(transform));
  EXPECT_EQ(trajPoint.parentFrameId_, "map");
  EXPECT_TRUE(trajPoint.translation_.isApprox(kTranslation));
  EXPECT_TRUE(trajPoint.linearVelocity_.isApprox(kLinearVelocity));
}

TEST(TrajPointTest, MultiplyOnTheLeftTransformsPoseAndVelocities) {
  const FloatingPointType kRotationAngleRad{static_cast<FloatingPointType>(std::numbers::pi_v<double> / 2.0)};
  TrajPoint trajPoint(logging::Clock::now(), "map", "base", kInitialTranslation, Quaternion::Identity(), kInitialLinearVelocity,
                      kInitialAngularVelocity);
  const Quaternion rotation{Eigen::AngleAxis<FloatingPointType>(kRotationAngleRad, Vector3::UnitZ())};
  const TransformSe3 transform("odom", "map", kTransformTranslation, rotation);

  ASSERT_TRUE(trajPoint.multiplyOnTheLeft(transform));

  EXPECT_EQ(trajPoint.parentFrameId_, "odom");
  EXPECT_EQ(trajPoint.childFrameId_, "base");
  EXPECT_TRUE(trajPoint.translation_.isApprox(kExpectedTranslationAfterTransform, kTolerance));
  EXPECT_TRUE(trajPoint.rotation_.coeffs().isApprox(rotation.normalized().coeffs(), kTolerance));
  EXPECT_TRUE(trajPoint.linearVelocity_.isApprox(kExpectedLinearVelocityAfterTransform, kTolerance));
  EXPECT_TRUE(trajPoint.angularVelocity_.isApprox(kExpectedAngularVelocityAfterTransform, kTolerance));
}

TEST(TrajPointTest, ComputeVelocitiesAgainstOlderSampleUpdatesLinearAndAngularVelocities) {
  const TimePoint kOlderStamp{logging::Clock::time_point(std::chrono::seconds(10))};
  const TimePoint kNewerStamp{logging::Clock::time_point(std::chrono::seconds(12))};
  TrajPoint older(kOlderStamp, "map", "base", Vector3(1.0F, 2.0F, 3.0F), Quaternion::Identity());
  const Quaternion kNewerRotation{Eigen::AngleAxis<FloatingPointType>(1.0F, Vector3::UnitZ())};
  TrajPoint newer(kNewerStamp, "map", "base", Vector3(5.0F, 8.0F, 7.0F), kNewerRotation);

  ASSERT_TRUE(newer.computeVelocitiesAgainstOlderSample(older));

  EXPECT_TRUE(newer.linearVelocity_.isApprox(Vector3(2.0F, 3.0F, 2.0F), kTolerance));
  EXPECT_TRUE(newer.angularVelocity_.isApprox(Vector3(0.0F, 0.0F, 0.5F), kTolerance));
}

TEST(TrajPointTest, ComputeVelocitiesAgainstOlderSampleReturnsFalseWhenDtIsNotPositive) {
  const TimePoint kStamp{logging::Clock::time_point(std::chrono::seconds(10))};
  TrajPoint older(kStamp, "map", "base", Vector3::Zero(), Quaternion::Identity(), Vector3(1.0F, 2.0F, 3.0F), Vector3(0.1F, 0.2F, 0.3F));
  TrajPoint newer(kStamp, "map", "base", Vector3(1.0F, 1.0F, 1.0F), Quaternion::Identity(), Vector3(4.0F, 5.0F, 6.0F),
                  Vector3(0.4F, 0.5F, 0.6F));

  EXPECT_FALSE(newer.computeVelocitiesAgainstOlderSample(older));
  EXPECT_TRUE(newer.linearVelocity_.isApprox(Vector3(4.0F, 5.0F, 6.0F)));
  EXPECT_TRUE(newer.angularVelocity_.isApprox(Vector3(0.4F, 0.5F, 0.6F)));
}

}  // namespace spatial_atlas::kinematics
