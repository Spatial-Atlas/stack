#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <vector>

#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/navigation/NavState.h>

#include "slam/algorithms/ImuForwardIntegrator.hpp"

namespace spatial_atlas::slam::algorithms {

TimePoint makeTimeFromSeconds(const double seconds) {
  const auto duration = std::chrono::duration<double>(seconds);
  return TimePoint(std::chrono::duration_cast<std::chrono::nanoseconds>(duration));
}

gtsam::NavState convertTrajPointToGtsamNavState(const TrajPoint& trajPoint) {
  const gtsam::Pose3 pose(gtsam::Quaternion(trajPoint.rotation_.normalized().cast<double>()),
                          gtsam::Point3(trajPoint.translation_.cast<double>()));
  const gtsam::Velocity3 velocity(trajPoint.linearVelocity_.cast<double>());
  return gtsam::NavState(pose, velocity);
}

ImuStamped interpolateImu(const ImuStamped& older, const ImuStamped& newer, const TimePoint& stamp) {
  const FloatingPointType dt = std::chrono::duration<FloatingPointType>(newer.stamp_ - older.stamp_).count();
  if (dt <= 0.0F) {
    return older;
  }
  const FloatingPointType alpha = std::clamp(std::chrono::duration<FloatingPointType>(stamp - older.stamp_).count() / dt, 0.0F, 1.0F);
  const Vector3 acc = older.acceleration_ + alpha * (newer.acceleration_ - older.acceleration_);
  const Vector3 gyro = older.angularVelocity_ + alpha * (newer.angularVelocity_ - older.angularVelocity_);
  return ImuStamped(stamp, older.frameId_, acc, gyro, older.orientation_);
}

std::optional<ImuStamped> interpolateAtStamp(const ImuBuffer::DataVector& measurements, const TimePoint& stamp) {
  for (std::size_t i = 0; i < measurements.size(); ++i) {
    if (measurements[i].stamp_ == stamp) {
      return measurements[i];
    }
  }
  for (std::size_t i = 1; i < measurements.size(); ++i) {
    if (measurements[i - 1U].stamp_ < stamp && stamp < measurements[i].stamp_) {
      return interpolateImu(measurements[i - 1U], measurements[i], stamp);
    }
  }
  return std::nullopt;
}

std::optional<TrajPoint> propagateWithGtsamReference(const TrajPoint& startTrajPoint, const TimePoint& targetStamp,
                                                     const ImuBuffer& imuBuffer,
                                                     const sensors::ImuConfig::GravityDirection gravityDirection,
                                                     const FloatingPointType gravityMagnitude) {
  if (targetStamp <= startTrajPoint.stamp_) {
    return std::nullopt;
  }

  const auto inRange = imuBuffer.findMeasurementsInRange(startTrajPoint.stamp_, targetStamp, ImuBuffer::BoundaryPolicy::kWithBothBrackets);
  if (inRange.empty()) {
    return std::nullopt;
  }

  const auto startMeasurement = interpolateAtStamp(inRange, startTrajPoint.stamp_);
  const auto targetMeasurement = interpolateAtStamp(inRange, targetStamp);
  if (!startMeasurement.has_value() || !targetMeasurement.has_value()) {
    return std::nullopt;
  }

  ImuBuffer::DataVector knots;
  knots.reserve(inRange.size() + 2U);
  knots.push_back(startMeasurement.value());
  for (const auto& measurement : inRange) {
    if (startTrajPoint.stamp_ < measurement.stamp_ && measurement.stamp_ < targetStamp) {
      knots.push_back(measurement);
    }
  }
  knots.push_back(targetMeasurement.value());
  std::sort(knots.begin(), knots.end(), [](const ImuStamped& lhs, const ImuStamped& rhs) { return lhs.stamp_ < rhs.stamp_; });

  boost::shared_ptr<gtsam::PreintegrationParams> params =
      (gravityDirection == sensors::ImuConfig::GravityDirection::kDown)
          ? gtsam::PreintegrationParams::MakeSharedD(static_cast<double>(gravityMagnitude))
          : gtsam::PreintegrationParams::MakeSharedU(static_cast<double>(gravityMagnitude));
  params->accelerometerCovariance = gtsam::I_3x3 * 1e-6;
  params->gyroscopeCovariance = gtsam::I_3x3 * 1e-6;
  params->integrationCovariance = gtsam::I_3x3 * 1e-8;
  params->omegaCoriolis = gtsam::Vector3::Zero();

  const gtsam::imuBias::ConstantBias bias(startTrajPoint.accelerometerBias_.cast<double>(), startTrajPoint.gyroscopeBias_.cast<double>());
  gtsam::PreintegratedImuMeasurements preintegrator(params, bias);
  for (std::size_t i = 0; i + 1U < knots.size(); ++i) {
    const FloatingPointType dt = std::chrono::duration<FloatingPointType>(knots[i + 1U].stamp_ - knots[i].stamp_).count();
    if (dt <= 0.0F) {
      continue;
    }
    preintegrator.integrateMeasurement(knots[i].acceleration_.cast<double>(), knots[i].angularVelocity_.cast<double>(),
                                       static_cast<double>(dt));
  }

  const gtsam::NavState predicted = preintegrator.predict(convertTrajPointToGtsamNavState(startTrajPoint), bias);
  TrajPoint out = startTrajPoint;
  out.stamp_ = targetStamp;
  out.translation_ = predicted.pose().translation().cast<FloatingPointType>();
  out.rotation_ = predicted.pose().rotation().toQuaternion().normalized().cast<FloatingPointType>();
  out.linearVelocity_ = predicted.v().cast<FloatingPointType>();
  out.angularVelocity_ = targetMeasurement->angularVelocity_;
  return out;
}

void expectTrajPointNear(const TrajPoint& expected, const TrajPoint& actual, const FloatingPointType translationTolerance,
                         const FloatingPointType velocityTolerance, const FloatingPointType rotationToleranceRad) {
  EXPECT_TRUE(actual.translation_.isApprox(expected.translation_, translationTolerance));
  EXPECT_TRUE(actual.linearVelocity_.isApprox(expected.linearVelocity_, velocityTolerance));
  const Quaternion delta = (expected.rotation_.normalized().inverse() * actual.rotation_.normalized()).normalized();
  EXPECT_LE(AngleAxis(delta).angle(), rotationToleranceRad);
}

TEST(ImuForwardIntegratorTest, MatchesGtsamForConstantYawRate) {
  ImuForwardIntegrator integrator;
  ImuForwardIntegrator::Parameters parameters;
  parameters.gravityMagnitude_ = 0.0F;
  parameters.minNumberOfIntegratedMeasurements_ = 1U;
  ASSERT_TRUE(integrator.configure(parameters));

  const TimePoint t0 = makeTimeFromSeconds(0.0);
  const TimePoint t1 = makeTimeFromSeconds(1.0);
  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(ImuStamped(t0, "base", Vector3::Zero(), Vector3(0.0F, 0.0F, 0.8F)));
  imuBuffer.addMeasurement(ImuStamped(t1, "base", Vector3::Zero(), Vector3(0.0F, 0.0F, 0.8F)));

  const TrajPoint start(t0, "map", "base");
  const auto propagated = integrator.propagate(start, t1, imuBuffer);
  const auto reference = propagateWithGtsamReference(start, t1, imuBuffer, parameters.gravityDirection_, parameters.gravityMagnitude_);

  ASSERT_TRUE(propagated.has_value());
  ASSERT_TRUE(reference.has_value());
  expectTrajPointNear(reference.value(), propagated.value(), 1e-4F, 1e-4F, 1e-4F);
}

TEST(ImuForwardIntegratorTest, MatchesGtsamForConstantAccelerationAndInitialVelocity) {
  ImuForwardIntegrator integrator;
  ImuForwardIntegrator::Parameters parameters;
  parameters.gravityMagnitude_ = 0.0F;
  ASSERT_TRUE(integrator.configure(parameters));

  const TimePoint t0 = makeTimeFromSeconds(0.0);
  const TimePoint t1 = makeTimeFromSeconds(2.0);
  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(ImuStamped(t0, "base", Vector3(1.5F, -0.2F, 0.3F), Vector3::Zero()));
  imuBuffer.addMeasurement(ImuStamped(t1, "base", Vector3(1.5F, -0.2F, 0.3F), Vector3::Zero()));

  const TrajPoint start(t0, "map", "base", Vector3(1.0F, 2.0F, 3.0F), Quaternion::Identity(), Vector3(0.5F, -0.4F, 0.1F));
  const auto propagated = integrator.propagate(start, t1, imuBuffer);
  const auto reference = propagateWithGtsamReference(start, t1, imuBuffer, parameters.gravityDirection_, parameters.gravityMagnitude_);

  ASSERT_TRUE(propagated.has_value());
  ASSERT_TRUE(reference.has_value());
  expectTrajPointNear(reference.value(), propagated.value(), 2e-4F, 2e-4F, 1e-4F);
}

TEST(ImuForwardIntegratorTest, MatchesGtsamForMixedMotionAndNonUniformTimeSteps) {
  ImuForwardIntegrator integrator;
  ImuForwardIntegrator::Parameters parameters;
  parameters.gravityMagnitude_ = 0.0F;
  ASSERT_TRUE(integrator.configure(parameters));

  const TimePoint t0 = makeTimeFromSeconds(0.0);
  const TimePoint t01 = makeTimeFromSeconds(0.1);
  const TimePoint t037 = makeTimeFromSeconds(0.37);
  const TimePoint t08 = makeTimeFromSeconds(0.8);
  const TimePoint t12 = makeTimeFromSeconds(1.2);

  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(ImuStamped(t0, "base", Vector3(0.1F, -0.2F, 0.3F), Vector3(0.2F, 0.0F, 0.1F)));
  imuBuffer.addMeasurement(ImuStamped(t01, "base", Vector3(0.3F, 0.1F, -0.1F), Vector3(0.0F, 0.2F, 0.05F)));
  imuBuffer.addMeasurement(ImuStamped(t037, "base", Vector3(-0.1F, 0.2F, 0.4F), Vector3(0.1F, -0.1F, 0.0F)));
  imuBuffer.addMeasurement(ImuStamped(t08, "base", Vector3(0.0F, -0.1F, 0.2F), Vector3(-0.05F, 0.0F, 0.2F)));
  imuBuffer.addMeasurement(ImuStamped(t12, "base", Vector3(0.2F, 0.0F, 0.1F), Vector3(0.02F, 0.03F, -0.04F)));

  const TrajPoint start(t0, "map", "base", Vector3(0.2F, -0.1F, 0.4F), Quaternion::Identity(), Vector3(0.4F, -0.2F, 0.1F));
  const auto propagated = integrator.propagate(start, t12, imuBuffer);
  const auto reference = propagateWithGtsamReference(start, t12, imuBuffer, parameters.gravityDirection_, parameters.gravityMagnitude_);

  ASSERT_TRUE(propagated.has_value());
  ASSERT_TRUE(reference.has_value());
  expectTrajPointNear(reference.value(), propagated.value(), 3e-3F, 2e-3F, 2e-3F);
}

TEST(ImuForwardIntegratorTest, MatchesGtsamWithFixedNonZeroBiases) {
  ImuForwardIntegrator integrator;
  ImuForwardIntegrator::Parameters parameters;
  parameters.gravityMagnitude_ = 0.0F;
  ASSERT_TRUE(integrator.configure(parameters));

  const TimePoint t0 = makeTimeFromSeconds(0.0);
  const TimePoint t1 = makeTimeFromSeconds(1.0);
  const Vector3 accelBias(0.05F, -0.03F, 0.02F);
  const Vector3 gyroBias(0.01F, -0.02F, 0.015F);
  const Vector3 trueAcceleration(0.6F, -0.3F, 0.2F);
  const Vector3 trueAngularVelocity(0.1F, 0.2F, -0.15F);

  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(ImuStamped(t0, "base", trueAcceleration + accelBias, trueAngularVelocity + gyroBias));
  imuBuffer.addMeasurement(ImuStamped(t1, "base", trueAcceleration + accelBias, trueAngularVelocity + gyroBias));

  TrajPoint start(t0, "map", "base");
  start.accelerometerBias_ = accelBias;
  start.gyroscopeBias_ = gyroBias;
  const auto propagated = integrator.propagate(start, t1, imuBuffer);
  const auto reference = propagateWithGtsamReference(start, t1, imuBuffer, parameters.gravityDirection_, parameters.gravityMagnitude_);

  ASSERT_TRUE(propagated.has_value());
  ASSERT_TRUE(reference.has_value());
  expectTrajPointNear(reference.value(), propagated.value(), 2e-4F, 2e-4F, 2e-4F);
}

}  // namespace spatial_atlas::slam::algorithms
