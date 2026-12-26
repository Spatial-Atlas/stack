#include "slam/behavior/initial_guess_search.hpp"
#include <sys/types.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <numbers>

#include <logging/EventSink.hpp>

#include <slam/kinematics/CoordinateFramesManager.hpp>

namespace spatial_atlas::slam::behavior {

InitialGuessSearchResult::InitialGuessSearchResult(TrajPoint initialGuess) : initialGuess_(std::move(initialGuess)) {
}

Vector3 buildMapGravityDirection(const sensors::ImuConfig::GravityDirection gravityDirection) {
  const FloatingPointType sign = (gravityDirection == sensors::ImuConfig::GravityDirection::kUp) ? 1.0F : -1.0F;
  return Vector3(0.0F, 0.0F, sign);
}

Quaternion buildNominal_R_map_base(const sensors::ImuConfig::FrameConvention bodyFrameConvention) {
  if (bodyFrameConvention == sensors::ImuConfig::FrameConvention::kFrd) {
    return Quaternion(AngleAxis(std::numbers::pi_v<FloatingPointType>, Vector3::UnitX())).normalized();
  }
  return Quaternion::Identity();
}

Quaternion estimate_R_map_baseFromBaseGravityDirection(const Vector3& base_Vector_gravity, const ImuTiltEstimatorParameters& parameters) {
  const Vector3 map_Vector_gravity{buildMapGravityDirection(parameters.gravityDirection_)};
  const Quaternion nominal_R_map_base{buildNominal_R_map_base(parameters.bodyFrameConvention_)};
  const Vector3 nominalBase_Vector_gravity{(nominal_R_map_base.inverse() * map_Vector_gravity).normalized()};
  const Quaternion correction_R_nominalBase_base{Quaternion::FromTwoVectors(base_Vector_gravity.normalized(), nominalBase_Vector_gravity)};
  return (nominal_R_map_base * correction_R_nominalBase_base).normalized();
}

static std::optional<Quaternion> estimateInitialGuessOrientationFromImu(const ImuBuffer& imuBuffer, const TimePoint& stamp,
                                                                        const ImuTiltEstimatorParameters& parameters) {
  const auto imuMeasurement = findClosestOrInterpolatedImuMeasurement(imuBuffer, stamp);
  if (!imuMeasurement.has_value() || !imuMeasurement->hasValidOrientation()) {
    return std::nullopt;
  }

  const Quaternion R_ref_base{imuMeasurement->orientation_.normalized()};

  const Vector3 ref_Vector_gravity{buildMapGravityDirection(parameters.gravityDirection_)};
  const Vector3 base_Vector_gravity{(R_ref_base.inverse() * ref_Vector_gravity).normalized()};

  return estimate_R_map_baseFromBaseGravityDirection(base_Vector_gravity, parameters);
}

static std::optional<Quaternion> estimateInitialGuessOrientationFromImuTimeWindow(const ImuBuffer& imuBuffer, const TimePoint& stamp,
                                                                                  const ImuTiltEstimatorParameters& parameters) {
  // Find IMU measurements within time window.
  const TimePoint startStamp{stamp -
                             std::chrono::duration_cast<TimeDuration>(std::chrono::duration<double>(parameters.timeWindowSeconds_))};
  const auto imuWindow = imuBuffer.findMeasurementsInRange(startStamp, stamp, ImuBuffer::BoundaryPolicy::kInsideOnly);
  if (imuWindow.empty()) {
    logging::log(EventSeverity::kDebug, "No IMU measurements found in the specified time window for initial guess orientation estimation.");
    return std::nullopt;
  }

  // Iterate through measurements to compute the raw acceleration and staticity metrics.
  float angularVelocityNormSum{0.0};
  float accelerationNormErrorSum{0.0};
  Vector3 meanAcceleration{Vector3::Zero()};
  for (const auto& imuMeasurement : imuWindow) {
    angularVelocityNormSum += imuMeasurement.angularVelocity_.norm();
    accelerationNormErrorSum += std::abs(imuMeasurement.acceleration_.norm() - parameters.gravityMagnitude_);
    meanAcceleration += imuMeasurement.acceleration_;
  }
  meanAcceleration /= static_cast<FloatingPointType>(imuWindow.size());
  const float numSamples{static_cast<float>(imuWindow.size())};
  const float meanAngularVelocityNorm{angularVelocityNormSum / numSamples};
  const float meanAccelerationNormError{accelerationNormErrorSum / numSamples};

  // Check if the IMU is sufficiently stationary and if the acceleration norm is close enough to gravity.
  const bool angularVelocityTooHigh{meanAngularVelocityNorm > parameters.maxMeanAngularVelocityRadPerSec_};
  if (angularVelocityTooHigh) {
    logging::log(EventSeverity::kDebug,
                 "IMU window angular velocity too high for initial guess estimation: " + std::to_string(meanAngularVelocityNorm) +
                     " rad/s (threshold: " + std::to_string(parameters.maxMeanAngularVelocityRadPerSec_) + " rad/s)");
    return std::nullopt;
  }

  const bool accelerationNormErrorTooHigh{meanAccelerationNormError > parameters.maxMeanAccelerationNormErrorMetersPerSecond2_};
  if (accelerationNormErrorTooHigh) {
    logging::log(EventSeverity::kDebug,
                 "IMU window acceleration norm error too high for initial guess estimation: " + std::to_string(meanAccelerationNormError) +
                     " m/s^2 (threshold: " + std::to_string(parameters.maxMeanAccelerationNormErrorMetersPerSecond2_) + " m/s^2)");
    return std::nullopt;
  }

  // Estimate orientation by aligning the mean acceleration vector with gravity.
  const Vector3 base_Vector_gravity{(-meanAcceleration).normalized()};
  return estimate_R_map_baseFromBaseGravityDirection(base_Vector_gravity, parameters);
}

std::optional<InitialGuessSearchResult> findInitialGuess(const PointCloudStamped& pointCloud, const Map& /*map*/,
                                                         const ImuBuffer& imuBuffer, const InitialGuessMethod method,
                                                         const ImuTiltEstimatorParameters& imuTiltEstimatorParameters) {
  const std::string& mapFrameId{CoordinateFramesManager::instance().coordinateFrames().mapFrameId_};
  const std::string& robotFrameId{CoordinateFramesManager::instance().coordinateFrames().baseFrameId_};

  switch (method) {
    case InitialGuessMethod::kIdentityTransform: {
      TrajPoint initialGuess{pointCloud.stamp_, mapFrameId, robotFrameId, Vector3::Zero(),
                             buildNominal_R_map_base(imuTiltEstimatorParameters.bodyFrameConvention_)};
      return InitialGuessSearchResult{initialGuess};
    }
    case InitialGuessMethod::kIdentityTransformWithAhrsTilt: {
      const auto orientation = estimateInitialGuessOrientationFromImu(imuBuffer, pointCloud.stamp_, imuTiltEstimatorParameters);
      if (!orientation.has_value()) {
        logging::log(EventSeverity::kWarning, "AHRS-tilt initial guess requested but no valid IMU orientation was found.");
        return std::nullopt;
      }
      TrajPoint initialGuess{pointCloud.stamp_, mapFrameId, robotFrameId, Vector3::Zero(), orientation.value_or(Quaternion::Identity())};
      return InitialGuessSearchResult{initialGuess};
    }
    case InitialGuessMethod::kIdentityTransformWithImuTilt: {
      const auto orientation = estimateInitialGuessOrientationFromImuTimeWindow(imuBuffer, pointCloud.stamp_, imuTiltEstimatorParameters);
      if (!orientation.has_value()) {
        logging::log(EventSeverity::kWarning, "IMU-acceleration-window initial guess discarded because IMU is not stationary.");
        return std::nullopt;
      }
      TrajPoint initialGuess{pointCloud.stamp_, mapFrameId, robotFrameId, Vector3::Zero(), orientation.value_or(Quaternion::Identity())};
      return InitialGuessSearchResult{initialGuess};
    }
    default: {
      logging::log(EventSeverity::kWarning, "Unsupported initial guess search method");
      return std::nullopt;
    }
  }
}
}  // namespace spatial_atlas::slam::behavior
