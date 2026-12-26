#pragma once

#include <optional>

#include <kinematics_cpp/TrajPoint.hpp>

#include <sensors/ImuStamped.hpp>
#include <sensors/PointCloudStamped.hpp>

#include "slam/data_structures/Map.hpp"
#include "slam/enumerations/InitialGuessMethod.hpp"
#include "slam/sensors/SensorConfig.hpp"

namespace spatial_atlas::slam::behavior {

struct ImuTiltEstimatorParameters {
  double timeWindowSeconds_{1.0};
  double maxMeanAngularVelocityRadPerSec_{0.15};
  double maxMeanAccelerationNormErrorMetersPerSecond2_{0.5};
  // TODO(imu): Remove duplicated IMU sensor traits from this algorithm parameter struct and depend on
  // sensors::ImuConfig directly for gravity direction, gravity magnitude, and frame convention.
  FloatingPointType gravityMagnitude_{9.80665F};
  sensors::ImuConfig::GravityDirection gravityDirection_{sensors::ImuConfig::GravityDirection::kDown};
  sensors::ImuConfig::FrameConvention bodyFrameConvention_{sensors::ImuConfig::FrameConvention::kFlu};
};

struct InitialGuessSearchResult {
  explicit InitialGuessSearchResult(TrajPoint initialGuess);

  TrajPoint initialGuess_;
  // Method method_;
  // Metrics metrics_;
};

// One-off initial guess search workflow.
// If we wanted to have a stateful method like a particle filter, we'd need to change this method.
std::optional<InitialGuessSearchResult> findInitialGuess(const PointCloudStamped& pointCloud, const Map& map, const ImuBuffer& imuBuffer,
                                                         InitialGuessMethod method,
                                                         const ImuTiltEstimatorParameters& imuTiltEstimatorParameters);

}  // namespace spatial_atlas::slam::behavior
