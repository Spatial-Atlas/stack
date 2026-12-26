#pragma once

#include <cstddef>
#include <limits>
#include <optional>

#include <kinematics_cpp/TrajPoint.hpp>
#include <kinematics_cpp/Trajectory.hpp>

#include <sensors/ImuStamped.hpp>

#include "slam/data_structures/typedefs.hpp"
#include "slam/sensors/SensorConfig.hpp"

namespace spatial_atlas::slam::algorithms {

class ImuForwardIntegrator {
 public:
  struct Parameters {
    // TODO(imu): Remove duplicated IMU sensor traits from this algorithm parameter struct and depend on
    // sensors::ImuConfig directly for gravity direction, gravity magnitude, and frame convention.
    sensors::ImuConfig::GravityDirection gravityDirection_{sensors::ImuConfig::GravityDirection::kUp};
    // TODO(imu): Revisit the zero-gravity default used for test parity.
    // Recommended follow-up:
    // 1) Use realistic gravity (9.80665) in both this integrator and GTSAM references.
    // 2) Update synthetic IMU tests to provide physically consistent specific force
    //    (for stationary motion: a_measured = -R^T * g_world).
    FloatingPointType gravityMagnitude_{0.0F};
    std::size_t minNumberOfIntegratedMeasurements_{1U};
  };

  bool configure(Parameters parameters);

  bool integrateMeasurement(const Vector3& angularVelocity, const Vector3& acceleration, const TimePoint& integrationStartStamp,
                            const TimePoint& targetStamp, TrajPoint& propagatedTrajPoint) const;

  std::optional<TrajPoint> propagate(const TrajPoint& startTrajPoint, const TimePoint& targetStamp, const ImuBuffer& imuBuffer) const;

 private:
  static Quaternion integrateAngularVelocity(const Quaternion& orientation, const Vector3& angularVelocity, FloatingPointType dtSeconds);

  Vector3 buildGravityVector() const;

  Parameters parameters_;
};

}  // namespace spatial_atlas::slam::algorithms
