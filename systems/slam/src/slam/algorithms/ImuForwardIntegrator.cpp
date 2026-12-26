#include "slam/algorithms/ImuForwardIntegrator.hpp"

#include <chrono>
#include <cmath>

#include <logging/EventSink.hpp>

namespace spatial_atlas::slam::algorithms {

bool ImuForwardIntegrator::configure(Parameters parameters) {
  if (parameters.gravityMagnitude_ < 0.0F) {
    logging::log(EventSeverity::kWarning, "Invalid IMU forward integrator gravity magnitude.");
    return false;
  }
  if (parameters.minNumberOfIntegratedMeasurements_ == 0U) {
    logging::log(EventSeverity::kWarning, "Invalid IMU forward integrator minimum integrated measurement count (must be > 0).");
    return false;
  }

  parameters_ = std::move(parameters);
  return true;
}

bool ImuForwardIntegrator::integrateMeasurement(const Vector3& angularVelocity, const Vector3& acceleration,
                                                const TimePoint& integrationStartStamp, const TimePoint& targetStamp,
                                                TrajPoint& propagatedTrajPoint) const {
  // Compute and validate dt
  const FloatingPointType dt{std::chrono::duration<FloatingPointType>(targetStamp - integrationStartStamp).count()};
  if (dt <= 0.0F) {
    return false;
  }

  // Compute unbiased measurements in the base frame at the current propagated state
  const Vector3 unbiasedOmega_base{angularVelocity - propagatedTrajPoint.gyroscopeBias_};
  const Vector3 unbiasedAccel_base{acceleration - propagatedTrajPoint.accelerometerBias_};

  // Rotate unbiased acceleration to world frame and add gravity
  const Matrix33 R_world_base{propagatedTrajPoint.rotation_.normalized().toRotationMatrix()};
  const Vector3 unbiasedLinAccel_world{R_world_base * unbiasedAccel_base + buildGravityVector()};

  // This integration method corresponds to a discrete strapdown mechanization, assuming
  // zero-order hold on the acceleration and angular velocity over the integration interval.
  //
  // The equations are:
  //   p_{k+1} = p_k + v_k*dt + 0.5*a_world_k*dt^2
  //   v_{k+1} = v_k + a_world_k*dt
  //   q_{k+1} = q_k * Exp(omega_k*dt)
  //
  // This is intentionally aligned with the same single-step structure used by GTSAM preintegration
  // updates (both tangent and manifold variants use the same dt, dt^2/2 translational/velocity form
  // with a single IMU sample per interval).
  //
  // Alternatives considered:
  // - end-point (right-endpoint) explicit Euler update, which updates the rotation first and then uses the updated rotation to compute the
  // end-point acceleration for velocity and position updates. It is more straightforward but can be less accurate for larger integration
  // intervals.
  // - mid-point / RK2: evaluate acceleration with half-step rotation and, when
  // available, bracketed IMU samples. It can reduce local truncation error but requires more coupling
  // to sample interpolation.
  // - interpolating in between IMU samples: essentially building a higher-order model of the motion. It can be more accurate for longer
  // intervals but also more computationally expensive.
  propagatedTrajPoint.stamp_ = targetStamp;
  propagatedTrajPoint.translation_ += propagatedTrajPoint.linearVelocity_ * dt + 0.5F * unbiasedLinAccel_world * dt * dt;
  propagatedTrajPoint.linearVelocity_ += unbiasedLinAccel_world * dt;
  propagatedTrajPoint.rotation_ = integrateAngularVelocity(propagatedTrajPoint.rotation_, unbiasedOmega_base, dt);

  // The new traj point's angular velocity is set to the current measurement (without bias correction) to best represent the actual sensor
  // reading at that time.
  // Note that this is not strictly correct since the integrated rotation assumes constant angular velocity over the interval, but it is a
  // common and simple choice that is consistent with the assumptions of the integration method.
  // If this was a mid-point method, we would set it to the measurement at the mid-point time.
  propagatedTrajPoint.angularVelocity_ = angularVelocity;

  return true;
}

std::optional<TrajPoint> ImuForwardIntegrator::propagate(const TrajPoint& startTrajPoint, const TimePoint& targetStamp,
                                                         const ImuBuffer& imuBuffer) const {
  if (targetStamp < startTrajPoint.stamp_) {
    logging::log(EventSeverity::kWarning, "Skipping IMU propagation: target stamp is older than source stamp.");
    return std::nullopt;
  }
  if (targetStamp == startTrajPoint.stamp_) {
    return startTrajPoint;
  }

  const auto imuMeasurements = imuBuffer.findMeasurementsInRange(startTrajPoint.stamp_, targetStamp);
  if (imuMeasurements.empty()) {
    logging::log(EventSeverity::kWarning, "Skipping IMU propagation: no IMU measurements in requested range.");
    return std::nullopt;
  }

  // Integrate the IMU measurements within the requested time range.
  // Use sample i for interval [stamp_i, stamp_{i+1}] (zero-order hold).
  std::size_t numIntegratedIntervals{0U};
  TrajPoint propagated{startTrajPoint};

  // If no left bracket is present, propagate from start to the first in-range sample
  // using the first sample (ZOH fallback).
  if (imuMeasurements.front().stamp_ > startTrajPoint.stamp_) {
    const auto& firstImuMeasurement = imuMeasurements.front();
    if (integrateMeasurement(firstImuMeasurement.angularVelocity_, firstImuMeasurement.acceleration_, startTrajPoint.stamp_,
                             firstImuMeasurement.stamp_, propagated)) {
      ++numIntegratedIntervals;
    }
  }

  for (std::size_t i{0U}; i + 1U < imuMeasurements.size(); ++i) {
    const auto& currentImuMeasurement = imuMeasurements[i];
    const auto& nextImuMeasurement = imuMeasurements[i + 1U];
    if (!integrateMeasurement(currentImuMeasurement.angularVelocity_, currentImuMeasurement.acceleration_, currentImuMeasurement.stamp_,
                              nextImuMeasurement.stamp_, propagated)) {
      continue;
    }
    ++numIntegratedIntervals;
  }

  // Additional integration step from last IMU measurement to target stamp if needed
  if (imuMeasurements.back().stamp_ < targetStamp) {
    const auto& latestImuMeasurement = imuMeasurements.back();
    if (integrateMeasurement(latestImuMeasurement.angularVelocity_, latestImuMeasurement.acceleration_, latestImuMeasurement.stamp_,
                             targetStamp, propagated)) {
      ++numIntegratedIntervals;
    }
  }

  // Require a minimum number of integrated intervals to consider the propagation valid.
  if (numIntegratedIntervals < parameters_.minNumberOfIntegratedMeasurements_) {
    logging::log(EventSeverity::kWarning, "Skipping IMU propagation: not enough integrated IMU intervals in requested range (" +
                                              std::to_string(numIntegratedIntervals) + ").");
    return std::nullopt;
  }

  propagated.stamp_ = targetStamp;
  propagated.angularVelocity_ = imuMeasurements.back().angularVelocity_;
  propagated.accelerometerBias_ = startTrajPoint.accelerometerBias_;
  propagated.gyroscopeBias_ = startTrajPoint.gyroscopeBias_;
  propagated.rotation_.normalize();

  return propagated;
}

Quaternion ImuForwardIntegrator::integrateAngularVelocity(const Quaternion& orientation, const Vector3& angularVelocity,
                                                          const FloatingPointType dt) {
  const Vector3 deltaRotationVector{dt * angularVelocity};
  const FloatingPointType deltaAngle{deltaRotationVector.norm()};
  const Quaternion deltaRotation{AngleAxis(deltaAngle, deltaRotationVector.normalized())};
  return (orientation * deltaRotation).normalized();
}

Vector3 ImuForwardIntegrator::buildGravityVector() const {
  const FloatingPointType sign = (parameters_.gravityDirection_ == sensors::ImuConfig::GravityDirection::kUp) ? 1.0F : -1.0F;
  return Vector3(0.0F, 0.0F, sign * parameters_.gravityMagnitude_);
}

}  // namespace spatial_atlas::slam::algorithms
