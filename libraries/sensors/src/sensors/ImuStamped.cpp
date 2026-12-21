#include "sensors/ImuStamped.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <sstream>

#include <logging/EventSink.hpp>
#include <logging/typedefs.hpp>

#include <kinematics_cpp/interpolation_utils.hpp>

namespace spatial_atlas::sensors {

ImuStamped::ImuStamped(TimePoint stamp, std::string frameId, Vector3 acceleration, Vector3 angularVelocity, Quaternion orientation)
    : stamp_(std::move(stamp)),
      frameId_(std::move(frameId)),
      acceleration_(std::move(acceleration)),
      angularVelocity_(std::move(angularVelocity)),
      orientation_(std::move(orientation)) {
}

bool ImuStamped::hasValidOrientation() const {
  return std::isfinite(orientation_.w()) && std::isfinite(orientation_.x()) && std::isfinite(orientation_.y()) &&
         std::isfinite(orientation_.z()) && orientation_.squaredNorm() > std::numeric_limits<FloatingPointType>::epsilon();
}

bool ImuStamped::multiplyOnTheLeft(const TransformSe3& transform) {
  if (frameId_ != transform.childFrameId_) {
    std::ostringstream oss;
    oss << "Frame ID mismatch: IMU frame (" << frameId_ << ") does not match transform target frame (" << transform.childFrameId_ << ")";
    logging::log(EventSeverity::kWarning, oss.str());
    return false;
  }

  if (frameId_ == transform.parentFrameId_) {
    logging::log(EventSeverity::kDebug,
                 "Transform parent frame (" + transform.parentFrameId_ + ") is the same as the IMU frame. No transformation applied.");
    return true;
  }

  // IMU acceleration and angular velocity are vectors: only rotation is applied.
  const auto R_parent_child = transform.rotation_.normalized();
  const auto Rmatrix_parent_child = R_parent_child.toRotationMatrix();
  acceleration_ = Rmatrix_parent_child * acceleration_;
  angularVelocity_ = Rmatrix_parent_child * angularVelocity_;
  orientation_ = (R_parent_child * orientation_).normalized();
  frameId_ = transform.parentFrameId_;
  return true;
}

ImuStamped interpolate(const ImuStamped& older, const ImuStamped& newer, const TimePoint& stamp) {
  const FloatingPointType ratio{static_cast<FloatingPointType>(kinematics::computeInterpolationRatio(older.stamp_, newer.stamp_, stamp))};

  // Interpolate attributes linearly for acceleration and angular velocity.
  Vector3 acceleration{kinematics::interpolateVector3(older.acceleration_, newer.acceleration_, ratio)};
  Vector3 angularVelocity{kinematics::interpolateVector3(older.angularVelocity_, newer.angularVelocity_, ratio)};

  // Spherical linear interpolation (slerp) for orientation.
  Quaternion orientation{older.orientation_.slerp(ratio, newer.orientation_).normalized()};

  return ImuStamped(stamp, older.frameId_, std::move(acceleration), std::move(angularVelocity), std::move(orientation));
}

std::optional<ImuStamped> findClosestOrInterpolatedImuMeasurement(const ImuBuffer& imuBuffer, const TimePoint& targetStamp,
                                                                  const double maxTimeDifferenceInSeconds) {
  if (imuBuffer.empty()) {
    return std::nullopt;
  }

  /* Exact match*/
  const std::size_t numMeasurements{imuBuffer.measurements().size()};
  const auto& measurements = imuBuffer.measurements();
  for (std::size_t i = 0; i < numMeasurements; ++i) {
    if (measurements[i].stamp_ == targetStamp) {
      return measurements[i];
    }
  }

  /* Impossible match */
  /* Extrapolation is unfeasible, yet most recent point is close enough */
  // This avoids dropping GNSS updates when IMU orientation arrives at a lower rate.
  const auto& latestMeasurement = measurements.back();
  if (latestMeasurement.stamp_ < targetStamp) {
    const double timeDifference{std::chrono::duration<double>(targetStamp - latestMeasurement.stamp_).count()};
    if (timeDifference <= maxTimeDifferenceInSeconds) {
      logging::log(EventSeverity::kDebug, "Returning slightly older IMU measurement.");
      return latestMeasurement;
    }
    logging::log(EventSeverity::kWarning,
                 "Cannot extrapolate IMU measurement at stamp " + std::to_string(targetStamp.time_since_epoch().count()) +
                     " because the most recent measurement at " + std::to_string(latestMeasurement.stamp_.time_since_epoch().count()) +
                     " far in the past (" + std::to_string(timeDifference) + "s > " + std::to_string(maxTimeDifferenceInSeconds) + "s).");
    return std::nullopt;
  }

  /* Interpolation */
  for (std::size_t i = 1; i < numMeasurements; ++i) {
    const auto& older = measurements[i - 1U];
    const auto& newer = measurements[i];
    const bool isBetweenSamples{older.stamp_ < targetStamp && targetStamp < newer.stamp_};
    if (!isBetweenSamples) {
      continue;
    }

    return interpolate(older, newer, targetStamp);
  }

  logging::log(EventSeverity::kWarning, "Cannot interpolate IMU at stamp " + std::to_string(targetStamp.time_since_epoch().count()) +
                                            " because no IMU measurements exist on both sides of the requested timestamp.");
  return std::nullopt;
}

std::ostream& operator<<(std::ostream& stream, const ImuStamped& imu) {
  stream << "ImuStamped(Stamp: " << logging::convertToString(imu.stamp_)         // NOLINT
         << "\n Frame ID: " << imu.frameId_                                      // NOLINT
         << "\n Acceleration: [" << imu.acceleration_.transpose() << "]"         // NOLINT
         << "\n Angular Velocity: [" << imu.angularVelocity_.transpose() << "]"  // NOLINT
         << "\n Orientation: [" << imu.orientation_.coeffs().transpose() << "]" << ")";
  return stream;
}

}  // namespace spatial_atlas::sensors
