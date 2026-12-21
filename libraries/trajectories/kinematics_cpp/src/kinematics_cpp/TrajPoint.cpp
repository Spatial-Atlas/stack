#include "kinematics_cpp/TrajPoint.hpp"

#include <chrono>
#include <sstream>

#include <logging/EventSink.hpp>
#include <logging/typedefs.hpp>

#include "kinematics_cpp/interpolation_utils.hpp"

namespace spatial_atlas::kinematics {

TrajPoint::TrajPoint(TimePoint stamp, std::string parentFrameId, std::string childFrameId, Vector3 translation, Quaternion rotation,
                     Vector3 linearVelocity, Vector3 angularVelocity, Vector3 accelerometerBias, Vector3 gyroscopeBias)
    : stamp_(std::move(stamp)),
      parentFrameId_(std::move(parentFrameId)),
      childFrameId_(std::move(childFrameId)),
      translation_(std::move(translation)),
      rotation_(std::move(rotation)),
      linearVelocity_(std::move(linearVelocity)),
      angularVelocity_(std::move(angularVelocity)),
      accelerometerBias_(std::move(accelerometerBias)),
      gyroscopeBias_(std::move(gyroscopeBias)) {
  rotation_.normalize();
}

TransformSe3 TrajPoint::convertToTransformSe3(const TrajPoint& trajPoint) {
  return {trajPoint.parentFrameId_, trajPoint.childFrameId_, trajPoint.translation_, trajPoint.rotation_};
}

TrajPoint TrajPoint::convertFromTransformSe3(const TimePoint stamp, const TransformSe3& transform) {
  return {stamp, transform.parentFrameId_, transform.childFrameId_, transform.translation_, transform.rotation_};
}

bool TrajPoint::multiplyOnTheLeft(const TransformSe3& transform) {
  if (parentFrameId_ != transform.childFrameId_) {
    std::ostringstream oss;
    oss << "Frame ID mismatch: TrajPoint parent frame (" << parentFrameId_ << ") does not match transform target frame ("
        << transform.childFrameId_ << ")";
    logging::log(EventSeverity::kWarning, oss.str());
    return false;
  }

  if (parentFrameId_ == transform.parentFrameId_) {
    logging::log(EventSeverity::kDebug,
                 "Transform parent frame (" + transform.parentFrameId_ + ") is the same as the TrajPoint parent frame.");
    return true;
  }

  const TransformSe3 transformedPose{transform * convertToTransformSe3(*this)};
  translation_ = transformedPose.translation_;
  rotation_ = transformedPose.rotation_.normalized();

  // Linear and angular velocities are represented in the TrajPoint parent frame.
  const Matrix33 rotationMatrixParentChild{transform.rotation_.normalized().toRotationMatrix()};
  linearVelocity_ = rotationMatrixParentChild * linearVelocity_;
  angularVelocity_ = rotationMatrixParentChild * angularVelocity_;

  parentFrameId_ = transform.parentFrameId_;
  return true;
}

bool TrajPoint::computeVelocitiesAgainstOlderSample(const TrajPoint& olderSample) {
  const FloatingPointType dtSeconds{std::chrono::duration<FloatingPointType>(stamp_ - olderSample.stamp_).count()};
  if (dtSeconds <= 0.0) {
    return false;
  }

  // Compute linear velocity
  const Vector3 displacementMeters{translation_ - olderSample.translation_};
  linearVelocity_ = displacementMeters / dtSeconds;

  // Compute angular velocity
  // Reference: https://theorangeduck.com/page/exponential-map-angle-axis-angular-velocity
  const Quaternion orientationDelta{(rotation_ * olderSample.rotation_.inverse()).normalized()};
  const AngleAxis orientationDeltaAxisAngle{orientationDelta};
  const FloatingPointType rotationDeltaRad{orientationDeltaAxisAngle.angle()};

  angularVelocity_ = orientationDeltaAxisAngle.axis() * (rotationDeltaRad / dtSeconds);
  return true;
}

std::ostream& operator<<(std::ostream& stream, const TrajPoint& point) {
  stream << "TrajPoint(stamp: " << logging::convertToString(point.stamp_)               // NOLINT
         << "\n Parent Frame ID: " << point.parentFrameId_                              // NOLINT
         << "\n Child Frame ID: " << point.childFrameId_                                // NOLINT
         << "\n Translation: [" << point.translation_.transpose() << "]"                // NOLINT
         << "\n Rotation: [" << point.rotation_.coeffs().transpose() << "]"             // NOLINT
         << "\n Linear Velocity: [" << point.linearVelocity_.transpose() << "]"         // NOLINT
         << "\n Angular Velocity: [" << point.angularVelocity_.transpose() << "])"      // NOLINT
         << "\n Accelerometer Bias: [" << point.accelerometerBias_.transpose() << "])"  // NOLINT
         << "\n Gyroscope Bias: [" << point.gyroscopeBias_.transpose() << "])";         // NOLINT
  return stream;
}

TrajPoint interpolate(const TrajPoint& older, const TrajPoint& newer, const TimePoint& stamp) {
  const FloatingPointType ratio{static_cast<FloatingPointType>(computeInterpolationRatio(older.stamp_, newer.stamp_, stamp))};

  // Interpolate attributes linearly for translation, velocity, and bias.
  TrajPoint interpolated(stamp, older.parentFrameId_, older.childFrameId_);
  interpolated.translation_ = interpolateVector3(older.translation_, newer.translation_, ratio);
  interpolated.linearVelocity_ = interpolateVector3(older.linearVelocity_, newer.linearVelocity_, ratio);
  interpolated.angularVelocity_ = interpolateVector3(older.angularVelocity_, newer.angularVelocity_, ratio);
  interpolated.accelerometerBias_ = interpolateVector3(older.accelerometerBias_, newer.accelerometerBias_, ratio);
  interpolated.gyroscopeBias_ = interpolateVector3(older.gyroscopeBias_, newer.gyroscopeBias_, ratio);

  // Spherical linear interpolation (slerp) for rotation.
  interpolated.rotation_ = older.rotation_.slerp(ratio, newer.rotation_).normalized();

  return interpolated;
}

}  // namespace spatial_atlas::kinematics
