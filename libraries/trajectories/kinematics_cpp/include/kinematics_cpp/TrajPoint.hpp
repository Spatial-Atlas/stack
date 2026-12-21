#pragma once

#include <ostream>
#include <string>

#include <Eigen/Geometry>

#include "kinematics_cpp/TransformSe3.hpp"
#include "kinematics_cpp/typedefs.hpp"

namespace spatial_atlas::kinematics {

using TransformSe3 = TransformSe3T<float>;

struct TrajPoint {
  TrajPoint(TimePoint stamp, std::string parentFrameId, std::string childFrameId, Vector3 translation = Vector3::Zero(),
            Quaternion rotation = Quaternion::Identity(), Vector3 linearVelocity = Vector3::Zero(),
            Vector3 angularVelocity = Vector3::Zero(), Vector3 accelerometerBias = Vector3::Zero(),
            Vector3 gyroscopeBias = Vector3::Zero());

  static TransformSe3 convertToTransformSe3(const TrajPoint& trajPoint);
  static TrajPoint convertFromTransformSe3(TimePoint stamp, const TransformSe3& transform);
  bool multiplyOnTheLeft(const TransformSe3& transform);
  bool computeVelocitiesAgainstOlderSample(const TrajPoint& olderSample);

  friend std::ostream& operator<<(std::ostream& stream, const TrajPoint& point);

  TimePoint stamp_;
  std::string parentFrameId_;
  std::string childFrameId_;
  Vector3 translation_{Vector3::Zero()};
  Quaternion rotation_{Quaternion::Identity()};
  Vector3 linearVelocity_{Vector3::Zero()};
  Vector3 angularVelocity_{Vector3::Zero()};
  Vector3 accelerometerBias_{Vector3::Zero()};
  Vector3 gyroscopeBias_{Vector3::Zero()};
};

TrajPoint interpolate(const TrajPoint& older, const TrajPoint& newer, const TimePoint& stamp);

}  // namespace spatial_atlas::kinematics
