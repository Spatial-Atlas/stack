#pragma once

#include <algorithm>
#include <limits>
#include <vector>

#include "kinematics_cpp/typedefs.hpp"

namespace spatial_atlas::kinematics {

inline double computeInterpolationRatio(const TimePoint& leftStamp, const TimePoint& rightStamp, const TimePoint& targetStamp) {
  const auto denominator = std::chrono::duration<double>(rightStamp - leftStamp).count();
  if (denominator <= std::numeric_limits<double>::epsilon()) {
    return 0.0;
  }
  const auto numerator = std::chrono::duration<double>(targetStamp - leftStamp).count();
  return std::clamp(numerator / denominator, 0.0, 1.0);
}

inline Vector3 interpolateVector3(const Vector3& left, const Vector3& right, const double ratio) {
  return left + static_cast<FloatingPointType>(ratio) * (right - left);
}

inline Quaternion interpolateQuaternionAtStamp(const std::vector<TimePoint>& knotStamps, const std::vector<Quaternion>& knotRotations,
                                               const TimePoint& targetStamp, std::size_t& lowerHint) {
  if (knotStamps.empty() || knotRotations.empty()) {
    return Quaternion::Identity();
  }

  if (targetStamp <= knotStamps.front()) {
    lowerHint = 0U;
    return knotRotations.front();
  }

  const std::size_t lastIndex = knotStamps.size() - 1U;
  if (knotStamps[lastIndex] <= targetStamp) {
    lowerHint = lastIndex > 0U ? lastIndex - 1U : 0U;
    return knotRotations[lastIndex];
  }

  while (lowerHint + 1U < knotStamps.size() && knotStamps[lowerHint + 1U] < targetStamp) {
    ++lowerHint;
  }

  const std::size_t upperIndex = lowerHint + 1U;
  const double ratio = computeInterpolationRatio(knotStamps[lowerHint], knotStamps[upperIndex], targetStamp);
  return knotRotations[lowerHint].slerp(static_cast<FloatingPointType>(ratio), knotRotations[upperIndex]).normalized();
}

}  // namespace spatial_atlas::kinematics
