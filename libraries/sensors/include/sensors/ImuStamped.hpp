#pragma once

#include <limits>
#include <optional>
#include <ostream>
#include <string>

#include <Eigen/Geometry>

#include "sensors/SensorDataBuffer.hpp"
#include "sensors/typedefs.hpp"

namespace spatial_atlas::sensors {

struct ImuStamped {
  ImuStamped(TimePoint stamp, std::string frameId, Vector3 acceleration, Vector3 angularVelocity,
             Quaternion orientation = Quaternion(kNaN_, kNaN_, kNaN_, kNaN_));

  bool hasValidOrientation() const;

  bool multiplyOnTheLeft(const TransformSe3& transform);

  friend std::ostream& operator<<(std::ostream& stream, const ImuStamped& imu);

  static constexpr FloatingPointType kNaN_{std::numeric_limits<FloatingPointType>::quiet_NaN()};

  TimePoint stamp_;
  std::string frameId_;
  Vector3 acceleration_{Vector3::Zero()};     // (ax, ay, az)
  Vector3 angularVelocity_{Vector3::Zero()};  // (gx, gy, gz)
  Quaternion orientation_{kNaN_, kNaN_, kNaN_, kNaN_};
};

using ImuBuffer = SensorDataBuffer<ImuStamped>;

ImuStamped interpolate(const ImuStamped& older, const ImuStamped& newer, const TimePoint& stamp);
std::optional<ImuStamped> findClosestOrInterpolatedImuMeasurement(const ImuBuffer& imuBuffer, const TimePoint& target,
                                                                  const double maxTimeDifferenceInSeconds = 0.1);

}  // namespace spatial_atlas::sensors
