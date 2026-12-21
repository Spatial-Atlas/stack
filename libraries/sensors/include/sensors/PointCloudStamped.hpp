#pragma once

#include <chrono>
#include <ostream>
#include <string>

#include <Eigen/Geometry>

#include <pointmatcher/PointMatcher.h>

#include "sensors/typedefs.hpp"

namespace spatial_atlas::sensors {

struct PointCloudStamped {
  PointCloudStamped(TimePoint stamp, std::string frameId, DataPoints points);

  bool concatenate(const PointCloudStamped& other);

  bool multiplyOnTheLeft(const TransformSe3& transform);

  friend std::ostream& operator<<(std::ostream& stream, const PointCloudStamped& pointCloud);

  TimePoint stamp_;
  std::string frameId_;
  DataPoints points_;
};

}  // namespace spatial_atlas::sensors