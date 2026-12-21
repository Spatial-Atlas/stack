#pragma once

#include <cstddef>
#include <deque>
#include <optional>

#include "kinematics_cpp/TrajPoint.hpp"
#include "kinematics_cpp/typedefs.hpp"

namespace spatial_atlas::kinematics {

class Trajectory {
 public:
  explicit Trajectory(std::size_t maxSize = 50U);

  const std::deque<TrajPoint>& points() const;

  void setMaxSize(std::size_t maxSize);

  bool add(TrajPoint point);

  bool empty() const;
  void clear();

  std::optional<TrajPoint> fetchLatest() const;

  std::optional<TrajPoint> fetchByStampOrInterpolate(const TimePoint& targetStamp, const double maxTimeDifferenceInSeconds = 0.1) const;

 private:
  std::size_t maxSize_{50U};
  std::deque<TrajPoint> points_;
};

}  // namespace spatial_atlas::kinematics
