#include "kinematics_cpp/Trajectory.hpp"

#include <algorithm>

namespace spatial_atlas::kinematics {

Trajectory::Trajectory(const std::size_t maxSize) {
  setMaxSize(maxSize);
}

const std::deque<TrajPoint>& Trajectory::points() const {
  return points_;
}

void Trajectory::setMaxSize(const std::size_t maxSize) {
  maxSize_ = std::max<std::size_t>(maxSize, 1U);

  // Remove old points if the trajectory exceeds the new maximum size
  while (points_.size() > maxSize_) {
    points_.pop_front();
  }
}

bool Trajectory::add(TrajPoint point) {
  // Validate whether the new point is compatible with existing points in terms of parent and child frame IDs
  if (!points_.empty()) {
    const auto& firstPoint = points_.front();
    if (firstPoint.parentFrameId_ != point.parentFrameId_ || firstPoint.childFrameId_ != point.childFrameId_) {
      logging::log(EventSeverity::kWarning, "Cannot interpolate trajectory point at stamp " +
                                                std::to_string(point.stamp_.time_since_epoch().count()) +
                                                " because parent or child frame IDs do not match between trajectory points.");
      return false;
    }
  }

  // Add new point
  points_.emplace_back(std::move(point));

  // Remove old points if the trajectory exceeds the maximum size
  while (points_.size() > maxSize_) {
    points_.pop_front();
  }

  return true;
}

bool Trajectory::empty() const {
  return points_.empty();
}

void Trajectory::clear() {
  points_.clear();
}

std::optional<TrajPoint> Trajectory::fetchLatest() const {
  if (points_.empty()) {
    return std::nullopt;
  }

  return points_.back();
}

// TODO replace this method with one that returns points including left/right bracket
// TODO split this method into fetchbyStamp and interpolate
std::optional<TrajPoint> Trajectory::fetchByStampOrInterpolate(const TimePoint& targetStamp,
                                                               const double maxTimeDifferenceInSeconds) const {
  if (points_.empty()) {
    return std::nullopt;
  }

  /* Impossible match */
  /* Extrapolation is unfeasible, yet most recent point is close enough */
  if (points_.back().stamp_ < targetStamp) {
    const double timeDifference{std::chrono::duration<double>(targetStamp - points_.back().stamp_).count()};
    if (timeDifference <= maxTimeDifferenceInSeconds) {
      logging::log(EventSeverity::kDebug, "Returning slightly older trajectory point.");
      return points_.back();
    }
    logging::log(EventSeverity::kWarning,
                 "Cannot extrapolate trajectory point at targetStamp " + std::to_string(targetStamp.time_since_epoch().count()) +
                     " because the most recent point at " + std::to_string(points_.back().stamp_.time_since_epoch().count()) +
                     " far in the past (" + std::to_string(timeDifference) + "s > " + std::to_string(maxTimeDifferenceInSeconds) + "s).");
    return std::nullopt;
  }

  /* Exact match */
  // TODO for efficiency, it might make sense to return the exact match in the same loop as interpolation, instead of first searching for an
  // exact match and then iterating again for interpolation. --- IGNORE ---
  const std::size_t numPoints{points_.size()};
  for (std::size_t i = 0; i < numPoints; ++i) {
    if (points_[i].stamp_ == targetStamp) {
      return points_[i];
    }
  }

  /* Interpolation */
  for (std::size_t i = 1; i < numPoints; ++i) {
    const auto& older = points_[i - 1U];
    const auto& newer = points_[i];
    const bool isBetweenSamples{older.stamp_ < targetStamp && targetStamp < newer.stamp_};
    if (!isBetweenSamples) {
      continue;
    }

    return interpolate(older, newer, targetStamp);
  }

  logging::log(EventSeverity::kWarning, "Cannot interpolate trajectory point at stamp " +
                                            std::to_string(targetStamp.time_since_epoch().count()) +
                                            " because no trajectory points exist on both sides of the requested timestamp.");
  return std::nullopt;
}

}  // namespace spatial_atlas::kinematics
