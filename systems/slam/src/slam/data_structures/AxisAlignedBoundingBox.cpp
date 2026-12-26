#include "slam/data_structures/AxisAlignedBoundingBox.hpp"

#include <algorithm>

#include "slam/data_structures/Vector.hpp"
#include "slam/data_structures/typedefs.hpp"

namespace spatial_atlas::slam {

AxisAlignedBoundingBox::AxisAlignedBoundingBox(FloatingPointType sideLength)
    : min_{computeMinCorner(sideLength)}, max_{computeMaxCorner(sideLength)} {
  cachedCenter_ = computeMidPoint(min_, max_);
}

AxisAlignedBoundingBox::AxisAlignedBoundingBox(Vector min, Vector max) : min_(min), max_(max) {
  cachedCenter_ = computeMidPoint(min_, max_);
}

Vector AxisAlignedBoundingBox::computeMinCorner(FloatingPointType sideLength) {
  return Vector{-sideLength * 0.5f, -sideLength * 0.5f, -sideLength * 0.5f};  // NOLINT(cppcoreguidelines-avoid-magic-numbers)
}

Vector AxisAlignedBoundingBox::computeMaxCorner(FloatingPointType sideLength) {
  return Vector{sideLength * 0.5f, sideLength * 0.5f, sideLength * 0.5f};  // NOLINT(cppcoreguidelines-avoid-magic-numbers)
}

/// @brief Returns true if point is inside box (inclusive).
bool AxisAlignedBoundingBox::contains(const Vector& point) const {
  return (point.x_ >= min_.x_ && point.x_ <= max_.x_)      // NOLINT
         && (point.y_ >= min_.y_ && point.y_ <= max_.y_)   // NOLINT
         && (point.z_ >= min_.z_ && point.z_ <= max_.z_);  // NOLINT
}

void AxisAlignedBoundingBox::expandToInclude(const Vector& point) {
  min_.x_ = std::min(min_.x_, point.x_);
  min_.y_ = std::min(min_.y_, point.y_);
  min_.z_ = std::min(min_.z_, point.z_);
  max_.x_ = std::max(max_.x_, point.x_);
  max_.y_ = std::max(max_.y_, point.y_);
  max_.z_ = std::max(max_.z_, point.z_);
  cachedCenter_ = computeMidPoint(min_, max_);
}

bool AxisAlignedBoundingBox::overlaps(const AxisAlignedBoundingBox& other) const {
  return min_.x_ <= other.max_.x_     // NOLINT
         && max_.x_ >= other.min_.x_  // NOLINT
         && min_.y_ <= other.max_.y_  // NOLINT
         && max_.y_ >= other.min_.y_  // NOLINT
         && min_.z_ <= other.max_.z_  // NOLINT
         && max_.z_ >= other.min_.z_;
}

/// @brief Center of the box.
const Vector& AxisAlignedBoundingBox::center() const {
  return cachedCenter_;
}

FloatingPointType AxisAlignedBoundingBox::computeDistanceToBounds(FloatingPointType value, FloatingPointType lowerBound,
                                                                  FloatingPointType upperBound) {
  return std::max(lowerBound - value, std::max(value - upperBound, 0.0f));  // NOLINT(cppcoreguidelines-avoid-magic-numbers)
}

/// @brief Squared distance from point to AABB (0 if inside).
FloatingPointType AxisAlignedBoundingBox::computeSquaredDistanceToPoint(const Vector& point) const {
  const FloatingPointType dx{computeDistanceToBounds(point.x_, min_.x_, max_.x_)};
  const FloatingPointType dy{computeDistanceToBounds(point.y_, min_.y_, max_.y_)};
  const FloatingPointType dz{computeDistanceToBounds(point.z_, min_.z_, max_.z_)};
  return dx * dx + dy * dy + dz * dz;
}

bool AxisAlignedBoundingBox::overlapsSphereWithSquaredRadius(const Vector& center, FloatingPointType radiusSquared) const {
  return computeSquaredDistanceToPoint(center) <= radiusSquared;
}

bool AxisAlignedBoundingBox::containsSphereWithSquaredRadius(const Vector& center, FloatingPointType radiusSquared) const {
  const FloatingPointType dxMin{center.x_ - min_.x_};
  const FloatingPointType dxMax{max_.x_ - center.x_};
  const FloatingPointType dyMin{center.y_ - min_.y_};
  const FloatingPointType dyMax{max_.y_ - center.y_};
  const FloatingPointType dzMin{center.z_ - min_.z_};
  const FloatingPointType dzMax{max_.z_ - center.z_};

  if (dxMin < 0 || dxMax < 0 || dyMin < 0 || dyMax < 0 || dzMin < 0 || dzMax < 0) {
    return false;
  }

  const FloatingPointType minMargin{std::min({dxMin, dxMax, dyMin, dyMax, dzMin, dzMax})};
  return radiusSquared <= minMargin * minMargin;
}

}  // namespace spatial_atlas::slam
