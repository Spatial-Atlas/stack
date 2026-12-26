#pragma once

#include "slam/data_structures/Vector.hpp"
#include "slam/data_structures/typedefs.hpp"

namespace spatial_atlas::slam {

/** @brief Axis-aligned bounding box (AABB) in 3D space, defined by minimum and maximum corner points. */
struct AxisAlignedBoundingBox {
  /** Constructor that initializes a cubic AABB based on a side length
   * @param sideLength The length of each side of the cubic AABB, centered at the origin. [m]
   */
  explicit AxisAlignedBoundingBox(FloatingPointType sideLength);

  /** @brief  Constructor that initializes the box with given minimum and maximum corners.
   *  @remark We expect the values of min and max to represent a cubic, symmetric bounding box.
   */
  AxisAlignedBoundingBox(Vector min, Vector max);

  /// @brief Computes the minimum corner of a cubic AABB centered at the origin based on the given side length.
  static Vector computeMinCorner(FloatingPointType sideLength);
  /// @brief Computes the maximum corner of a cubic AABB centered at the origin based on the given side length.
  static Vector computeMaxCorner(FloatingPointType sideLength);

  /// @brief Returns true if point is inside box (inclusive).
  bool contains(const Vector& point) const;

  /// @brief Expand this box so that it contains the given point.
  void expandToInclude(const Vector& point);

  /// @brief Returns true if this box overlaps another box.
  bool overlaps(const AxisAlignedBoundingBox& other) const;

  /// @brief Center of the box.
  const Vector& center() const;

  /**
   * @brief Clamps a value between a lower and upper bound and returns the distance from the bound if outside.
   * @param value The value to clamp.
   * @param lowerBound The lower bound.
   * @param upperBound The upper bound.
   * @return The distance from the bound if the value is outside, otherwise 0.
   *
   * @remark Example: If value=5, lowerBound=0, upperBound=10, returns 0.
   *         If value=-2, lowerBound=0, upperBound=10, returns 2.
   *         If value=12, lowerBound=0, upperBound=10, returns 2.
   */
  static FloatingPointType computeDistanceToBounds(FloatingPointType value, FloatingPointType lowerBound, FloatingPointType upperBound);

  /// @brief Squared distance from point to AABB (0 if inside).
  FloatingPointType computeSquaredDistanceToPoint(const Vector& point) const;

  /// @brief Returns true if this box overlaps a sphere defined by center and squared radius.
  bool overlapsSphereWithSquaredRadius(const Vector& center, FloatingPointType radiusSquared) const;

  /// @brief Returns true if this box fully contains a sphere defined by center and squared radius.
  bool containsSphereWithSquaredRadius(const Vector& center, FloatingPointType radiusSquared) const;

  Vector min_;
  Vector max_;

  // We cache the center because it is often used in octree operations and computing it on the fly is costly.
  Vector cachedCenter_;
};

}  // namespace spatial_atlas::slam
