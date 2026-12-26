#pragma once

#include "slam/data_structures/typedefs.hpp"

namespace spatial_atlas::slam {

/** 3D vector class for SLAM data structures. */
struct Vector {
  Vector operator+(const Vector& other) const;
  Vector operator*(FloatingPointType scalar) const;
  Vector operator-(const Vector& other) const;
  bool operator==(const Vector& other) const;
  bool operator!=(const Vector& other) const;

  FloatingPointType x_{0};
  FloatingPointType y_{0};
  FloatingPointType z_{0};
};

/**
 * @brief Computes the midpoint between two vectors.
 *
 * @param vectorA First vector.
 * @param vectorB Second vector.
 * @return Midpoint of vectorA and vectorB.
 */
Vector computeMidPoint(const Vector& vectorA, const Vector& vectorB);

/**
 * @brief Computes the squared Euclidean distance between two vectors.
 *
 * @param a First vector.
 * @param b Second vector.
 * @return Squared distance between a and b.
 */
FloatingPointType computeSquaredDistance(const Vector& a, const Vector& b);

/**
 * @brief Checks whether all vector components are finite numbers.
 */
bool isFinite(const Vector& vector);

}  // namespace spatial_atlas::slam
