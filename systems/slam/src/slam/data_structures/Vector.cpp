#include "slam/data_structures/Vector.hpp"

#include <cmath>

namespace spatial_atlas::slam {

Vector Vector::operator+(const Vector& other) const {
  return {x_ + other.x_, y_ + other.y_, z_ + other.z_};
}
Vector Vector::operator*(FloatingPointType scalar) const {
  return {x_ * scalar, y_ * scalar, z_ * scalar};
}
Vector Vector::operator-(const Vector& other) const {
  return *this + (other * -1.0);  // NOLINT(cppcoreguidelines-avoid-magic-numbers)
}
bool Vector::operator==(const Vector& other) const {
  return x_ == other.x_ && y_ == other.y_ && z_ == other.z_;
}
bool Vector::operator!=(const Vector& other) const {
  return !(*this == other);
}

Vector computeMidPoint(const Vector& vectorA, const Vector& vectorB) {
  // NOLINTBEGIN(cppcoreguidelines-avoid-magic-numbers)
  return Vector{0.5f * (vectorA.x_ + vectorB.x_), 0.5f * (vectorA.y_ + vectorB.y_), 0.5f * (vectorA.z_ + vectorB.z_)};
  // NOLINTEND(cppcoreguidelines-avoid-magic-numbers)
}

FloatingPointType computeSquaredDistance(const Vector& a, const Vector& b) {
  const FloatingPointType dx{a.x_ - b.x_};
  const FloatingPointType dy{a.y_ - b.y_};
  const FloatingPointType dz{a.z_ - b.z_};
  return dx * dx + dy * dy + dz * dz;
}

bool isFinite(const Vector& vector) {
  return std::isfinite(vector.x_) && std::isfinite(vector.y_) && std::isfinite(vector.z_);
}

}  // namespace spatial_atlas::slam
