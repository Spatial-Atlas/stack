#pragma once

#include <stdexcept>

namespace spatial_atlas::kinematics {

template <typename FloatingPointType>
TransformSe3T<FloatingPointType>::TransformSe3T(std::string parentFrameId, std::string childFrameId, TranslationVector translation,
                                                RotationQuaternion rotation)
    : parentFrameId_(std::move(parentFrameId)), childFrameId_(std::move(childFrameId)), translation_(translation), rotation_(rotation) {
  if (parentFrameId_.empty()) {
    throw std::invalid_argument("Parent frame ID must not be empty.");
  }
  if (childFrameId_.empty()) {
    throw std::invalid_argument("Child frame ID must not be empty.");
  }

  rotation_.normalize();
}

// Multiplication operator
template <typename FloatingPointType>
TransformSe3T<FloatingPointType> TransformSe3T<FloatingPointType>::operator*(const TransformSe3T& other) const {
  if (childFrameId_ != other.parentFrameId_) {
    throw std::invalid_argument("Child frame of this transform ('" + childFrameId_ +
                                "') does not match parent frame of the other transform ('" + other.parentFrameId_ +
                                "'). Invalid multiplication.");
  }

  TranslationVector newTranslation_{translation_ + rotation_ * other.translation_};
  RotationQuaternion newRotation_{rotation_ * other.rotation_};
  return TransformSe3T(parentFrameId_, other.childFrameId_, newTranslation_, newRotation_);
}

// Division operator
template <typename FloatingPointType>
TransformSe3T<FloatingPointType> TransformSe3T<FloatingPointType>::operator/(const TransformSe3T& other) const {
  if (childFrameId_ != other.childFrameId_) {
    throw std::invalid_argument("Child frame of this transform ('" + childFrameId_ +
                                "') does not match child frame of the other transform ('" + other.childFrameId_ + "'). Invalid division.");
  }

  const TransformSe3T otherInverted{other.inverse()};
  return (*this) * otherInverted;
}

// Equality operator
template <typename FloatingPointType>
bool TransformSe3T<FloatingPointType>::operator==(const TransformSe3T& other) const {
  return parentFrameId_ == other.parentFrameId_   // NOLINT
         && childFrameId_ == other.childFrameId_  // NOLINT
         && translation_ == other.translation_    // NOLINT
         && rotation_ == other.rotation_;         // NOLINT
}

// Inequality operator
template <typename FloatingPointType>
bool TransformSe3T<FloatingPointType>::operator!=(const TransformSe3T& other) const {
  return !(*this == other);
}

// Approximate equality check
template <typename FloatingPointType>
bool TransformSe3T<FloatingPointType>::isApproximatelyEqual(const TransformSe3T& other, FloatingPointType tolerance) const {
  return parentFrameId_ == other.parentFrameId_                      // NOLINT
         && childFrameId_ == other.childFrameId_                     // NOLINT
         && (translation_ - other.translation_).norm() <= tolerance  // NOLINT
         && rotation_.isApprox(other.rotation_, tolerance);          // NOLINT
}

// Inverse function
template <typename FloatingPointType>
TransformSe3T<FloatingPointType> TransformSe3T<FloatingPointType>::inverse() const {
  RotationQuaternion inverseRotation{rotation_.inverse()};
  TranslationVector inverseTranslation{-(inverseRotation * translation_)};
  return TransformSe3T(childFrameId_, parentFrameId_, inverseTranslation, inverseRotation);
}

// Identity function
template <typename FloatingPointType>
void TransformSe3T<FloatingPointType>::setIdentity() {
  translation_.setZero();
  rotation_.setIdentity();
}

template <typename FloatingPointType>
typename TransformSe3T<FloatingPointType>::HomogeneousTransformationMatrix
TransformSe3T<FloatingPointType>::convertToHomogeneousTransformationMatrix(const TransformSe3T& transform) {
  HomogeneousTransformationMatrix matrix{HomogeneousTransformationMatrix::Identity()};
  matrix.template block<3, 1>(0, 3) = transform.translation_;
  matrix.template block<3, 3>(0, 0) = transform.rotation_.normalized().toRotationMatrix();
  return matrix;
}

template <typename FloatingPointType>
TransformSe3T<FloatingPointType> TransformSe3T<FloatingPointType>::convertFromHomogeneousTransformationMatrix(
    std::string parentFrameId, std::string childFrameId, const HomogeneousTransformationMatrix& matrix) {
  TranslationVector translation{matrix.template block<3, 1>(0, 3)};
  RotationQuaternion rotation{matrix.template block<3, 3>(0, 0)};
  rotation.normalize();
  return TransformSe3T(std::move(parentFrameId), std::move(childFrameId), translation, rotation);
}

template <typename FloatingPointType>
std::string TransformSe3T<FloatingPointType>::buildTransformSymbol(const std::string& parentFrameId, const std::string& childFrameId) {
  if (parentFrameId.empty() || childFrameId.empty()) {
    throw std::invalid_argument("Parent and child frame IDs must not be empty.");
  }
  return "T_" + parentFrameId + "_" + childFrameId;
}

template <typename FloatingPointType>
std::optional<std::pair<std::string, std::string>> TransformSe3T<FloatingPointType>::extractFrameIdsFromAlgebraicNotation(
    const std::string& transformId) {
  constexpr const char* kPrefix{"T_"};
  if (transformId.rfind(kPrefix, 0) != 0U) {
    return std::nullopt;
  }

  const std::string descriptor{transformId.substr(2)};
  const size_t separatorPos{descriptor.find('_')};
  if (separatorPos == std::string::npos || separatorPos == 0U || separatorPos == descriptor.size() - 1U) {
    return std::nullopt;
  }
  if (descriptor.find('_', separatorPos + 1) != std::string::npos) {
    return std::nullopt;
  }

  const std::string parentFrameId{descriptor.substr(0, separatorPos)};
  const std::string childFrameId{descriptor.substr(separatorPos + 1)};
  return std::make_pair(parentFrameId, childFrameId);
}

}  // namespace spatial_atlas::kinematics
