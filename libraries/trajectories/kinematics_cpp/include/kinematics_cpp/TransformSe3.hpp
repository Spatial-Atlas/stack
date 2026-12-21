#pragma once

#include <optional>
#include <ostream>
#include <string>
#include <utility>

#include <Eigen/Geometry>

namespace spatial_atlas::kinematics {

/**
 * @brief A class representing a 3D rigid body transformation (SE(3)).
 *
 * This class encapsulates a 3D transformation, including translation and rotation,
 * between two coordinate frames. It supports operations such as multiplication,
 * division, inversion, and setting to identity.
 *
 * One special feature of this class is that it validates operations using coordinate frame IDs.
 * If the operations are wrongly formulated (e.g., mismatched frame IDs), it will throw
 * exceptions such as `std::invalid_argument`. This ensures correctness in transformations.
 *
 * @note If performance is a concern, an unsafe and fast operation API will be implemented
 * in the near future to bypass these validations.
 *
 * @tparam FloatingPointType The floating-point type used for calculations (e.g., float, double).
 */
template <typename FloatingPointType>
struct TransformSe3T {
  using TranslationVector = Eigen::Vector3<FloatingPointType>;
  using RotationQuaternion = Eigen::Quaternion<FloatingPointType>;
  using RotationMatrix = Eigen::Matrix<FloatingPointType, 3, 3>;
  using HomogeneousTransformationMatrix = Eigen::Matrix4<FloatingPointType>;

  /**
   * @brief Constructs a transformation between two frames.
   *
   * @param parentFrameId The ID of the parent frame.
   * @param childFrameId The ID of the child frame.
   * @param translation The translation vector (default is zero).
   * @param rotation The rotation quaternion (default is identity).
   */
  TransformSe3T(std::string parentFrameId, std::string childFrameId, TranslationVector translation = TranslationVector::Zero(),
                RotationQuaternion rotation = RotationQuaternion::Identity());

  /**
   * @brief Multiplies this transformation with another transformation.
   *
   * @param other The other transformation to multiply with.
   * @return The resulting transformation.
   * @throws std::invalid_argument If the child frame of this transformation does not match the parent frame of the other.
   */
  TransformSe3T operator*(const TransformSe3T& other) const;

  /**
   * @brief Divides this transformation by another transformation.
   *
   * @param other The other transformation to divide by.
   * @return The resulting transformation.
   * @throws std::invalid_argument If the child frames of the two transformations do not match.
   */
  TransformSe3T operator/(const TransformSe3T& other) const;

  /**
   * @brief Compares this transformation with another transformation for equality.
   *
   * @param other The other transformation to compare with.
   * @return True if the transformations are equal, false otherwise.
   */
  bool operator==(const TransformSe3T& other) const;

  /**
   * @brief Compares this transformation with another transformation for inequality.
   *
   * @param other The other transformation to compare with.
   * @return True if the transformations are not equal, false otherwise.
   */
  bool operator!=(const TransformSe3T& other) const;

  /**
   * @brief Checks if this transformation is approximately equal to another transformation within a specified tolerance.
   *
   * @param other The other transformation to compare with.
   * @param tolerance The tolerance for comparison (default is 1e-6).
   * @return True if the transformations are approximately equal, false otherwise.
   */
  bool isApproximatelyEqual(const TransformSe3T& other, FloatingPointType tolerance = static_cast<FloatingPointType>(1e-6)) const;

  /**
   * @brief Computes the inverse of this transformation.
   *
   * @return The inverse transformation.
   */
  TransformSe3T inverse() const;

  /**
   * @brief Sets this transformation to the identity transformation.
   */
  void setIdentity();

  /**
   * @brief Converts the provided transformation to a homogeneous transformation matrix.
   *
   * @param transform The transformation to convert.
   * @return The homogeneous transformation matrix representing the provided transformation.
   */
  static HomogeneousTransformationMatrix convertToHomogeneousTransformationMatrix(const TransformSe3T& transform);

  /**
   * @brief Converts a homogeneous transformation matrix to a TransformSe3T.
   *
   * @param parentFrameId The ID of the parent frame.
   * @param childFrameId The ID of the child frame.
   * @param matrix The homogeneous transformation matrix to convert.
   * @return The resulting TransformSe3T representing the transformation.
   */
  static TransformSe3T convertFromHomogeneousTransformationMatrix(std::string parentFrameId, std::string childFrameId,
                                                                  const HomogeneousTransformationMatrix& matrix);

  /**
   * @brief Builds algebraic notation symbol "T_parent_child" from frame IDs.
   *
   * @param parentFrameId Parent frame ID.
   * @param childFrameId Child frame ID.
   * @return Transform symbol.
   */
  static std::string buildTransformSymbol(const std::string& parentFrameId, const std::string& childFrameId);

  /**
   * @brief Extracts {parentFrameId, childFrameId} from algebraic notation "T_parent_child".
   *
   * @param transformId Algebraic transform id.
   * @return Parsed pair if valid; std::nullopt otherwise.
   */
  static std::optional<std::pair<std::string, std::string>> extractFrameIdsFromAlgebraicNotation(const std::string& transformId);

  friend std::ostream& operator<<(std::ostream& stream, const TransformSe3T& transform) {
    stream << "TransformSe3T"                                                                                                     // NOLINT
           << "(\n Transform Symbol: " << TransformSe3T::buildTransformSymbol(transform.parentFrameId_, transform.childFrameId_)  // NOLINT
           << "\n Translation: [" << transform.translation_.transpose() << "]"                                                    // NOLINT
           << "\n Rotation: [" << transform.rotation_.coeffs().transpose() << "]"                                                 // NOLINT
           << "\n)";                                                                                                              // NOLINT
    return stream;
  }

  std::string parentFrameId_;
  std::string childFrameId_;
  TranslationVector translation_{TranslationVector::Zero()};
  RotationQuaternion rotation_{RotationQuaternion::Identity()};
};

}  // namespace spatial_atlas::kinematics

#include "kinematics_cpp/TransformSe3.tpp"
