#include <gtest/gtest.h>

#include <sstream>

#include "kinematics_cpp/TransformSe3.hpp"

using FloatingPointType = float;
constexpr FloatingPointType kRotationTolerance{1e-6f};

extern template struct spatial_atlas::kinematics::TransformSe3T<FloatingPointType>;
using TransformSe3f = spatial_atlas::kinematics::TransformSe3T<FloatingPointType>;

// NOLINTBEGIN(cppcoreguidelines-avoid-magic-numbers, readability-magic-numbers, bugprone-unchecked-optional-access)

TEST(TransformSe3Test, Constructor) {
  const TransformSe3f T_world_robot("world", "robot");
  EXPECT_EQ(T_world_robot.parentFrameId_, "world");
  EXPECT_EQ(T_world_robot.childFrameId_, "robot");
  EXPECT_EQ(T_world_robot.translation_, TransformSe3f::TranslationVector::Zero());
  EXPECT_EQ(T_world_robot.rotation_, TransformSe3f::RotationQuaternion::Identity());
}

TEST(TransformSe3Test, ConstructorThrowsWithEmptyFrames) {
  EXPECT_THROW(TransformSe3f T_empty_frames("", ""), std::invalid_argument);
}

TEST(TransformSe3Test, Multiplication) {
  const TransformSe3f T_world_robot("world", "robot", {1.0, 2.0, 3.0}, TransformSe3f::RotationQuaternion::Identity());
  const TransformSe3f T_robot_camera("robot", "camera", {0.0, 1.0, 0.0}, TransformSe3f::RotationQuaternion::Identity());

  const TransformSe3f T_world_camera{T_world_robot * T_robot_camera};

  EXPECT_EQ(T_world_camera.parentFrameId_, "world");
  EXPECT_EQ(T_world_camera.childFrameId_, "camera");
  EXPECT_EQ(T_world_camera.translation_, TransformSe3f::TranslationVector(1.0, 3.0, 3.0));
  EXPECT_EQ(T_world_camera.rotation_, TransformSe3f::RotationQuaternion::Identity());
}

TEST(TransformSe3Test, MultiplicationThrowsWithInvalidFrames) {
  const TransformSe3f T_world_robot("world", "robot", {1.0, 2.0, 3.0}, TransformSe3f::RotationQuaternion::Identity());
  const TransformSe3f T_camera_sensor("camera", "sensor", {0.0, 1.0, 0.0}, TransformSe3f::RotationQuaternion::Identity());

  EXPECT_THROW({ TransformSe3f T_invalid = T_world_robot * T_camera_sensor; }, std::invalid_argument);
}

TEST(TransformSe3Test, Division) {
  const TransformSe3f T_world_robot("world", "robot", {1.0, 2.0, 3.0}, TransformSe3f::RotationQuaternion::Identity());
  const TransformSe3f T_odometry_robot("odometry", "robot", {1.0, 0.0, 0.0}, TransformSe3f::RotationQuaternion::Identity());

  const TransformSe3f T_world_odometry{T_world_robot / T_odometry_robot};

  EXPECT_EQ(T_world_odometry.parentFrameId_, "world");
  EXPECT_EQ(T_world_odometry.childFrameId_, "odometry");
  EXPECT_EQ(T_world_odometry.translation_, TransformSe3f::TranslationVector(0.0, 2.0, 3.0));
  EXPECT_EQ(T_world_odometry.rotation_, TransformSe3f::RotationQuaternion::Identity());
}

TEST(TransformSe3Test, DivisionThrowsWithInvalidFrames) {
  const TransformSe3f T_world_robot("world", "robot", {1.0, 2.0, 3.0}, TransformSe3f::RotationQuaternion::Identity());
  const TransformSe3f T_camera_sensor("camera", "sensor", {0.0, 1.0, 0.0}, TransformSe3f::RotationQuaternion::Identity());

  EXPECT_THROW({ TransformSe3f T_invalid = T_world_robot / T_camera_sensor; }, std::invalid_argument);
}

TEST(TransformSe3Test, EqualityOperator) {
  const TransformSe3f T_world_robot_1("world", "robot", {1.0, 2.0, 3.0}, TransformSe3f::RotationQuaternion::Identity());
  const TransformSe3f T_world_robot_2("world", "robot", {1.0, 2.0, 3.0}, TransformSe3f::RotationQuaternion::Identity());
  const TransformSe3f T_world_robot_different_translation("world", "robot", {2.0, 3.0, 4.0}, TransformSe3f::RotationQuaternion::Identity());
  const TransformSe3f T_world_robot_different_rotation("world", "robot", {1.0, 2.0, 3.0},
                                                       TransformSe3f::RotationQuaternion(0.0, 0.0, 1.0, 0.0));
  const TransformSe3f T_odometry_robot("odometry", "robot", {1.0, 2.0, 3.0}, TransformSe3f::RotationQuaternion::Identity());

  // Equality
  EXPECT_TRUE(T_world_robot_1 == T_world_robot_2);
  EXPECT_FALSE(T_world_robot_1 == T_world_robot_different_translation);
  EXPECT_FALSE(T_world_robot_1 == T_world_robot_different_rotation);
  EXPECT_FALSE(T_world_robot_1 == T_odometry_robot);

  // Inequality
  EXPECT_FALSE(T_world_robot_1 != T_world_robot_2);
  EXPECT_TRUE(T_world_robot_1 != T_world_robot_different_translation);
  EXPECT_TRUE(T_world_robot_1 != T_world_robot_different_rotation);
  EXPECT_TRUE(T_world_robot_1 != T_odometry_robot);
}

TEST(TransformSe3Test, ApproximateEquality) {
  const TransformSe3f T_world_robot_1("world", "robot", {1.0, 2.0, 3.0}, TransformSe3f::RotationQuaternion::Identity());
  const TransformSe3f T_world_robot_2("world", "robot", {1.0 + 1e-7, 2.0 - 1e-7, 3.0 + 1e-7});
  const TransformSe3f T_world_robot_different_translation("world", "robot", {1.0, 2.0, 3.1}, TransformSe3f::RotationQuaternion::Identity());
  const TransformSe3f T_world_robot_different_rotation("world", "robot", {1.0, 2.0, 3.0},
                                                       TransformSe3f::RotationQuaternion(0.0, 0.0, 1.0, 0.0));

  EXPECT_TRUE(T_world_robot_1.isApproximatelyEqual(T_world_robot_2, 1e-5));
  EXPECT_FALSE(T_world_robot_1.isApproximatelyEqual(T_world_robot_different_translation, 1e-5));
  EXPECT_FALSE(T_world_robot_1.isApproximatelyEqual(T_world_robot_different_rotation, 1e-5));
}

TEST(TransformSe3Test, Inverse) {
  const TransformSe3f::TranslationVector translation(1.0, 2.0, 3.0);
  const TransformSe3f::RotationQuaternion rotation{TransformSe3f::RotationQuaternion::UnitRandom()};
  const TransformSe3f T_world_robot("world", "robot", translation, rotation);

  const TransformSe3f T_robot_world{T_world_robot.inverse()};

  EXPECT_EQ(T_robot_world.parentFrameId_, "robot");
  EXPECT_EQ(T_robot_world.childFrameId_, "world");
  EXPECT_EQ(T_robot_world.translation_, -1.0 * (rotation.inverse() * translation));
  EXPECT_TRUE(T_robot_world.rotation_.toRotationMatrix().isApprox(rotation.inverse().toRotationMatrix(), kRotationTolerance));
}

TEST(TransformSe3Test, SetIdentity) {
  TransformSe3f T_world_robot("world", "robot", {1.0, 2.0, 3.0}, TransformSe3f::RotationQuaternion(0.0, 0.0, 0.0, 1.0));

  T_world_robot.setIdentity();

  EXPECT_EQ(T_world_robot.translation_, TransformSe3f::TranslationVector::Zero());
  EXPECT_EQ(T_world_robot.rotation_, TransformSe3f::RotationQuaternion::Identity());
}

TEST(TransformSe3Test, ConvertToHomogeneousTransformationMatrix) {
  const TransformSe3f T_world_robot("world", "robot", {1.0, 2.0, 3.0}, TransformSe3f::RotationQuaternion::UnitRandom());

  const TransformSe3f::HomogeneousTransformationMatrix matrix = TransformSe3f::convertToHomogeneousTransformationMatrix(T_world_robot);

  EXPECT_EQ(matrix(0, 3), T_world_robot.translation_.x());
  EXPECT_EQ(matrix(1, 3), T_world_robot.translation_.y());
  EXPECT_EQ(matrix(2, 3), T_world_robot.translation_.z());
  EXPECT_TRUE((matrix.template block<3, 3>(0, 0).isApprox(T_world_robot.rotation_.toRotationMatrix())));
}

TEST(TransformSe3Test, ConvertFromHomogeneousTransformationMatrix) {
  const TransformSe3f::TranslationVector translation(1.0, 2.0, 3.0);
  const TransformSe3f::RotationQuaternion rotation{TransformSe3f::RotationQuaternion::UnitRandom()};

  TransformSe3f::HomogeneousTransformationMatrix matrix{TransformSe3f::HomogeneousTransformationMatrix::Identity()};
  matrix.template block<3, 3>(0, 0) = rotation.toRotationMatrix();
  matrix.template block<3, 1>(0, 3) = translation;

  const TransformSe3f T_world_robot{TransformSe3f::convertFromHomogeneousTransformationMatrix("world", "robot", matrix)};

  EXPECT_EQ(T_world_robot.parentFrameId_, "world");
  EXPECT_EQ(T_world_robot.childFrameId_, "robot");
  EXPECT_EQ(T_world_robot.translation_, translation);
  // The rotation can be approximated by the original rotation or its negative (due to quaternion double cover).
  EXPECT_TRUE(T_world_robot.rotation_.isApprox(rotation) ||
              T_world_robot.rotation_.isApprox(TransformSe3f::RotationQuaternion(-1.0 * rotation.coeffs())));
}

TEST(TransformSe3Test, ExtractFrameIdsFromAlgebraicNotation) {
  const auto parsed = TransformSe3f::extractFrameIdsFromAlgebraicNotation("T_map_robot");
  ASSERT_TRUE(parsed.has_value());
  EXPECT_EQ(parsed->first, "map");
  EXPECT_EQ(parsed->second, "robot");
}

TEST(TransformSe3Test, ExtractFrameIdsFromAlgebraicNotationInvalidPrefix) {
  const auto parsed = TransformSe3f::extractFrameIdsFromAlgebraicNotation("map_robot");
  EXPECT_FALSE(parsed.has_value());
}

TEST(TransformSe3Test, ExtractFrameIdsFromAlgebraicNotationInvalidFormat) {
  EXPECT_FALSE(TransformSe3f::extractFrameIdsFromAlgebraicNotation("T_map").has_value());
  EXPECT_FALSE(TransformSe3f::extractFrameIdsFromAlgebraicNotation("T_map_robot_extra").has_value());
  EXPECT_FALSE(TransformSe3f::extractFrameIdsFromAlgebraicNotation("T__robot").has_value());
  EXPECT_FALSE(TransformSe3f::extractFrameIdsFromAlgebraicNotation("T_map_").has_value());
}

TEST(TransformSe3Test, BuildTransformSymbol) {
  EXPECT_EQ(TransformSe3f::buildTransformSymbol("map", "robot"), "T_map_robot");
}

TEST(TransformSe3Test, BuildTransformSymbolThrowsOnEmptyFrames) {
  EXPECT_THROW(TransformSe3f::buildTransformSymbol("", "robot"), std::invalid_argument);
  EXPECT_THROW(TransformSe3f::buildTransformSymbol("map", ""), std::invalid_argument);
}

TEST(TransformSe3Test, StreamOperatorPrintsTransformSymbol) {
  const TransformSe3f T_map_robot("map", "robot");
  std::ostringstream oss;
  oss << T_map_robot;
  EXPECT_NE(oss.str().find("Transform Symbol: T_map_robot"), std::string::npos);
}

// NOLINTEND(cppcoreguidelines-avoid-magic-numbers, readability-magic-numbers, bugprone-unchecked-optional-access)
