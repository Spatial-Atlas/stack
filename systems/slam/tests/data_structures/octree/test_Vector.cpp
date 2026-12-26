#include <gtest/gtest.h>

#include <limits>

#include "slam/data_structures/Vector.hpp"

namespace spatial_atlas::slam {

TEST(VectorTest, DefaultConstructor) {
  Vector vector;
  EXPECT_EQ(vector.x_, 0);
  EXPECT_EQ(vector.y_, 0);
  EXPECT_EQ(vector.z_, 0);
}

TEST(VectorTest, Addition) {
  Vector vectorA{1, 2, 3};  // NOLINT
  Vector vectorB{4, 5, 6};  // NOLINT
  Vector vectorC = vectorA + vectorB;
  EXPECT_EQ(vectorC.x_, 5);
  EXPECT_EQ(vectorC.y_, 7);
  EXPECT_EQ(vectorC.z_, 9);
}

TEST(VectorTest, Subtraction) {
  Vector vectorA{5, 7, 9};  // NOLINT
  Vector vectorB{1, 2, 3};  // NOLINT
  Vector vectorC = vectorA - vectorB;
  EXPECT_EQ(vectorC.x_, 4);
  EXPECT_EQ(vectorC.y_, 5);
  EXPECT_EQ(vectorC.z_, 6);
}

TEST(VectorTest, ScalarMultiplication) {
  Vector vectorA{1, -2, 3};  // NOLINT
  FloatingPointType scalar{2.5};
  Vector vectorC = vectorA * scalar;
  EXPECT_DOUBLE_EQ(vectorC.x_, 2.5);
  EXPECT_DOUBLE_EQ(vectorC.y_, -5.0);
  EXPECT_DOUBLE_EQ(vectorC.z_, 7.5);
}

TEST(VectorTest, Equality) {
  Vector vectorA{1, 2, 3};  // NOLINT
  Vector vectorB{1, 2, 3};  // NOLINT
  Vector vectorC{3, 2, 1};  // NOLINT
  EXPECT_TRUE(vectorA == vectorB);
  EXPECT_FALSE(vectorA == vectorC);
  EXPECT_TRUE(vectorA != vectorC);
  EXPECT_FALSE(vectorA != vectorB);
}

TEST(VectorTest, IsFiniteReturnsTrueForFiniteComponents) {
  const Vector finiteVector{1.0F, -2.0F, 3.5F};

  EXPECT_TRUE(isFinite(finiteVector));
}

TEST(VectorTest, IsFiniteReturnsFalseForInfiniteOrNanComponents) {
  const FloatingPointType positiveInfinity{std::numeric_limits<FloatingPointType>::infinity()};
  const FloatingPointType quietNan{std::numeric_limits<FloatingPointType>::quiet_NaN()};
  const Vector vectorWithInfinity{positiveInfinity, 0.0F, 0.0F};
  const Vector vectorWithNan{0.0F, quietNan, 0.0F};

  EXPECT_FALSE(isFinite(vectorWithInfinity));
  EXPECT_FALSE(isFinite(vectorWithNan));
}

}  // namespace spatial_atlas::slam
