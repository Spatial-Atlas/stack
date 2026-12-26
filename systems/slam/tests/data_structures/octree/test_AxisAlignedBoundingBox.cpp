#include <gtest/gtest.h>
#include "slam/data_structures/AxisAlignedBoundingBox.hpp"

namespace spatial_atlas::slam {

// NOLINTBEGIN(cppcoreguidelines-avoid-magic-numbers)

TEST(AxisAlignedBoundingBoxTest, ComputeSquaredDistance_InsideBox) {
  AxisAlignedBoundingBox box(Vector(0, 0, 0), Vector(10, 10, 10));
  Vector point(5, 5, 5);

  EXPECT_EQ(box.computeSquaredDistanceToPoint(point), 0.0);
}

TEST(AxisAlignedBoundingBoxTest, ComputeSquaredDistance_OutsideBox) {
  AxisAlignedBoundingBox box(Vector(0, 0, 0), Vector(10, 10, 10));
  Vector point(15, 15, 15);

  EXPECT_EQ(box.computeSquaredDistanceToPoint(point), 75.0);
}

TEST(AxisAlignedBoundingBoxTest, OverlapsSphereWithSquaredRadius) {
  const AxisAlignedBoundingBox box(Vector(0, 0, 0), Vector(10, 10, 10));
  const Vector sphereCenter(12, 5, 5);
  const FloatingPointType overlappingRadiusSquared{4.0F};
  const FloatingPointType separatedRadiusSquared{1.0F};

  EXPECT_TRUE(box.overlapsSphereWithSquaredRadius(sphereCenter, overlappingRadiusSquared));
  EXPECT_FALSE(box.overlapsSphereWithSquaredRadius(sphereCenter, separatedRadiusSquared));
}

TEST(AxisAlignedBoundingBoxTest, ContainsSphereWithSquaredRadius) {
  const AxisAlignedBoundingBox box(Vector(0, 0, 0), Vector(10, 10, 10));
  const Vector sphereCenter(5, 5, 5);
  const FloatingPointType containedRadiusSquared{25.0F};
  const FloatingPointType tooLargeRadiusSquared{36.0F};

  EXPECT_TRUE(box.containsSphereWithSquaredRadius(sphereCenter, containedRadiusSquared));
  EXPECT_FALSE(box.containsSphereWithSquaredRadius(sphereCenter, tooLargeRadiusSquared));
}

TEST(AxisAlignedBoundingBoxTest, ExpandToInclude) {
  AxisAlignedBoundingBox box(Vector(0, 0, 0), Vector(10, 10, 10));
  const Vector point(-2, 5, 12);
  const Vector expectedMin(-2, 0, 0);
  const Vector expectedMax(10, 10, 12);
  const Vector expectedCenter(4, 5, 6);

  box.expandToInclude(point);

  EXPECT_EQ(box.min_, expectedMin);
  EXPECT_EQ(box.max_, expectedMax);
  EXPECT_EQ(box.center(), expectedCenter);
}

// NOLINTEND(cppcoreguidelines-avoid-magic-numbers)

}  // namespace spatial_atlas::slam
