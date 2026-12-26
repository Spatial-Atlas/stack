#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "slam/data_structures/octree/Octree.hpp"

namespace spatial_atlas::slam::octree {

TEST(OctreeTest, InsertAndRetrievePoints) {
  Octree octree(Octree::Parameters{});
  Voxel point1{Vector(1, 1, 1), Vector(0, 0, 1)};
  Voxel point2{Vector(2, 2, 2), Vector(0, 0, 1)};

  EXPECT_TRUE(octree.insert(point1));
  EXPECT_TRUE(octree.insert(point2));

  auto points = octree.collectLeafPoints();
  ASSERT_EQ(points.size(), 2);
  EXPECT_EQ(points[0]->position_, Vector(1, 1, 1));
  EXPECT_EQ(points[1]->position_, Vector(2, 2, 2));
}

TEST(OctreeTest, InsertReturnsFalseForPointOutsideBoundsAndDoesNotChangeSize) {
  Octree octree(Octree::Parameters{});
  const size_t expectedNumPoints{0U};
  const Voxel pointOutsideBounds{Vector(1000.0F, 0.0F, 0.0F), Vector(0.0F, 0.0F, 1.0F)};

  const bool inserted = octree.insert(pointOutsideBounds);

  EXPECT_FALSE(inserted);
  EXPECT_EQ(octree.numPoints_, expectedNumPoints);
  EXPECT_TRUE(octree.collectLeafPoints().empty());
}

TEST(OctreeTest, ClearRemovesAllPointsAndResetsCounter) {
  Octree octree(Octree::Parameters{});
  const Voxel point1{Vector(1.0F, 1.0F, 1.0F), Vector(0.0F, 0.0F, 1.0F)};
  const Voxel point2{Vector(2.0F, 2.0F, 2.0F), Vector(0.0F, 0.0F, 1.0F)};
  const size_t expectedNumPointsAfterClear{0U};

  ASSERT_TRUE(octree.insert(point1));
  ASSERT_TRUE(octree.insert(point2));
  ASSERT_EQ(octree.numPoints_, 2U);

  octree.clear();

  EXPECT_EQ(octree.numPoints_, expectedNumPointsAfterClear);
  EXPECT_TRUE(octree.collectLeafPoints().empty());
}

TEST(OctreeTest, CollectLeafPointsReturnsOnlyPointsInsideRegionWhenRegionIsProvided) {
  Octree octree(Octree::Parameters{});
  const Voxel pointInsideRegion{Vector(1.0F, 1.0F, 1.0F), Vector(0.0F, 0.0F, 1.0F)};
  const Voxel pointOutsideRegion{Vector(10.0F, 10.0F, 10.0F), Vector(0.0F, 0.0F, 1.0F)};
  const AxisAlignedBoundingBox region(Vector(0.0F, 0.0F, 0.0F), Vector(2.0F, 2.0F, 2.0F));
  const size_t expectedNumPointsInRegion{1U};

  ASSERT_TRUE(octree.insert(pointInsideRegion));
  ASSERT_TRUE(octree.insert(pointOutsideRegion));

  const std::vector<Voxel*> pointsInRegion = octree.collectLeafPoints(region);

  ASSERT_EQ(pointsInRegion.size(), expectedNumPointsInRegion);
  EXPECT_EQ(pointsInRegion.front()->position_, pointInsideRegion.position_);
  EXPECT_EQ(pointsInRegion.front()->normal_, pointInsideRegion.normal_);
}

TEST(OctreeTest, ComputeMaxDepthMatchesLog2SideLengthOverResolution) {
  const AxisAlignedBoundingBox bounds(16.0F);
  const float resolution{1.0F};
  const uint32_t expectedMaxDepth{4U};

  const uint32_t maxDepth = Octree::Parameters::computeMaxDepth(bounds, resolution);

  EXPECT_EQ(maxDepth, expectedMaxDepth);
}

TEST(OctreeTest, InsertRecursiveRejectsPointOutsideNodeAabb) {
  Octree octree(Octree::Parameters{});
  Octree::Node childNode{Octree::computeChildBounds(octree.parameters_.rootAabb_, 0), 1U, octree.root_.get()};
  const Voxel pointOutsideChildButInsideRoot{Vector{10.0F, 10.0F, 10.0F}, Vector{0.0F, 0.0F, 1.0F}};

  const bool wasInserted{octree.insertRecursive(childNode, Voxel{pointOutsideChildButInsideRoot})};

  EXPECT_FALSE(wasInserted);
}

}  // namespace spatial_atlas::slam::octree
