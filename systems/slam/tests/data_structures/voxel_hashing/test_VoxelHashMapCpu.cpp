#include <gtest/gtest.h>

#include <stdexcept>
#include <vector>

#include "slam/data_structures/voxel_hashing/Knn.hpp"
#include "slam/data_structures/voxel_hashing/VoxelHashMapCpu.hpp"

namespace spatial_atlas::slam::voxel_hashing {

TEST(VoxelHashMapCpuTest, InsertAndRetrievePoints) {
  VoxelHashMapCpu map(VoxelHashMapCpu::Parameters{});
  const Voxel point1{Vector{1.0F, 1.0F, 1.0F}, Vector{0.0F, 0.0F, 1.0F}};
  const Voxel point2{Vector{2.0F, 2.0F, 2.0F}, Vector{0.0F, 0.0F, 1.0F}};
  const size_t expectedNumPoints{2U};

  EXPECT_TRUE(map.insert(point1));
  EXPECT_TRUE(map.insert(point2));

  const std::vector<Voxel*> points = map.collectAllPoints();
  ASSERT_EQ(points.size(), expectedNumPoints);
  EXPECT_EQ(map.numPoints_, expectedNumPoints);
}

TEST(VoxelHashMapCpuTest, InsertAcceptsPointsFarFromOrigin) {
  VoxelHashMapCpu map(VoxelHashMapCpu::Parameters{});
  const Voxel farAwayPoint{Vector{1000.0F, 0.0F, 0.0F}, Vector{0.0F, 0.0F, 1.0F}};
  const size_t expectedNumPoints{1U};

  const bool inserted{map.insert(farAwayPoint)};

  EXPECT_TRUE(inserted);
  EXPECT_EQ(map.numPoints_, expectedNumPoints);
  ASSERT_EQ(map.collectAllPoints().size(), expectedNumPoints);
  EXPECT_EQ(map.collectAllPoints().front()->position_, farAwayPoint.position_);
}

TEST(VoxelHashMapCpuTest, InsertKeepsExistingPointWhenVoxelIsAlreadyOccupied) {
  const FloatingPointType voxelSize{1.0F};
  VoxelHashMapCpu::Parameters parameters;
  parameters.voxelSize_ = voxelSize;
  VoxelHashMapCpu map(parameters);
  const Voxel firstPoint{Vector{0.1F, 0.1F, 0.1F}, Vector{0.0F, 0.0F, 1.0F}};
  const Voxel secondPointInSameVoxel{Vector{0.2F, 0.2F, 0.2F}, Vector{1.0F, 0.0F, 0.0F}};
  const size_t expectedNumPoints{1U};

  EXPECT_TRUE(map.insert(firstPoint));
  EXPECT_TRUE(map.insert(secondPointInSameVoxel));

  const std::vector<Voxel*> points = map.collectAllPoints();
  ASSERT_EQ(points.size(), expectedNumPoints);
  EXPECT_EQ(map.numPoints_, expectedNumPoints);
  EXPECT_EQ(points.front()->position_, firstPoint.position_);
  EXPECT_EQ(points.front()->normal_, firstPoint.normal_);
}

TEST(VoxelHashMapCpuTest, ClearRemovesAllPointsAndResetsCounter) {
  VoxelHashMapCpu map(VoxelHashMapCpu::Parameters{});
  const Voxel point{Vector{1.0F, 1.0F, 1.0F}, Vector{0.0F, 0.0F, 1.0F}};
  const size_t expectedNumPointsAfterClear{0U};

  ASSERT_TRUE(map.insert(point));

  map.clear();

  EXPECT_EQ(map.numPoints_, expectedNumPointsAfterClear);
  EXPECT_TRUE(map.collectAllPoints().empty());
  EXPECT_FALSE(map.occupiedAabb_);
}

TEST(VoxelHashMapCpuTest, CollectPointsReturnsOnlyPointsInsideRegionWhenRegionIsProvided) {
  VoxelHashMapCpu map(VoxelHashMapCpu::Parameters{});
  const Voxel pointInsideRegion{Vector{1.0F, 1.0F, 1.0F}, Vector{0.0F, 0.0F, 1.0F}};
  const Voxel pointOutsideRegion{Vector{10.0F, 10.0F, 10.0F}, Vector{0.0F, 0.0F, 1.0F}};
  const AxisAlignedBoundingBox region(Vector{0.0F, 0.0F, 0.0F}, Vector{2.0F, 2.0F, 2.0F});
  const size_t expectedNumPointsInRegion{1U};

  ASSERT_TRUE(map.insert(pointInsideRegion));
  ASSERT_TRUE(map.insert(pointOutsideRegion));

  const std::vector<Voxel*> pointsInRegion = map.collectPointsWithinRegion(region);

  ASSERT_EQ(pointsInRegion.size(), expectedNumPointsInRegion);
  EXPECT_EQ(pointsInRegion.front()->position_, pointInsideRegion.position_);
  EXPECT_EQ(pointsInRegion.front()->normal_, pointInsideRegion.normal_);
}

TEST(VoxelHashMapCpuTest, CollectPointsReturnsEmptyWhenRegionDoesNotOverlapOccupiedVoxels) {
  VoxelHashMapCpu::Parameters parameters;
  parameters.voxelSize_ = 0.1F;
  VoxelHashMapCpu map(parameters);
  const Voxel point{Vector{-49.75F, -49.75F, -1.0F}, Vector{0.0F, 0.0F, 1.0F}};
  const AxisAlignedBoundingBox farAwayRegion(Vector{-10.0F, -10.0F, -10.0F}, Vector{10.0F, 10.0F, 10.0F});

  ASSERT_TRUE(map.insert(point));

  EXPECT_TRUE(map.collectPointsWithinRegion(farAwayRegion).empty());
}

TEST(VoxelHashMapCpuTest, ComputesVoxelIndexWithFloorForNegativeCoordinates) {
  const FloatingPointType voxelSize{0.5F};
  VoxelHashMapCpu::Parameters parameters;
  parameters.voxelSize_ = voxelSize;
  VoxelHashMapCpu map(parameters);
  const GridIndex expectedIndex{-3, 2, 0};

  const GridIndex index = map.computeVoxelIndex(Vector{-1.1F, 1.0F, 0.0F});

  EXPECT_EQ(index, expectedIndex);
}

TEST(VoxelHashMapCpuTest, ComputesBlockIndexWithFloorForNegativeVoxelCoordinates) {
  VoxelHashMapCpu::Parameters parameters;
  parameters.voxelSize_ = 1.0F;
  VoxelHashMapCpu map(parameters);
  const GridIndex voxelIndex{-1, VoxelBlock::kNumVoxelsPerAxis - 1, VoxelBlock::kNumVoxelsPerAxis};
  const GridIndex expectedBlockIndex{-1, 0, 1};

  const GridIndex blockIndex = map.computeBlockIndex(voxelIndex);

  EXPECT_EQ(blockIndex, expectedBlockIndex);
}

TEST(VoxelHashMapCpuTest, ComputesLocalVoxelIndexInsideBlock) {
  VoxelHashMapCpu::Parameters parameters;
  parameters.voxelSize_ = 1.0F;
  VoxelHashMapCpu map(parameters);
  const VoxelBlock::LocalVoxelIndex expectedLocalVoxelIndex{VoxelBlock::kNumVoxelsPerBlock - 1U};

  const VoxelBlock::LocalVoxelIndex localVoxelIndex = map.computeLocalVoxelIndex(GridIndex{-1, -1, -1});

  EXPECT_EQ(localVoxelIndex, expectedLocalVoxelIndex);
}

TEST(VoxelHashMapCpuTest, InsertHashesVoxelBlocks) {
  VoxelHashMapCpu::Parameters parameters;
  parameters.voxelSize_ = 1.0F;
  VoxelHashMapCpu map(parameters);
  const Voxel point1{Vector{0.1F, 0.1F, 0.1F}, Vector{0.0F, 0.0F, 1.0F}};
  const Voxel point2{Vector{static_cast<float>(VoxelBlock::kNumVoxelsPerAxis) + 0.1F, 0.1F, 0.1F}, Vector{0.0F, 0.0F, 1.0F}};
  const size_t expectedNumBlocks{2U};
  const size_t expectedNumLocalVoxels{VoxelBlock::kNumVoxelsPerBlock};

  ASSERT_TRUE(map.insert(point1));
  ASSERT_TRUE(map.insert(point2));

  ASSERT_EQ(map.blocks_.size(), expectedNumBlocks);
  EXPECT_EQ(map.blocks_.begin()->second.voxels_.size(), expectedNumLocalVoxels);
}

TEST(VoxelHashMapCpuTest, InsertUpdatesOccupiedVoxelBounds) {
  VoxelHashMapCpu::Parameters parameters;
  parameters.voxelSize_ = 1.0F;
  VoxelHashMapCpu map(parameters);
  const Voxel minPoint{Vector{-2.1F, -1.1F, -0.1F}, Vector{0.0F, 0.0F, 1.0F}};
  const Voxel maxPoint{Vector{3.1F, 2.1F, 1.1F}, Vector{0.0F, 0.0F, 1.0F}};
  const Vector expectedMin{-2.1F, -1.1F, -0.1F};
  const Vector expectedMax{3.1F, 2.1F, 1.1F};

  ASSERT_TRUE(map.insert(minPoint));
  ASSERT_TRUE(map.insert(maxPoint));

  ASSERT_TRUE(map.occupiedAabb_);
  EXPECT_EQ(map.occupiedAabb_->min_, expectedMin);
  EXPECT_EQ(map.occupiedAabb_->max_, expectedMax);
}

TEST(VoxelHashMapCpuTest, MapConstructorRejectsInvalidVoxelSize) {
  const FloatingPointType invalidVoxelSize{0.0F};
  VoxelHashMapCpu::Parameters parameters;
  parameters.voxelSize_ = invalidVoxelSize;

  EXPECT_THROW(
      {
        VoxelHashMapCpu map(parameters);
        (void)map;
      },
      std::invalid_argument);
}

TEST(VoxelHashMapCpuTest, ConstructorRejectsInvalidKnnShellRadius) {
  VoxelHashMapCpu::Parameters parameters{};
  parameters.maxPrecomputedShellRadius_ = 0.0F;

  EXPECT_THROW(
      {
        VoxelHashMapCpu map(parameters);
        (void)map;
      },
      std::invalid_argument);
}

TEST(VoxelHashMapCpuTest, SearchWithinRadiusReturnsNearestNeighborsSortedByDistance) {
  const FloatingPointType voxelSize{0.2F};
  VoxelHashMapCpu::Parameters parameters;
  parameters.voxelSize_ = voxelSize;
  VoxelHashMapCpu map(parameters);
  const Voxel closestPoint{Vector{0.1F, 0.0F, 0.0F}, Vector{0.0F, 0.0F, 1.0F}};
  const Voxel secondClosestPoint{Vector{0.4F, 0.0F, 0.0F}, Vector{0.0F, 0.0F, 1.0F}};
  const Voxel thirdClosestPoint{Vector{0.9F, 0.0F, 0.0F}, Vector{0.0F, 0.0F, 1.0F}};
  const Vector query{0.0F, 0.0F, 0.0F};
  const size_t k{2U};
  const FloatingPointType radius{1.0F};
  const size_t expectedNumNeighbors{2U};
  const FloatingPointType expectedClosestSquaredDistance{0.01F};
  const FloatingPointType expectedSecondClosestSquaredDistance{0.16F};

  ASSERT_TRUE(map.insert(thirdClosestPoint));
  ASSERT_TRUE(map.insert(secondClosestPoint));
  ASSERT_TRUE(map.insert(closestPoint));

  const KnnResult result = Knn::searchWithinRadius(map, query, k, radius);

  ASSERT_EQ(result.size(), expectedNumNeighbors);
  EXPECT_EQ(result.point(0U)->position_, closestPoint.position_);
  EXPECT_EQ(result.point(1U)->position_, secondClosestPoint.position_);
  EXPECT_NEAR(result.squaredDistance(0U), expectedClosestSquaredDistance, 1.0e-6F);
  EXPECT_NEAR(result.squaredDistance(1U), expectedSecondClosestSquaredDistance, 1.0e-6F);
}

TEST(VoxelHashMapCpuTest, SearchWithinRadiusFiltersPointsOutsideRadius) {
  VoxelHashMapCpu::Parameters parameters;
  parameters.voxelSize_ = 1.0F;
  VoxelHashMapCpu map(parameters);
  const Voxel pointInsideRadius{Vector{0.4F, 0.0F, 0.0F}, Vector{0.0F, 0.0F, 1.0F}};
  const Voxel pointOutsideRadius{Vector{2.0F, 0.0F, 0.0F}, Vector{0.0F, 0.0F, 1.0F}};
  const Vector query{0.0F, 0.0F, 0.0F};
  const size_t k{3U};
  const FloatingPointType radius{1.0F};
  const size_t expectedNumNeighbors{1U};

  ASSERT_TRUE(map.insert(pointInsideRadius));
  ASSERT_TRUE(map.insert(pointOutsideRadius));

  const KnnResult result = Knn::searchWithinRadius(map, query, k, radius);

  ASSERT_EQ(result.size(), expectedNumNeighbors);
  EXPECT_EQ(result.point(0U)->position_, pointInsideRadius.position_);
}

TEST(VoxelHashMapCpuTest, SearchWithinRadiusReturnsEmptyWhenSearchRangeDoesNotOverlapOccupiedVoxels) {
  VoxelHashMapCpu::Parameters parameters;
  parameters.voxelSize_ = 0.1F;
  VoxelHashMapCpu map(parameters);
  const Voxel point{Vector{-49.75F, -49.75F, -1.0F}, Vector{0.0F, 0.0F, 1.0F}};
  const Vector farAwayQuery{0.0F, 0.0F, 0.0F};
  const size_t k{3U};
  const FloatingPointType radius{1.0F};

  ASSERT_TRUE(map.insert(point));

  EXPECT_TRUE(Knn::searchWithinRadius(map, farAwayQuery, k, radius).empty());
}

TEST(VoxelHashMapCpuTest, SearchWithinRadiusReturnsEmptyForInvalidArguments) {
  VoxelHashMapCpu map(VoxelHashMapCpu::Parameters{});
  const Voxel point{Vector{0.4F, 0.0F, 0.0F}, Vector{0.0F, 0.0F, 1.0F}};
  const Vector query{0.0F, 0.0F, 0.0F};
  const size_t invalidK{0U};
  const FloatingPointType invalidRadius{0.0F};

  ASSERT_TRUE(map.insert(point));

  EXPECT_TRUE(Knn::searchWithinRadius(map, query, invalidK, 1.0F).empty());
  EXPECT_TRUE(Knn::searchWithinRadius(map, query, 1U, invalidRadius).empty());
}

TEST(VoxelHashMapCpuTest, SearchWithinRadiusReturnsEmptyWhenKExceedsHeapCapacity) {
  VoxelHashMapCpu map(VoxelHashMapCpu::Parameters{});
  const Voxel point{Vector{0.4F, 0.0F, 0.0F}, Vector{0.0F, 0.0F, 1.0F}};
  const Vector query{0.0F, 0.0F, 0.0F};
  const size_t invalidK{KnnResult::kMaxCapacity + 1U};

  ASSERT_TRUE(map.insert(point));

  EXPECT_TRUE(Knn::searchWithinRadius(map, query, invalidK, 1.0F).empty());
}

TEST(VoxelHashMapCpuTest, SearchWithinRadiusReturnsEmptyWhenRadiusExceedsPrecomputedShellRange) {
  VoxelHashMapCpu map(VoxelHashMapCpu::Parameters{});
  const Voxel point{Vector{0.4F, 0.0F, 0.0F}, Vector{0.0F, 0.0F, 1.0F}};
  const Vector query{0.0F, 0.0F, 0.0F};
  const size_t k{1U};
  const FloatingPointType radius{2.0F};

  ASSERT_TRUE(map.insert(point));

  EXPECT_TRUE(Knn::searchWithinRadius(map, query, k, radius).empty());
}

TEST(VoxelHashMapCpuTest, InsertMarksNewlyInsertedPointDirty) {
  VoxelHashMapCpu map(VoxelHashMapCpu::Parameters{});
  const Voxel point{Vector{0.1F, 0.0F, 0.0F}, Vector{0.0F, 0.0F, 1.0F}};
  const size_t expectedNumDirtyPoints{1U};

  ASSERT_TRUE(map.insert(point));

  const std::vector<Voxel*> dirtyPoints{map.collectDirtyPoints()};
  ASSERT_EQ(dirtyPoints.size(), expectedNumDirtyPoints);
  EXPECT_EQ(dirtyPoints.front()->position_, point.position_);
}

TEST(VoxelHashMapCpuTest, ClearDirtyPointsRemovesDirtyVoxelMarks) {
  VoxelHashMapCpu map(VoxelHashMapCpu::Parameters{});
  const Voxel point{Vector{0.1F, 0.0F, 0.0F}, Vector{0.0F, 0.0F, 1.0F}};

  ASSERT_TRUE(map.insert(point));
  ASSERT_FALSE(map.collectDirtyPoints().empty());

  map.clearDirtyPoints();

  EXPECT_TRUE(map.collectDirtyPoints().empty());
}

}  // namespace spatial_atlas::slam::voxel_hashing
