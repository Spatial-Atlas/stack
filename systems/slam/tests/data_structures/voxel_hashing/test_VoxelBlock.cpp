#include <gtest/gtest.h>

#include <vector>

#include "slam/data_structures/voxel_hashing/VoxelBlock.hpp"

namespace spatial_atlas::slam::voxel_hashing {

TEST(VoxelBlockTest, DefaultBlockHasNoOccupiedOrDirtyVoxels) {
  VoxelBlock block;

  // Collect occupied and dirty voxel indices using forEachLocalVoxel.
  std::vector<VoxelBlock::LocalVoxelIndex> occupiedIndices;
  std::vector<VoxelBlock::LocalVoxelIndex> dirtyIndices;
  block.forEachLocalVoxel(VoxelBlock::VoxelMaskType::kOccupied,
                          [&occupiedIndices](VoxelBlock::LocalVoxelIndex localVoxelIndex) { occupiedIndices.push_back(localVoxelIndex); });
  block.forEachLocalVoxel(VoxelBlock::VoxelMaskType::kDirty,
                          [&dirtyIndices](VoxelBlock::LocalVoxelIndex localVoxelIndex) { dirtyIndices.push_back(localVoxelIndex); });

  // Assert that there are no occupied or dirty voxels in the block.
  EXPECT_TRUE(occupiedIndices.empty());
  EXPECT_TRUE(dirtyIndices.empty());
  EXPECT_FALSE(block.checkAnyLocalVoxelIsDirty());
}

TEST(VoxelBlockTest, MarkLocalVoxelOccupiedSetsOnlyRequestedBit) {
  VoxelBlock block;

  // Mark a specific local voxel as occupied.
  const VoxelBlock::LocalVoxelIndex occupiedLocalVoxelIndex{5U};
  block.markLocalVoxelOccupied(occupiedLocalVoxelIndex);

  // Assert that the specific local voxel is marked as occupied, and neighboring voxels are not.
  EXPECT_TRUE(block.checkLocalVoxelIsOccupied(occupiedLocalVoxelIndex));
  EXPECT_FALSE(block.checkLocalVoxelIsOccupied(occupiedLocalVoxelIndex - 1U));
  EXPECT_FALSE(block.checkLocalVoxelIsOccupied(occupiedLocalVoxelIndex + 1U));
}

TEST(VoxelBlockTest, MarkLocalVoxelDirtySetsOnlyRequestedBit) {
  VoxelBlock block;

  // Mark a specific local voxel as dirty.
  const VoxelBlock::LocalVoxelIndex dirtyLocalVoxelIndex{7U};
  block.markLocalVoxelDirty(dirtyLocalVoxelIndex);

  // Assert that the specific local voxel is marked as dirty, and neighboring voxels are not.
  EXPECT_TRUE(block.checkAnyLocalVoxelIsDirty());
  EXPECT_TRUE(block.checkLocalVoxelIsDirty(dirtyLocalVoxelIndex));
  EXPECT_FALSE(block.checkLocalVoxelIsDirty(dirtyLocalVoxelIndex - 1U));
  EXPECT_FALSE(block.checkLocalVoxelIsDirty(dirtyLocalVoxelIndex + 1U));
}

TEST(VoxelBlockTest, ClearDirtyLocalVoxelsPreservesOccupancy) {
  VoxelBlock block;

  // Mark a specific local voxel as occupied and dirty.
  const VoxelBlock::LocalVoxelIndex localVoxelIndex{3U};
  block.markLocalVoxelOccupied(localVoxelIndex);
  block.markLocalVoxelDirty(localVoxelIndex);

  // Clear dirty local voxels.
  block.clearDirtyLocalVoxels();

  // Assert that the specific local voxel is still marked as occupied, but no longer dirty.
  EXPECT_TRUE(block.checkLocalVoxelIsOccupied(localVoxelIndex));
  EXPECT_FALSE(block.checkLocalVoxelIsDirty(localVoxelIndex));
  EXPECT_FALSE(block.checkAnyLocalVoxelIsDirty());
}

TEST(VoxelBlockTest, SupportsFirstAndLastLocalVoxelIndices) {
  VoxelBlock block;

  // Mark the first and last local voxels as occupied and dirty.
  const VoxelBlock::LocalVoxelIndex firstLocalVoxelIndex{0U};
  const VoxelBlock::LocalVoxelIndex lastLocalVoxelIndex{VoxelBlock::kNumVoxelsPerBlock - 1U};
  block.markLocalVoxelOccupied(firstLocalVoxelIndex);
  block.markLocalVoxelOccupied(lastLocalVoxelIndex);
  block.markLocalVoxelDirty(firstLocalVoxelIndex);
  block.markLocalVoxelDirty(lastLocalVoxelIndex);

  // Assert that the first and last local voxels are marked as occupied and dirty.
  EXPECT_TRUE(block.checkLocalVoxelIsOccupied(firstLocalVoxelIndex));
  EXPECT_TRUE(block.checkLocalVoxelIsOccupied(lastLocalVoxelIndex));
  EXPECT_TRUE(block.checkLocalVoxelIsDirty(firstLocalVoxelIndex));
  EXPECT_TRUE(block.checkLocalVoxelIsDirty(lastLocalVoxelIndex));
}

TEST(VoxelBlockTest, OccupiedIterationVisitsOnlySetBitsInAscendingIndexOrder) {
  VoxelBlock block;

  // Mark specific local voxels as occupied.
  const std::vector<VoxelBlock::LocalVoxelIndex> expectedOccupiedIndices{0U, 8U, VoxelBlock::kNumVoxelsPerBlock - 1U};
  for (VoxelBlock::LocalVoxelIndex localVoxelIndex : expectedOccupiedIndices) {
    block.markLocalVoxelOccupied(localVoxelIndex);
  }

  // Collect occupied voxel indices using forEachLocalVoxel.
  std::vector<VoxelBlock::LocalVoxelIndex> occupiedIndices;
  block.forEachLocalVoxel(VoxelBlock::VoxelMaskType::kOccupied,
                          [&occupiedIndices](VoxelBlock::LocalVoxelIndex localVoxelIndex) { occupiedIndices.push_back(localVoxelIndex); });

  // Assert that the collected occupied voxel indices match the expected indices.
  EXPECT_EQ(occupiedIndices, expectedOccupiedIndices);
}

TEST(VoxelBlockTest, DirtyIterationVisitsOnlySetBitsInAscendingIndexOrder) {
  VoxelBlock block;

  // Mark specific local voxels as dirty.
  const std::vector<VoxelBlock::LocalVoxelIndex> expectedDirtyIndices{1U, 9U, VoxelBlock::kNumVoxelsPerBlock - 1U};
  for (VoxelBlock::LocalVoxelIndex localVoxelIndex : expectedDirtyIndices) {
    block.markLocalVoxelDirty(localVoxelIndex);
  }

  // Collect dirty voxel indices using forEachLocalVoxel.
  std::vector<VoxelBlock::LocalVoxelIndex> dirtyIndices;
  block.forEachLocalVoxel(VoxelBlock::VoxelMaskType::kDirty,
                          [&dirtyIndices](VoxelBlock::LocalVoxelIndex localVoxelIndex) { dirtyIndices.push_back(localVoxelIndex); });

  // Assert that the collected dirty voxel indices match the expected indices.
  EXPECT_EQ(dirtyIndices, expectedDirtyIndices);
}

}  // namespace spatial_atlas::slam::voxel_hashing
