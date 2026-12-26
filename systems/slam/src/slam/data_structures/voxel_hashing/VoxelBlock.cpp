#include "slam/data_structures/voxel_hashing/VoxelBlock.hpp"

#include <utility>

namespace spatial_atlas::slam::voxel_hashing {

VoxelBlock::VoxelBlock(AxisAlignedBoundingBox aabb) : aabb_(std::move(aabb)) {
}

void VoxelBlock::markLocalVoxelOccupied(LocalVoxelIndex localVoxelIndex) {
  occupancyMask_ |= uint64_t{1U} << localVoxelIndex;
}

bool VoxelBlock::checkAnyLocalVoxelIsDirty() const {
  return dirtyMask_ != 0U;
}

bool VoxelBlock::checkLocalVoxelIsOccupied(LocalVoxelIndex localVoxelIndex) const {
  return (occupancyMask_ & (uint64_t{1U} << localVoxelIndex)) != 0U;
}

void VoxelBlock::markLocalVoxelDirty(LocalVoxelIndex localVoxelIndex) {
  dirtyMask_ |= uint64_t{1U} << localVoxelIndex;
}

bool VoxelBlock::checkLocalVoxelIsDirty(LocalVoxelIndex localVoxelIndex) const {
  return (dirtyMask_ & (uint64_t{1U} << localVoxelIndex)) != 0U;
}

void VoxelBlock::clearDirtyLocalVoxels() {
  dirtyMask_ = 0U;
}

}  // namespace spatial_atlas::slam::voxel_hashing
