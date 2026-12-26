#include "slam/data_structures/voxel_hashing/VoxelHashMapCpu.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

namespace spatial_atlas::slam::voxel_hashing {

/* Internal helpers */

int64_t computeFloorDivision(int64_t value, int64_t divisor) {
  // C++ integer division truncates toward zero, but voxel/block indexing needs
  // mathematical floor division so negative voxel indices map to the correct
  // negative block. For example, with 4 voxels per block, voxel -1 belongs to
  // block -1, while plain C++ division would compute -1 / 4 == 0.
  const int64_t remainder{value % divisor};
  int64_t quotient{value / divisor};
  if (remainder != 0 && ((remainder < 0) != (divisor < 0))) {
    --quotient;
  }
  return quotient;
}

AxisAlignedBoundingBox computeBlockAabb(const VoxelHashMapCpu::Parameters& parameters, const GridIndex& blockIndex) {
  const FloatingPointType minX{static_cast<FloatingPointType>(blockIndex.x_ * VoxelBlock::kNumVoxelsPerAxis) * parameters.voxelSize_};
  const FloatingPointType minY{static_cast<FloatingPointType>(blockIndex.y_ * VoxelBlock::kNumVoxelsPerAxis) * parameters.voxelSize_};
  const FloatingPointType minZ{static_cast<FloatingPointType>(blockIndex.z_ * VoxelBlock::kNumVoxelsPerAxis) * parameters.voxelSize_};
  const FloatingPointType blockSize{static_cast<FloatingPointType>(VoxelBlock::kNumVoxelsPerAxis) * parameters.voxelSize_};

  return AxisAlignedBoundingBox{Vector{minX, minY, minZ}, Vector{minX + blockSize, minY + blockSize, minZ + blockSize}};
}

int64_t computeNumberOfShells(const VoxelHashMapCpu::Parameters& parameters) {
  const FloatingPointType blockSize{static_cast<FloatingPointType>(VoxelBlock::kNumVoxelsPerAxis) * parameters.voxelSize_};
  return static_cast<int64_t>(std::ceil(parameters.maxPrecomputedShellRadius_ / blockSize));
}

std::vector<std::vector<GridIndex>> computeShellOffsets(const VoxelHashMapCpu::Parameters& parameters) {
  // Compute the number of shells based on the maximum precomputed shell radius and block size
  const int64_t totalNumberOfShells{computeNumberOfShells(parameters)};

  // Allocate space for the shell offsets, including the center shell (shell 0)
  std::vector<std::vector<GridIndex>> shellOffsets(static_cast<size_t>(totalNumberOfShells + 1));

  // Iterate over each shell and compute the offsets for that shell
  for (int64_t shell{0}; shell <= totalNumberOfShells; ++shell) {
    for (int64_t x{-shell}; x <= shell; ++x) {
      for (int64_t y{-shell}; y <= shell; ++y) {
        for (int64_t z{-shell}; z <= shell; ++z) {
          // Only include offsets that are on the current shell (i.e., at least one coordinate has absolute value equal to the shell index)
          if (std::max({std::abs(x), std::abs(y), std::abs(z)}) == shell) {
            shellOffsets[static_cast<size_t>(shell)].push_back(GridIndex{x, y, z});
          }
        }
      }
    }
  }

  return shellOffsets;
}

/* Public methods */

VoxelHashMapCpu::VoxelHashMapCpu(Parameters parameters) : parameters_(std::move(parameters)) {
  if (parameters_.voxelSize_ <= 0.0F) {
    throw std::invalid_argument("voxelSize must be greater than 0.");
  }
  if (parameters_.maxPrecomputedShellRadius_ <= 0.0F) {
    throw std::invalid_argument("maxPrecomputedShellRadius must be greater than 0.");
  }
  shellOffsets_ = computeShellOffsets(parameters_);
}

void VoxelHashMapCpu::clear() {
  // Clear storage
  blocks_.clear();

  // Clear trackers
  dirtyBlocks_.clear();
  occupiedAabb_.reset();
  numPoints_ = 0U;
}

bool VoxelHashMapCpu::insert(Voxel point) {
  // Compute voxel and block indices
  const GridIndex voxelIndex{computeVoxelIndex(point.position_)};
  const GridIndex blockIndex{computeBlockIndex(voxelIndex)};

  // Find or create the corresponding block
  auto blockIt = blocks_.find(blockIndex);
  if (blockIt == blocks_.end()) {
    blockIt = blocks_.emplace(blockIndex, VoxelBlock{computeBlockAabb(parameters_, blockIndex)}).first;
  }

  // Compute local voxel index and check if it's already occupied
  const VoxelBlock::LocalVoxelIndex localVoxelIndex{computeLocalVoxelIndex(voxelIndex)};
  if (blockIt->second.checkLocalVoxelIsOccupied(localVoxelIndex)) {
    return true;
  }
  // Mark the local voxel as occupied
  blockIt->second.markLocalVoxelOccupied(localVoxelIndex);

  // Update the map's AABB
  if (!occupiedAabb_.has_value()) {
    occupiedAabb_ = AxisAlignedBoundingBox{point.position_, point.position_};
  } else {
    occupiedAabb_->expandToInclude(point.position_);
  }

  // Store the point in the block and mark it as dirty
  blockIt->second.voxels_[localVoxelIndex] = std::move(point);
  markLocalVoxelDirty(blockIt->second, blockIndex, localVoxelIndex);

  // Update the total number of points
  ++numPoints_;

  return true;
}

void VoxelHashMapCpu::markLocalVoxelDirty(VoxelBlock& block, const GridIndex& blockIndex, VoxelBlock::LocalVoxelIndex localVoxelIndex) {
  // Dirty state is split across two levels:
  // - dirtyBlocks_ tells us which blocks need to be revisited.
  // - block.dirtyMask_ tells us which voxels are dirty inside that block.
  //
  // Keep both updates together so callers cannot accidentally mark the voxel
  // dirty without also adding the block to dirtyBlocks_. The pre-check avoids
  // adding the same block more than once during one dirty/clear cycle.
  // The calling order is extremely important: checking whether the block was clean must happen
  // before setting this voxel's dirty bit. Reordering these operations can make
  // newly dirty blocks disappear from dirtyBlocks_, which means their normals
  // will not be refreshed.
  if (!block.checkAnyLocalVoxelIsDirty()) {
    dirtyBlocks_.push_back(blockIndex);
  }
  block.markLocalVoxelDirty(localVoxelIndex);
}

std::vector<Voxel*> VoxelHashMapCpu::collectAllPoints() const {
  // Preallocate space for the points to avoid multiple allocations
  std::vector<Voxel*> points;
  points.reserve(numPoints_);

  // Iterate over all blocks and collect occupied voxels
  for (const auto& blockEntry : blocks_) {
    blockEntry.second.forEachLocalVoxel(VoxelBlock::VoxelMaskType::kOccupied,
                                        [&points, &blockEntry](VoxelBlock::LocalVoxelIndex localVoxelIndex) {
                                          points.push_back(const_cast<Voxel*>(&blockEntry.second.voxels_[localVoxelIndex]));
                                        });
  }
  return points;
}

std::vector<Voxel*> VoxelHashMapCpu::collectPointsWithinRegion(const AxisAlignedBoundingBox& region) const {
  std::vector<Voxel*> points;

  // If the map is empty or the region does not overlap with the occupied AABB, return an empty vector
  if (!occupiedAabb_ || !region.overlaps(occupiedAabb_.value())) {
    return points;
  }

  // Iterate over all blocks and collect occupied voxels that are within the specified region
  for (const auto& blockEntry : blocks_) {
    if (!blockEntry.second.aabb_.overlaps(region)) {
      continue;
    }

    blockEntry.second.forEachLocalVoxel(VoxelBlock::VoxelMaskType::kOccupied,
                                        [&points, &region, &blockEntry](VoxelBlock::LocalVoxelIndex localVoxelIndex) {
                                          const Voxel& point{blockEntry.second.voxels_[localVoxelIndex]};
                                          if (region.contains(point.position_)) {
                                            points.push_back(const_cast<Voxel*>(&point));
                                          }
                                        });
  }

  return points;
}

std::vector<Voxel*> VoxelHashMapCpu::collectDirtyPoints() const {
  std::vector<Voxel*> points;

  // Iterate over all dirty blocks and collect occupied voxels that are marked as dirty
  for (const GridIndex& blockIndex : dirtyBlocks_) {
    const auto blockIt = blocks_.find(blockIndex);
    if (blockIt == blocks_.end()) {
      continue;
    }

    blockIt->second.forEachLocalVoxel(VoxelBlock::VoxelMaskType::kDirty, [&points, &blockIt](VoxelBlock::LocalVoxelIndex localVoxelIndex) {
      if (blockIt->second.checkLocalVoxelIsOccupied(localVoxelIndex)) {
        points.push_back(const_cast<Voxel*>(&blockIt->second.voxels_[localVoxelIndex]));
      }
    });
  }
  return points;
}

void VoxelHashMapCpu::clearDirtyPoints() {
  for (const GridIndex& blockIndex : dirtyBlocks_) {
    auto blockIt = blocks_.find(blockIndex);
    if (blockIt == blocks_.end()) {
      continue;
    }

    blockIt->second.clearDirtyLocalVoxels();
  }
  dirtyBlocks_.clear();
}

GridIndex VoxelHashMapCpu::computeVoxelIndex(const Vector& point) const {
  return GridIndex{static_cast<int64_t>(std::floor(point.x_ / parameters_.voxelSize_)),
                   static_cast<int64_t>(std::floor(point.y_ / parameters_.voxelSize_)),
                   static_cast<int64_t>(std::floor(point.z_ / parameters_.voxelSize_))};
}

GridIndex VoxelHashMapCpu::computeBlockIndex(const GridIndex& voxelIndex) const {
  return GridIndex{computeFloorDivision(voxelIndex.x_, VoxelBlock::kNumVoxelsPerAxis),
                   computeFloorDivision(voxelIndex.y_, VoxelBlock::kNumVoxelsPerAxis),
                   computeFloorDivision(voxelIndex.z_, VoxelBlock::kNumVoxelsPerAxis)};
}

VoxelBlock::LocalVoxelIndex VoxelHashMapCpu::computeLocalVoxelIndex(const GridIndex& voxelIndex) const {
  const GridIndex blockIndex{computeBlockIndex(voxelIndex)};
  const int64_t localX{voxelIndex.x_ - blockIndex.x_ * VoxelBlock::kNumVoxelsPerAxis};
  const int64_t localY{voxelIndex.y_ - blockIndex.y_ * VoxelBlock::kNumVoxelsPerAxis};
  const int64_t localZ{voxelIndex.z_ - blockIndex.z_ * VoxelBlock::kNumVoxelsPerAxis};
  return static_cast<VoxelBlock::LocalVoxelIndex>(localX +
                                                  VoxelBlock::kNumVoxelsPerAxis * (localY + VoxelBlock::kNumVoxelsPerAxis * localZ));
}

}  // namespace spatial_atlas::slam::voxel_hashing
