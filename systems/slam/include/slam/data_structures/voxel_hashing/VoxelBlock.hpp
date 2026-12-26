#pragma once

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>

#include "slam/data_structures/AxisAlignedBoundingBox.hpp"
#include "slam/data_structures/Voxel.hpp"

namespace spatial_atlas::slam::voxel_hashing {

struct VoxelBlock {
  /**
   * \defgroup Constants
   */
  /**@{*/
  //! Number of voxels along each axis.
  static constexpr int64_t kNumVoxelsPerAxis{4};
  //! Number of voxels in each block (kNumVoxelsPerAxis^3 voxels).
  static constexpr size_t kNumVoxelsPerBlock{static_cast<size_t>(kNumVoxelsPerAxis * kNumVoxelsPerAxis * kNumVoxelsPerAxis)};
  /**@}*/

  // TODO support larger voxel blocks by storing masks as multiple uint64_t words, OpenVDB-style.
  static_assert(kNumVoxelsPerBlock <= 64U, "VoxelBlock currently supports at most 64 voxels because it uses one uint64_t mask per block.");

  using LocalVoxelIndex = size_t;

  enum class VoxelMaskType {
    kOccupied,  // NOLINT
    kDirty
  };

  VoxelBlock() = default;
  explicit VoxelBlock(AxisAlignedBoundingBox aabb);

  /* Occupancy state management */
  void markLocalVoxelOccupied(LocalVoxelIndex localVoxelIndex);
  bool checkLocalVoxelIsOccupied(LocalVoxelIndex localVoxelIndex) const;

  /* Dirtiness state management */
  void markLocalVoxelDirty(LocalVoxelIndex localVoxelIndex);
  bool checkLocalVoxelIsDirty(LocalVoxelIndex localVoxelIndex) const;
  bool checkAnyLocalVoxelIsDirty() const;
  void clearDirtyLocalVoxels();

  template <typename Callback>
  void forEachLocalVoxel(VoxelMaskType maskType, Callback&& callback) const {
    // Copy the selected mask so we can clear bits while iterating.
    uint64_t remainingMask{maskType == VoxelMaskType::kOccupied ? occupancyMask_ : dirtyMask_};
    while (remainingMask != 0U) {
      const LocalVoxelIndex localVoxelIndex{static_cast<LocalVoxelIndex>(std::countr_zero(remainingMask))};
      callback(localVoxelIndex);
      remainingMask &= remainingMask - 1U;
    }
  }

  //! Local AABB of the block.
  AxisAlignedBoundingBox aabb_{0.0F};

  //! Array of voxels in the block.
  std::array<Voxel, kNumVoxelsPerBlock> voxels_;

  //! Masks for occupancy and dirty state of voxels in the block.
  uint64_t occupancyMask_{0U};
  uint64_t dirtyMask_{0U};
};

}  // namespace spatial_atlas::slam::voxel_hashing
