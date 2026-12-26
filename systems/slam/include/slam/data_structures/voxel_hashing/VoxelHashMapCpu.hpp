#pragma once

#include <cstddef>
#include <optional>
#include <unordered_map>
#include <vector>

#include "slam/data_structures/AxisAlignedBoundingBox.hpp"
#include "slam/data_structures/Vector.hpp"
#include "slam/data_structures/Voxel.hpp"
#include "slam/data_structures/typedefs.hpp"
#include "slam/data_structures/voxel_hashing/GridIndex.hpp"
#include "slam/data_structures/voxel_hashing/VoxelBlock.hpp"

namespace spatial_atlas::slam::voxel_hashing {

/**
 * @brief Simple voxel hashing map for spatial organization of points.
 *
 * The map stores points in equally sized voxels addressed by integer grid coordinates.
 * It intentionally mirrors the octree interface where practical, while keeping the
 * implementation direct and easy to inspect.
 */
struct VoxelHashMapCpu {
  /**
   * \defgroup Constants
   */
  /**@{*/
  //! Maximum radius for which we precompute shell offsets.
  static constexpr FloatingPointType kDefaultMaxPrecomputedShellRadius{1.5F};
  /**@}*/

  struct Parameters {
    Parameters() = default;

    //! Voxel size in meters.
    FloatingPointType voxelSize_{0.1F};

    //! Maximum radius for which we precompute shell offsets.
    FloatingPointType maxPrecomputedShellRadius_{kDefaultMaxPrecomputedShellRadius};
  };

  explicit VoxelHashMapCpu(Parameters parameters);

  void clear();

  /**
   * @brief Insert an entry into the unbounded voxel hash map.
   */
  bool insert(Voxel point);

  /**
   * @brief Collect all stored points.
   *
   * Returned pointers are stable as long as the map is not modified.
   */
  std::vector<Voxel*> collectAllPoints() const;

  /**
   * @brief Collect stored points inside a region.
   *
   * Returned pointers are stable as long as the map is not modified.
   */
  std::vector<Voxel*> collectPointsWithinRegion(const AxisAlignedBoundingBox& region) const;

  /**
   * @brief Collect all points currently marked dirty.
   */
  std::vector<Voxel*> collectDirtyPoints() const;

  /**
   * @brief Clear all dirty voxel marks.
   */
  void clearDirtyPoints();

  /**
   * @brief Compute the voxel index for a given point in space.
   */
  GridIndex computeVoxelIndex(const Vector& point) const;

  /**
   * @brief Compute the block index for a given voxel index.
   */
  GridIndex computeBlockIndex(const GridIndex& voxelIndex) const;

  /**
   * @brief Compute the local voxel index within a block for a given voxel index.
   */
  VoxelBlock::LocalVoxelIndex computeLocalVoxelIndex(const GridIndex& voxelIndex) const;

  /**
   * @brief Mark a voxel dirty and ensure its block is tracked for dirty-point collection.
   */
  void markLocalVoxelDirty(VoxelBlock& block, const GridIndex& blockIndex, VoxelBlock::LocalVoxelIndex localVoxelIndex);

  //! Parameters
  Parameters parameters_;

  /* Volumetric storage */
  //! Collection of all voxel blocks.
  using BlockStorage = std::unordered_map<GridIndex, VoxelBlock, GridIndexHash>;
  BlockStorage blocks_;

  /* Book-keeping attributes */
  //! Precomputed block offsets for KNN shell traversal.
  //!
  //! This follows the common grid/spatial-hashing neighbor-search pattern:
  //! start in the query block, then visit surrounding blocks in increasing
  //! Chebyshev grid distance. Shell 0 contains only {0, 0, 0}; shell 1
  //! contains the 26 neighboring blocks around it; shell 2 contains the next
  //! cube surface, and so on. This is the same idea described as regular-grid
  //! "shell" queries in GriSPy (Chalela et al., 2021), and as "spiral search"
  //! in older uniform-grid nearest-neighbor literature and course notes. The
  //! KNN search uses these offsets to visit nearby hash blocks first, which
  //! usually finds close candidates early and enables AABB/radius pruning
  //! before probing the full radius-aligned block range.
  std::vector<std::vector<GridIndex>> shellOffsets_;

  //! Axis-aligned bounding box of all occupied voxels in the map.
  std::optional<AxisAlignedBoundingBox> occupiedAabb_;

  //! List of blocks that have been modified since last update.
  std::vector<GridIndex> dirtyBlocks_;
  //! Total number of points stored in the map.
  size_t numPoints_{0};
};

}  // namespace spatial_atlas::slam::voxel_hashing
