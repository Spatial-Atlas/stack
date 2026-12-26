#pragma once

#include <cstddef>

#include "slam/data_structures/KnnResult.hpp"
#include "slam/data_structures/Vector.hpp"
#include "slam/data_structures/typedefs.hpp"
#include "slam/data_structures/voxel_hashing/VoxelHashMapCpu.hpp"

namespace spatial_atlas::slam::voxel_hashing {

/**
 * @brief K-nearest neighbors search utilities for the CPU voxel hash map.
 */
struct Knn {
  /**
   * @brief Find up to k nearest points within a radius of the query position.
   *
   * The returned neighbors are sorted by distance, from nearest to farthest.
   */
  static KnnResult searchWithinRadius(const VoxelHashMapCpu& voxelHashMap, const Vector& query, size_t k, FloatingPointType radius);
};

}  // namespace spatial_atlas::slam::voxel_hashing
