#pragma once

#include <array>

#include "slam/data_structures/KnnResult.hpp"
#include "slam/data_structures/Voxel.hpp"
#include "slam/data_structures/octree/Octree.hpp"
#include "slam/data_structures/typedefs.hpp"

namespace spatial_atlas::slam::octree {

/**
 * @brief K-nearest neighbors (KNN) search utilities for Octrees.
 */
struct Knn {
  /**
   * @brief Performs a KNN search within a given radius in the octree.
   *
   * @param octree The octree to search.
   * @param query The query point.
   * @param k Number of nearest neighbors to find.
   * @param radius Search radius.
   * @return Result containing the found neighbors and their squared distances.
   *
   * @note The search returns neighbors within the specified radius. If fewer than k neighbors are found within the radius, it returns all
   * found neighbors.
   * @note The search is efficient due to pruning of octree branches that do not intersect the search sphere.
   * @note The returned neighbors are sorted by distance, from nearest to farthest.
   */
  static KnnResult searchWithinRadius(const Octree& octree, const Vector& query, size_t k, FloatingPointType radius);

  /**
   * @brief Recursively searches for K nearest neighbors within a radius in the octree.
   *
   * @param node Current octree node.
   * @param query The query point.
   * @param k Number of nearest neighbors to find.
   * @param radiusSquared Squared search radius.
   * @param heap Max-heap to store candidate neighbors.
   * @return True if the search can be terminated early, false otherwise.
   */
  static bool recursiveSearchWithinRadius(Octree::Node* node, const Vector& query, size_t k, FloatingPointType radiusSquared,
                                          KnnResult::Heap* heap);

  /**
   * @brief Child traversal order for octree KNN search, based on Morton code.
   */
  static constexpr std::array<std::array<int, 7>, 8> kOrderedIndices_ = {{
      {1, 2, 4, 3, 5, 6, 7},  // NOLINT
      {0, 3, 5, 2, 4, 7, 6},  // NOLINT
      {0, 3, 6, 1, 4, 7, 5},  // NOLINT
      {1, 2, 7, 0, 5, 6, 4},  // NOLINT
      {0, 5, 6, 1, 2, 7, 3},  // NOLINT
      {1, 4, 7, 0, 3, 6, 2},  // NOLINT
      {2, 4, 7, 0, 3, 5, 1},  // NOLINT
      {3, 5, 6, 1, 2, 4, 0}   // NOLINT
  }};
};

}  // namespace spatial_atlas::slam::octree
