#include "slam/data_structures/octree/Knn.hpp"

#include <algorithm>
#include <cmath>

#include <logging/EventSink.hpp>

#include "slam/data_structures/typedefs.hpp"

namespace spatial_atlas::slam::octree {

KnnResult Knn::searchWithinRadius(const Octree& octree, const Vector& query, size_t k, FloatingPointType radius) {
  KnnResult out;
  if (k == 0U) {
    logging::log(EventSeverity::kWarning, "Invalid K: " + std::to_string(k));
    return out;
  }
  if (k > KnnResult::kMaxCapacity) {
    logging::log(EventSeverity::kWarning,
                 "Invalid K: " + std::to_string(k) + ". Max supported K is " + std::to_string(KnnResult::kMaxCapacity));
    return out;
  }
  if (radius <= FloatingPointType{0}) {
    logging::log(EventSeverity::kWarning, "Invalid radius: " + std::to_string(radius));
    return out;
  }
  if (octree.numPoints_ == 0U) {
    logging::log(EventSeverity::kWarning, "Empty octree provided");
    return out;
  }

  // Keep the k closest candidates found so far.
  KnnResult::Heap heap{k};
  const FloatingPointType radiusSquared{radius * radius};
  recursiveSearchWithinRadius(octree.root_.get(), query, k, radiusSquared, &heap);

  // Extract farthest->nearest, then reverse to nearest->farthest
  const size_t numMatches{heap.size()};
  for (size_t i = 0; i < numMatches; ++i) {
    const auto candidate{heap.top()};
    heap.pop();
    out.set(numMatches - 1U - i, candidate.point_, candidate.squaredDistance_);
  }
  return out;
}

bool Knn::recursiveSearchWithinRadius(Octree::Node* node, const Vector& query, size_t k, FloatingPointType radiusSquared,
                                      KnnResult::Heap* heap) {
  if (!node) {
    return false;
  }

  /* Case - Leaf node */
  if (node->isLeaf_) {
    // Search through entries in this leaf, updating the heap as we go.
    const FloatingPointType squaredDistanceNodeToQuery{computeSquaredDistance(node->point_.position_, query)};

    // Radius constraint
    if (squaredDistanceNodeToQuery > radiusSquared) {
      return false;
    }

    // If we already have k neighbors and this point is farther than the current worst, skip it.
    if (heap->isFull() && squaredDistanceNodeToQuery >= heap->worstSquaredDistance()) {
      return false;
    }

    // Add this point to the heap of candidates.
    heap->push(KnnResult::Candidate{squaredDistanceNodeToQuery, &node->point_});

    // Early termination condition like i-Octree:
    //   If
    //    - heap is full, and
    //    - even the current worst candidate is enclosed within this node's AABB (i.e. the search sphere is fully contained in this node),
    //   no need to search outside this node up the recursion path.
    return heap->isFull() && node->aabb_.containsSphereWithSquaredRadius(query, std::min(radiusSquared, heap->worstSquaredDistance()));
  }

  /* Case - Internal node */
  // 1. i-Octree-style prune: if the search sphere doesn't overlap this node, skip it.
  if (!node->aabb_.overlapsSphereWithSquaredRadius(query, std::min(radiusSquared, heap->worstSquaredDistance()))) {
    return false;
  }

  // 2. Visit octant where query falls first.
  const int centerMortonCode{Octree::computeChildIndex(query, node->center_)};

  // 1) Query closest octant first, which is likely to have the closest points and thus lead to more pruning when we visit siblings.
  if (node->children_.at(centerMortonCode)) {
    if (recursiveSearchWithinRadius(node->children_.at(centerMortonCode).get(), query, k, radiusSquared, heap)) {
      // If we found k neighbors and the current best sphere is fully contained in this child, we can terminate early without searching
      // siblings.
      return true;
    }
  }

  // 2) Query siblings in order of increasing distance of their AABB to the query point, using the precomputed table of morton code
  // orderings from i-Octree.
  const int kNumSiblingsToVisit{7};  // We have 8 children total, but we already visited the one containing the query point.
  for (int i = 0; i < kNumSiblingsToVisit; ++i) {
    const int childIdx{kOrderedIndices_.at(centerMortonCode).at(i)};
    const auto& childPtr{node->children_.at(childIdx)};

    if (!childPtr) {
      // No child here, skip.
      continue;
    }

    // i-Octree-style prune before descending
    if (heap->isFull() && !childPtr->aabb_.overlapsSphereWithSquaredRadius(query, std::min(radiusSquared, heap->worstSquaredDistance()))) {
      // Skip this child and siblings after it, since the siblings are even farther.
      continue;
    }

    if (Knn::recursiveSearchWithinRadius(childPtr.get(), query, k, radiusSquared, heap)) {
      // If we found k neighbors and the current best sphere is fully contained in this child, we can terminate early.
      return true;
    }
  }

  return heap->isFull() && node->aabb_.containsSphereWithSquaredRadius(query, std::min(radiusSquared, heap->worstSquaredDistance()));
}

}  // namespace spatial_atlas::slam::octree
