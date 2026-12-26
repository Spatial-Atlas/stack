#include "slam/data_structures/voxel_hashing/Knn.hpp"

#include <algorithm>
#include <cmath>

#include <logging/EventSink.hpp>

namespace spatial_atlas::slam::voxel_hashing {

int64_t computeMaxBlockShellDistance(const GridIndex& centerBlockIndex, const GridIndex& minBlockIndex, const GridIndex& maxBlockIndex) {
  return std::max({std::abs(centerBlockIndex.x_ - minBlockIndex.x_), std::abs(centerBlockIndex.x_ - maxBlockIndex.x_),
                   std::abs(centerBlockIndex.y_ - minBlockIndex.y_), std::abs(centerBlockIndex.y_ - maxBlockIndex.y_),
                   std::abs(centerBlockIndex.z_ - minBlockIndex.z_), std::abs(centerBlockIndex.z_ - maxBlockIndex.z_)});
}

AxisAlignedBoundingBox computeBlockRangeAabb(const VoxelHashMapCpu::Parameters& parameters, const GridIndex& minBlockIndex,
                                             const GridIndex& maxBlockIndex) {
  const FloatingPointType blockSize{static_cast<FloatingPointType>(VoxelBlock::kNumVoxelsPerAxis) * parameters.voxelSize_};
  const Vector min{static_cast<FloatingPointType>(minBlockIndex.x_) * blockSize,
                   static_cast<FloatingPointType>(minBlockIndex.y_) * blockSize,
                   static_cast<FloatingPointType>(minBlockIndex.z_) * blockSize};
  const Vector max{static_cast<FloatingPointType>(maxBlockIndex.x_ + 1) * blockSize,
                   static_cast<FloatingPointType>(maxBlockIndex.y_ + 1) * blockSize,
                   static_cast<FloatingPointType>(maxBlockIndex.z_ + 1) * blockSize};
  return AxisAlignedBoundingBox{min, max};
}

KnnResult Knn::searchWithinRadius(const VoxelHashMapCpu& voxelHashMap, const Vector& query, size_t k, FloatingPointType radius) {
  KnnResult out;

  // Validate inputs and return empty result if invalid.
  if (k == 0U) {
    logging::log(logging::EventSeverity::kWarning, "Invalid K: " + std::to_string(k));
    return out;
  }
  if (k > KnnResult::kMaxCapacity) {
    logging::log(logging::EventSeverity::kWarning,
                 "Invalid K: " + std::to_string(k) + ". Max supported K is " + std::to_string(KnnResult::kMaxCapacity));
    return out;
  }
  if (radius <= FloatingPointType{0}) {
    logging::log(logging::EventSeverity::kWarning, "Invalid radius: " + std::to_string(radius));
    return out;
  }
  if (voxelHashMap.blocks_.empty()) {
    logging::log(logging::EventSeverity::kWarning, "Empty voxel hash map provided");
    return out;
  }

  // Instantiate max heap to store the closest K points found so far. The heap is sorted by squared distance to the query point, with the
  // worst (largest) distance at the top of the heap.
  KnnResult::Heap heap{k};
  const FloatingPointType radiusSquared{radius * radius};
  const AxisAlignedBoundingBox searchAabb{Vector{query.x_ - radius, query.y_ - radius, query.z_ - radius},
                                          Vector{query.x_ + radius, query.y_ + radius, query.z_ + radius}};
  if (!voxelHashMap.occupiedAabb_ || !searchAabb.overlaps(voxelHashMap.occupiedAabb_.value())) {
    return out;
  }

  // The sphere is searched through its enclosing block range. Shell traversal
  // visits blocks close to the query first and may stop before probing the
  // whole range.
  const GridIndex centerVoxelIndex{voxelHashMap.computeVoxelIndex(query)};
  const GridIndex minVoxelIndex{voxelHashMap.computeVoxelIndex(searchAabb.min_)};
  const GridIndex maxVoxelIndex{voxelHashMap.computeVoxelIndex(searchAabb.max_)};
  const GridIndex centerBlockIndex{voxelHashMap.computeBlockIndex(centerVoxelIndex)};
  const GridIndex minBlockIndex{voxelHashMap.computeBlockIndex(minVoxelIndex)};
  const GridIndex maxBlockIndex{voxelHashMap.computeBlockIndex(maxVoxelIndex)};
  const int64_t maxShell{computeMaxBlockShellDistance(centerBlockIndex, minBlockIndex, maxBlockIndex)};
  if (maxShell >= static_cast<int64_t>(voxelHashMap.shellOffsets_.size())) {
    logging::log(logging::EventSeverity::kWarning, "Voxel hash map KNN radius exceeds the precomputed shell radius of " +
                                                       std::to_string(voxelHashMap.parameters_.maxPrecomputedShellRadius_) + "m.");
    return out;
  }

  for (int64_t shell{0}; shell <= maxShell; ++shell) {
    const GridIndex shellMinBlockIndex{std::max(minBlockIndex.x_, centerBlockIndex.x_ - shell),
                                       std::max(minBlockIndex.y_, centerBlockIndex.y_ - shell),
                                       std::max(minBlockIndex.z_, centerBlockIndex.z_ - shell)};
    const GridIndex shellMaxBlockIndex{std::min(maxBlockIndex.x_, centerBlockIndex.x_ + shell),
                                       std::min(maxBlockIndex.y_, centerBlockIndex.y_ + shell),
                                       std::min(maxBlockIndex.z_, centerBlockIndex.z_ + shell)};

    // These offsets contain only blocks on this shell, so we avoid rebuilding
    // the same cube and rejecting interior blocks for every query.
    for (const GridIndex& offset : voxelHashMap.shellOffsets_[static_cast<size_t>(shell)]) {
      const GridIndex blockIndex{centerBlockIndex.x_ + offset.x_, centerBlockIndex.y_ + offset.y_, centerBlockIndex.z_ + offset.z_};
      if (blockIndex.x_ < minBlockIndex.x_ || blockIndex.x_ > maxBlockIndex.x_ || blockIndex.y_ < minBlockIndex.y_ ||
          blockIndex.y_ > maxBlockIndex.y_ || blockIndex.z_ < minBlockIndex.z_ || blockIndex.z_ > maxBlockIndex.z_) {
        continue;
      }

      const auto blockIt = voxelHashMap.blocks_.find(blockIndex);
      if (blockIt == voxelHashMap.blocks_.end()) {
        continue;
      }

      const FloatingPointType effectiveRadiusSquared{std::min(radiusSquared, heap.worstSquaredDistance())};
      if (heap.isFull() && !blockIt->second.aabb_.overlapsSphereWithSquaredRadius(query, effectiveRadiusSquared)) {
        continue;
      }

      blockIt->second.forEachLocalVoxel(VoxelBlock::VoxelMaskType::kOccupied,
                                        [&heap, query, radiusSquared, &blockIt](VoxelBlock::LocalVoxelIndex localVoxelIndex) {
                                          const Voxel& point{blockIt->second.voxels_[localVoxelIndex]};
                                          const FloatingPointType squaredDistance{computeSquaredDistance(point.position_, query)};
                                          if (squaredDistance <= radiusSquared) {
                                            heap.push(KnnResult::Candidate{squaredDistance, const_cast<Voxel*>(&point)});
                                          }
                                        });
    }

    // Once the current best sphere fits fully inside the visited block cube,
    // unvisited outer shells cannot contain a closer valid neighbor.
    if (heap.isFull()) {
      const FloatingPointType effectiveRadiusSquared{std::min(radiusSquared, heap.worstSquaredDistance())};
      if (computeBlockRangeAabb(voxelHashMap.parameters_, shellMinBlockIndex, shellMaxBlockIndex)
              .containsSphereWithSquaredRadius(query, effectiveRadiusSquared)) {
        break;
      }
    }
  }

  // Extract the points and squared distances from the heap in ascending order of distance.
  const size_t numMatches{heap.size()};
  for (size_t index{0U}; index < numMatches; ++index) {
    const KnnResult::Candidate candidate{heap.top()};
    heap.pop();
    out.set(numMatches - 1U - index, candidate.point_, candidate.squaredDistance_);
  }

  return out;
}

}  // namespace spatial_atlas::slam::voxel_hashing
