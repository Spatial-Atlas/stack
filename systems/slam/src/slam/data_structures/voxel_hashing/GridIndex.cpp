#include "slam/data_structures/voxel_hashing/GridIndex.hpp"

#include <functional>

namespace spatial_atlas::slam::voxel_hashing {

bool GridIndex::operator==(const GridIndex& other) const {
  return x_ == other.x_ && y_ == other.y_ && z_ == other.z_;
}

size_t GridIndexHash::operator()(const GridIndex& index) const {
  const size_t hashX{std::hash<int64_t>{}(index.x_)};
  const size_t hashY{std::hash<int64_t>{}(index.y_)};
  const size_t hashZ{std::hash<int64_t>{}(index.z_)};

  size_t seed{hashX};
  seed ^= hashY + 0x9e3779b97f4a7c15ULL + (seed << 6U) + (seed >> 2U);
  seed ^= hashZ + 0x9e3779b97f4a7c15ULL + (seed << 6U) + (seed >> 2U);
  return seed;
}

}  // namespace spatial_atlas::slam::voxel_hashing
