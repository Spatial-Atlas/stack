#pragma once

#include <cstddef>
#include <cstdint>

namespace spatial_atlas::slam::voxel_hashing {

struct GridIndex {
  int64_t x_{0};
  int64_t y_{0};
  int64_t z_{0};

  bool operator==(const GridIndex& other) const;
};

struct GridIndexHash {
  size_t operator()(const GridIndex& index) const;
};

}  // namespace spatial_atlas::slam::voxel_hashing
