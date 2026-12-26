#pragma once

#include "slam/data_structures/Vector.hpp"
#include "slam/data_structures/typedefs.hpp"

namespace spatial_atlas::slam {

struct Voxel {
  Voxel() = default;
  Voxel(Vector position, Vector normal);

  Vector position_{kNaN_, kNaN_, kNaN_};
  Vector normal_{kNaN_, kNaN_, kNaN_};
};

}  // namespace spatial_atlas::slam
