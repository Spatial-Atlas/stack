#include "slam/data_structures/Voxel.hpp"

#include <utility>

namespace spatial_atlas::slam {

Voxel::Voxel(Vector position, Vector normal) : position_(std::move(position)), normal_(std::move(normal)) {
}

}  // namespace spatial_atlas::slam
