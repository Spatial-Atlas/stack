#pragma once

#include <optional>

#include <sensors/GeodeticFrameMetadata.hpp>

#include "slam/data_structures/typedefs.hpp"

namespace spatial_atlas::slam {

struct GeodeticAnchor {
  GeodeticFrameMetadata geodeticFrameMetadata_;
  std::optional<TransformSe3> T_enu_map_{std::nullopt};
};

}  // namespace spatial_atlas::slam
