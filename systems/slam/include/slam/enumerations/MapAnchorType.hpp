#pragma once

#include <cstdint>
#include <string>

namespace spatial_atlas::slam {

enum class MapAnchorType : uint8_t {
  kLocal = 0,    // NOLINT
  kGeodetic = 1  // NOLINT
};

std::string convertToString(MapAnchorType mapAnchorType);

}  // namespace spatial_atlas::slam