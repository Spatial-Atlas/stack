#pragma once

#include <cstdint>
#include <string>

namespace spatial_atlas::slam {

enum class MapIoStatus : uint8_t {
  kIdle = 0,             // NOLINT
  kLoadingFromFile = 1,  // NOLINT
  kSavingToFile = 2,     // NOLINT
  kOutOfCorePaging = 3   // NOLINT
};

std::string convertToString(MapIoStatus mapIoStatus);

}  // namespace spatial_atlas::slam