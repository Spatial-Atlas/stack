#pragma once

#include <cstdint>
#include <string>

namespace spatial_atlas::slam {

enum class FusionMaster : uint8_t {
  kGnss = 0,  // NOLINT
  kSlam = 1,  // NOLINT
  kNone = 2   // NOLINT
};

std::string convertToString(FusionMaster fusionMaster);

}  // namespace spatial_atlas::slam
