#pragma once

#include <cstdint>
#include <string>

namespace spatial_atlas::slam {

enum class FusionState : uint8_t {
  kUninitialized = 0,     // NOLINT
  kWaitingForAnchor = 1,  // NOLINT
  kFusing = 2             // NOLINT
};

std::string convertToString(FusionState fusionState);

}  // namespace spatial_atlas::slam