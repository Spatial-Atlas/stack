#pragma once

#include <cstdint>
#include <string>

namespace spatial_atlas::slam {

enum class FusionQuality : uint8_t {
  kOk = 0,                 // NOLINT
  kDegradedSmallJump = 1,  // NOLINT
  kErrorDiverged = 2,      // NOLINT
  kRecoveryJump = 3        // NOLINT
};

std::string convertToString(const FusionQuality fusionQuality);

}  // namespace spatial_atlas::slam