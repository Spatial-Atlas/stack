#pragma once

#include <cstdint>
#include <optional>
#include <string>

namespace spatial_atlas::slam {

enum class FusionAnchoringMode : uint8_t {
  kAutoAnchor = 0,     // NOLINT
  kExternalAnchor = 1  // NOLINT
};

std::string convertToString(FusionAnchoringMode fusionAnchoringMode);

std::optional<FusionAnchoringMode> parseFusionAnchoringModeFromString(const std::string& fusionAnchoringModeString);

}  // namespace spatial_atlas::slam
