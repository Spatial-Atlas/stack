#pragma once

#include <cstdint>
#include <optional>
#include <string>

namespace spatial_atlas::slam {

enum class OperationMode : uint8_t {
  kInactive = 0,                          // NOLINT
  kLocalization = 1,                      // NOLINT
  kLocalizationAndMapping = 2,            // NOLINT
  kLocalizationMappingAndLoopClosure = 3  // NOLINT
};

std::string convertToString(OperationMode operationMode);

std::optional<OperationMode> parseOperationModeFromString(const std::string& operationModeString);

}  // namespace spatial_atlas::slam
