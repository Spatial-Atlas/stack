#pragma once

#include <cstdint>
#include <optional>
#include <string>

namespace spatial_atlas::slam {

enum class GenericOperationMode : uint8_t {
  kInactive = 0,  // NOLINT
  kActive = 1     // NOLINT
};

std::string convertToString(GenericOperationMode operationMode);

std::optional<GenericOperationMode> parseGenericOperationModeFromString(const std::string& genericOperationModeString);

}  // namespace spatial_atlas::slam
