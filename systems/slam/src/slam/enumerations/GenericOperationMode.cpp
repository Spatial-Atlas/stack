#include "slam/enumerations/GenericOperationMode.hpp"

#include <logging/EventSink.hpp>

namespace spatial_atlas::slam {

std::string convertToString(const GenericOperationMode operationMode) {
  switch (operationMode) {
    case GenericOperationMode::kInactive:
      return "Inactive";
    case GenericOperationMode::kActive:
      return "Active";
  }
  return "Unknown";
}

std::optional<GenericOperationMode> parseGenericOperationModeFromString(const std::string& genericOperationModeString) {
  if (genericOperationModeString == "Active") {
    return GenericOperationMode::kActive;
  }
  if (genericOperationModeString == "Inactive") {
    return GenericOperationMode::kInactive;
  }

  logging::log(logging::EventSeverity::kError,
               "Invalid parameter 'operation_mode': '" + genericOperationModeString + "'. Supported values are: Active, Inactive.");
  return std::nullopt;
}

}  // namespace spatial_atlas::slam
