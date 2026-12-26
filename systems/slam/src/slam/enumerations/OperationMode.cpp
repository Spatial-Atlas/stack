#include "slam/enumerations/OperationMode.hpp"

#include <logging/EventSink.hpp>

namespace spatial_atlas::slam {

std::string convertToString(OperationMode operationMode) {
  switch (operationMode) {
    case OperationMode::kInactive:
      return "Inactive";
    case OperationMode::kLocalization:
      return "Localization";
    case OperationMode::kLocalizationAndMapping:
      return "LocalizationAndMapping";
    case OperationMode::kLocalizationMappingAndLoopClosure:
      return "LocalizationMappingAndLoopClosure";
    default:
      logging::log(logging::EventSeverity::kError, "Invalid operation mode value: " + std::to_string(static_cast<uint8_t>(operationMode)));
      return "Unknown";
  }
}

std::optional<OperationMode> parseOperationModeFromString(const std::string& operationModeString) {
  if (operationModeString == "Idle") {
    return OperationMode::kInactive;
  }
  if (operationModeString == "Localization") {
    return OperationMode::kLocalization;
  }
  if (operationModeString == "LocalizationAndMapping") {
    return OperationMode::kLocalizationAndMapping;
  }
  if (operationModeString == "LocalizationMappingAndLoopClosure") {
    return OperationMode::kLocalizationMappingAndLoopClosure;
  }
  logging::log(logging::EventSeverity::kError,
               "Invalid parameter 'initOperationMode': '" + operationModeString +
                   "'. Supported values are: Invalid, Localization, LocalizationAndMapping, LocalizationMappingAndLoopClosure.");
  return std::nullopt;
}

}  // namespace spatial_atlas::slam
