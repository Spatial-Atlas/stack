#include "slam/enumerations/FusionAnchoringMode.hpp"

#include <logging/EventSink.hpp>

namespace spatial_atlas::slam {

std::string convertToString(const FusionAnchoringMode fusionAnchoringMode) {
  switch (fusionAnchoringMode) {
    case FusionAnchoringMode::kAutoAnchor:
      return "Auto Anchor";
    case FusionAnchoringMode::kExternalAnchor:
      return "Wait For External Anchor";
  }
  return "Unknown";
}

std::optional<FusionAnchoringMode> parseFusionAnchoringModeFromString(const std::string& fusionAnchoringModeString) {
  if (fusionAnchoringModeString == "AutoAnchor") {
    return FusionAnchoringMode::kAutoAnchor;
  }
  if (fusionAnchoringModeString == "WaitForExternalAnchor") {
    return FusionAnchoringMode::kExternalAnchor;
  }

  logging::log(logging::EventSeverity::kError, "Invalid parameter 'fusion_anchoring_mode': '" + fusionAnchoringModeString +
                                                   "'. Supported values are: AutoAnchor, WaitForExternalAnchor.");
  return std::nullopt;
}

}  // namespace spatial_atlas::slam
