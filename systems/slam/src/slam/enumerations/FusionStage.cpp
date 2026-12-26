#include "slam/enumerations/FusionStage.hpp"

namespace spatial_atlas::slam {

std::string convertToString(const FusionState fusionState) {
  switch (fusionState) {
    case FusionState::kUninitialized:
      return "Uninitialized";
    case FusionState::kWaitingForAnchor:
      return "Waiting For Anchor";
    case FusionState::kFusing:
      return "Fusing";
  }
  return "Unknown";
}

}  // namespace spatial_atlas::slam
