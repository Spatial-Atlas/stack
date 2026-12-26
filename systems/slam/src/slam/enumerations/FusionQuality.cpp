#include "slam/enumerations/FusionQuality.hpp"

namespace spatial_atlas::slam {

std::string convertToString(const FusionQuality fusionQuality) {
  switch (fusionQuality) {
    case FusionQuality::kOk:
      return "OK";
    case FusionQuality::kDegradedSmallJump:
      return "Degraded Small Jump";
    case FusionQuality::kErrorDiverged:
      return "Error Diverged";
    case FusionQuality::kRecoveryJump:
      return "Recovery Jump";
  }
  return "Unknown";
}

}  // namespace spatial_atlas::slam
