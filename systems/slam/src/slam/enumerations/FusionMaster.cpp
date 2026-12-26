#include "slam/enumerations/FusionMaster.hpp"

namespace spatial_atlas::slam {

std::string convertToString(const FusionMaster fusionMaster) {
  switch (fusionMaster) {
    case FusionMaster::kGnss:
      return "GNSS";
    case FusionMaster::kSlam:
      return "SLAM";
    case FusionMaster::kNone:
      return "None";
  }
  return "Unknown";
}

}  // namespace spatial_atlas::slam
