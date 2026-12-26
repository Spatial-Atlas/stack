#include "slam/enumerations/MapAnchorType.hpp"

namespace spatial_atlas::slam {

std::string convertToString(const MapAnchorType mapAnchorType) {
  switch (mapAnchorType) {
    case MapAnchorType::kLocal:
      return "Local";
    case MapAnchorType::kGeodetic:
      return "Geodetic";
  }
  return "Unknown";
}

}  // namespace spatial_atlas::slam
