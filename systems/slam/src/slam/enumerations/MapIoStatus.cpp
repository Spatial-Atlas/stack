#include "slam/enumerations/MapIoStatus.hpp"

namespace spatial_atlas::slam {

std::string convertToString(const MapIoStatus mapIoStatus) {
  switch (mapIoStatus) {
    case MapIoStatus::kIdle:
      return "Idle";
    case MapIoStatus::kLoadingFromFile:
      return "Loading from file";
    case MapIoStatus::kSavingToFile:
      return "Saving to file";
    case MapIoStatus::kOutOfCorePaging:
      return "Out-of-core paging";
  }

  return "Unknown";
}

}  // namespace spatial_atlas::slam
