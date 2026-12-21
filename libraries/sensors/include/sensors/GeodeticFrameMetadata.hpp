#pragma once

#include <ostream>
#include <string>

#include "sensors/GnssLlaStamped.hpp"
#include "sensors/typedefs.hpp"

namespace spatial_atlas::sensors {

struct GeodeticFrameMetadata {
  friend std::ostream& operator<<(std::ostream& stream, const GeodeticFrameMetadata& geodeticFrameMetadata);

  TimePoint stamp_;
  GnssLlaPosition T_lla_enu_;
  std::string crs_;
  std::string datum_;
  std::string verticalDatum_;
};

}  // namespace spatial_atlas::sensors
