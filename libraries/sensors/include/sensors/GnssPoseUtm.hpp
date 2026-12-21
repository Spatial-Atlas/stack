#pragma once

#include <cstdint>
#include <ostream>
#include <string>

#include "sensors/typedefs.hpp"

namespace spatial_atlas::sensors {

enum class GnssUtmHemisphere : uint8_t {
  kNorth = 0U,
  kSouth = 1U,
};

std::string convertUtmHemisphereToString(GnssUtmHemisphere hemisphere);

struct GnssUtmPosition {
  int zone_{0};
  GnssUtmHemisphere hemisphere_{GnssUtmHemisphere::kNorth};
  GeoFloatingPointType eastingMeters_{0.0};
  GeoFloatingPointType northingMeters_{0.0};
  GeoFloatingPointType altitudeMeters_{0.0};
};

struct GnssPoseUtm {
  GnssPoseUtm() = default;
  GnssPoseUtm(TimePoint stamp, std::string parentFrameId, std::string childFrameId, GnssUtmPosition utmPosition, Quaternion orientation);

  friend std::ostream& operator<<(std::ostream& stream, const GnssPoseUtm& gnssPoseUtm);

  TimePoint stamp_;
  std::string parentFrameId_;
  std::string childFrameId_;
  GnssUtmPosition utmPosition_;
  Quaternion orientation_{Quaternion::Identity()};
};

}  // namespace spatial_atlas::sensors
