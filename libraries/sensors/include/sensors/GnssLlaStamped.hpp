#pragma once

#include <ostream>
#include <string>

#include <Eigen/Geometry>

#include "sensors/GnssFixType.hpp"
#include "sensors/typedefs.hpp"

namespace spatial_atlas::sensors {

struct GnssLlaPosition {
  friend std::ostream& operator<<(std::ostream& stream, const GnssLlaPosition& gnssLlaPosition);

  GeoFloatingPointType latitudeDeg_{0.0};
  GeoFloatingPointType longitudeDeg_{0.0};
  GeoFloatingPointType altitudeMeters_{0.0};
};

class GnssLlaStamped {
 public:
  GnssLlaStamped(TimePoint stamp, std::string frameId, GeoFloatingPointType latitudeDeg, GeoFloatingPointType longitudeDeg,
                 GeoFloatingPointType altitudeMeters, GnssFixType fixType,
                 GeoCovarianceMatrix positionCovariance = GeoCovarianceMatrix::Identity());

  friend std::ostream& operator<<(std::ostream& stream, const GnssLlaStamped& gnss);

  TimePoint stamp_;
  std::string frameId_;
  GnssLlaPosition position_;
  GnssFixType fixType_;
  GeoCovarianceMatrix positionCovariance_{GeoCovarianceMatrix::Identity()};
};

}  // namespace spatial_atlas::sensors
