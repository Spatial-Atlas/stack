#pragma once

#include <ostream>
#include <string>

#include <Eigen/Geometry>

#include "sensors/GnssFixType.hpp"
#include "sensors/SensorDataBuffer.hpp"
#include "sensors/typedefs.hpp"

namespace spatial_atlas::sensors {

class GnssEnuStamped {
 public:
  GnssEnuStamped(TimePoint stamp, std::string frameId, GeoVector3 t_enu_gnss, GnssFixType fixType,
                 GeoCovarianceMatrix positionCovariance = GeoCovarianceMatrix::Identity());

  friend std::ostream& operator<<(std::ostream& stream, const GnssEnuStamped& gnss);

  TimePoint stamp_;
  std::string frameId_;
  GeoVector3 t_enu_gnss_{GeoVector3::Zero()};
  GnssFixType fixType_;
  GeoCovarianceMatrix positionCovariance_{GeoCovarianceMatrix::Identity()};
};

using EnuGnssBuffer = SensorDataBuffer<GnssEnuStamped>;

}  // namespace spatial_atlas::sensors
