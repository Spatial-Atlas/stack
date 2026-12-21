#include "sensors/GnssEnuStamped.hpp"

#include <exception>
#include <sstream>

#include <logging/EventSink.hpp>
#include <logging/typedefs.hpp>

namespace spatial_atlas::sensors {

GnssEnuStamped::GnssEnuStamped(TimePoint stamp, std::string frameId, GeoVector3 t_enu_gnss, GnssFixType fixType,
                               GeoCovarianceMatrix positionCovariance)
    : stamp_(std::move(stamp)),
      frameId_(std::move(frameId)),
      t_enu_gnss_(std::move(t_enu_gnss)),
      fixType_(fixType),
      positionCovariance_(std::move(positionCovariance)) {
}

std::ostream& operator<<(std::ostream& stream, const GnssEnuStamped& gnss) {
  stream << "GnssEnuStamped(Stamp: " << logging::convertToString(gnss.stamp_)  // NOLINT
         << "\n Frame ID: " << gnss.frameId_                                   // NOLINT
         << "\n t_enu_gnss: [" << gnss.t_enu_gnss_.transpose() << "], "        // NOLINT
         << "\n Fix Type: " << convertToString(gnss.fixType_)                  // NOLINT
         << "\n Position Covariance: " << gnss.positionCovariance_ << ")";     // NOLINT
  return stream;
}

}  // namespace spatial_atlas::sensors
