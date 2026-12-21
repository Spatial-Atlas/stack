#include "sensors/GnssLlaStamped.hpp"

#include <iomanip>
#include <limits>

#include <logging/typedefs.hpp>

namespace spatial_atlas::sensors {

std::ostream& operator<<(std::ostream& stream, const GnssLlaPosition& gnssLlaPosition) {
  static constexpr int kPrecisionDigits{std::numeric_limits<GeoFloatingPointType>::max_digits10 - 1};
  stream << "GnssLlaPosition(" << std::setprecision(kPrecisionDigits) << gnssLlaPosition.latitudeDeg_ << ", "
         << gnssLlaPosition.longitudeDeg_ << ", " << gnssLlaPosition.altitudeMeters_ << ")";
  return stream;
}

GnssLlaStamped::GnssLlaStamped(TimePoint stamp, std::string frameId, const GeoFloatingPointType latitudeDeg,
                               const GeoFloatingPointType longitudeDeg, const GeoFloatingPointType altitudeMeters,
                               const GnssFixType fixType, GeoCovarianceMatrix positionCovariance)
    : stamp_(std::move(stamp)),
      frameId_(std::move(frameId)),
      position_{latitudeDeg, longitudeDeg, altitudeMeters},
      fixType_(fixType),
      positionCovariance_(std::move(positionCovariance)) {
}

std::ostream& operator<<(std::ostream& stream, const GnssLlaStamped& gnss) {
  static constexpr int kPrecisionDigits{std::numeric_limits<GeoFloatingPointType>::max_digits10 - 1};
  stream << "GnssLlaStamped(Stamp: " << logging::convertToString(gnss.stamp_)  // NOLINT
         << std::setprecision(kPrecisionDigits)                                // NOLINT
         << "\n Frame ID: " << gnss.frameId_                                   // NOLINT
         << "\n LLA: " << gnss.position_                                       // NOLINT
         << "\n Fix Type: " << convertToString(gnss.fixType_)                  // NOLINT
         << "\n Position Covariance: " << gnss.positionCovariance_ << ")";     // NOLINT
  return stream;
}

}  // namespace spatial_atlas::sensors
