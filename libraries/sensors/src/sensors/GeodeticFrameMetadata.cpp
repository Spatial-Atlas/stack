#include "sensors/GeodeticFrameMetadata.hpp"

#include <iomanip>
#include <limits>

#include <logging/typedefs.hpp>

namespace spatial_atlas::sensors {

std::ostream& operator<<(std::ostream& stream, const GeodeticFrameMetadata& geodeticFrameMetadata) {
  static constexpr int kPrecisionDigits{std::numeric_limits<GeoFloatingPointType>::max_digits10 - 1};
  stream << "GeodeticFrameMetadata(Stamp: " << logging::convertToString(geodeticFrameMetadata.stamp_)  // NOLINT
         << std::setprecision(kPrecisionDigits)                                                        // NOLINT
         << "\n T_lla_enu: " << geodeticFrameMetadata.T_lla_enu_                                       // NOLINT
         << "\n CRS: " << geodeticFrameMetadata.crs_                                                   // NOLINT
         << "\n Datum: " << geodeticFrameMetadata.datum_                                               // NOLINT
         << "\n Vertical Datum: " << geodeticFrameMetadata.verticalDatum_ << ")";                      // NOLINT
  return stream;
}

}  // namespace spatial_atlas::sensors
