#include "sensors/GnssPoseUtm.hpp"

#include <iomanip>
#include <limits>
#include <utility>

#include <logging/typedefs.hpp>

namespace spatial_atlas::sensors {

GnssPoseUtm::GnssPoseUtm(TimePoint stamp, std::string parentFrameId, std::string childFrameId, GnssUtmPosition utmPosition,
                         Quaternion orientation)
    : stamp_(std::move(stamp)),
      parentFrameId_(std::move(parentFrameId)),
      childFrameId_(std::move(childFrameId)),
      utmPosition_(std::move(utmPosition)),
      orientation_(std::move(orientation)) {
}

std::string convertUtmHemisphereToString(const GnssUtmHemisphere hemisphere) {
  switch (hemisphere) {
    case GnssUtmHemisphere::kNorth:
      return "North";
    case GnssUtmHemisphere::kSouth:
      return "South";
  }
  return "";
}

std::ostream& operator<<(std::ostream& stream, const GnssPoseUtm& gnssPoseUtm) {
  static constexpr int kPrecisionDigits{std::numeric_limits<GeoFloatingPointType>::max_digits10 - 1};
  stream << "GnssPoseUtm(Stamp: " << logging::convertToString(gnssPoseUtm.stamp_)                                // NOLINT
         << std::setprecision(kPrecisionDigits)                                                                  // NOLINT
         << "\n Parent Frame ID: " << gnssPoseUtm.parentFrameId_                                                 // NOLINT
         << "\n Child Frame ID: " << gnssPoseUtm.childFrameId_                                                   // NOLINT
         << "\n UTM Zone: " << gnssPoseUtm.utmPosition_.zone_                                                    // NOLINT
         << "\n UTM Hemisphere: " << convertUtmHemisphereToString(gnssPoseUtm.utmPosition_.hemisphere_)          // NOLINT
         << "\n UTM Position [m]: [" << gnssPoseUtm.utmPosition_.eastingMeters_ << ", "                          // NOLINT
         << gnssPoseUtm.utmPosition_.northingMeters_ << ", " << gnssPoseUtm.utmPosition_.altitudeMeters_ << "]"  // NOLINT
         << "\n Orientation [wxyz]: [" << gnssPoseUtm.orientation_.w() << ", " << gnssPoseUtm.orientation_.x() << ", "
         << gnssPoseUtm.orientation_.y() << ", " << gnssPoseUtm.orientation_.z() << "])";  // NOLINT
  return stream;
}

}  // namespace spatial_atlas::sensors
