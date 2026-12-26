#include "slam/gnss/gnss_utilities.hpp"

#include <cmath>
#include <exception>
#include <iomanip>
#include <sstream>
#include <string>

#include <logging/EventSink.hpp>

#include <GeographicLib/Geocentric.hpp>
#include <GeographicLib/LocalCartesian.hpp>
#include <GeographicLib/UTMUPS.hpp>

namespace spatial_atlas::slam::gnss {

// TODO remove excessive checks for finiteness.
bool isFiniteGeoCoordinate(const GeoFloatingPointType value) {
  return std::isfinite(value);
}

bool isFiniteLla(const GnssLlaStamped& llaGnssMeasurement) {
  return isFiniteGeoCoordinate(llaGnssMeasurement.position_.latitudeDeg_) &&
         isFiniteGeoCoordinate(llaGnssMeasurement.position_.longitudeDeg_) &&
         isFiniteGeoCoordinate(llaGnssMeasurement.position_.altitudeMeters_);
}

std::optional<GnssLlaPosition> convertUtmToLlaPosition(const GnssUtmPosition& utmGnssPosition) {
  if (!isFiniteGeoCoordinate(utmGnssPosition.eastingMeters_) || !isFiniteGeoCoordinate(utmGnssPosition.northingMeters_) ||
      !isFiniteGeoCoordinate(utmGnssPosition.altitudeMeters_)) {
    logging::log(EventSeverity::kWarning, "Failed to convert UTM to LLA because the UTM coordinates are non-finite.");
    return std::nullopt;
  }

  if (utmGnssPosition.zone_ < 1 || utmGnssPosition.zone_ > 60) {
    logging::log(EventSeverity::kWarning, "Failed to convert UTM to LLA because the UTM zone is out of range.");
    return std::nullopt;
  }

  const bool isNorthHemisphere{utmGnssPosition.hemisphere_ == GnssUtmHemisphere::kNorth};

  GeoFloatingPointType latitudeDeg{0.0};
  GeoFloatingPointType longitudeDeg{0.0};
  GeoFloatingPointType gamma{0.0};
  GeoFloatingPointType k{0.0};
  try {
    GeographicLib::UTMUPS::Reverse(utmGnssPosition.zone_, isNorthHemisphere, utmGnssPosition.eastingMeters_,
                                   utmGnssPosition.northingMeters_, latitudeDeg, longitudeDeg, gamma, k);
  } catch (const std::exception& exception) {
    logging::log(EventSeverity::kWarning, "Failed to convert UTM to LLA: " + std::string(exception.what()));
    return std::nullopt;
  }

  return GnssLlaPosition{latitudeDeg, longitudeDeg, utmGnssPosition.altitudeMeters_};
}

GeodeticFrameMetadata initializeGeodeticFrameMetadata(const GnssLlaStamped& llaGnssAtEnuOrigin) {
  static const std::string kGeodeticCrs{"EPSG:4979"};
  static const std::string kGeodeticDatum{"WGS84"};
  static const std::string kVerticalDatum{"ellipsoidal"};

  GeodeticFrameMetadata geodeticFrameMetadata;
  geodeticFrameMetadata.stamp_ = llaGnssAtEnuOrigin.stamp_;
  geodeticFrameMetadata.T_lla_enu_ = llaGnssAtEnuOrigin.position_;
  geodeticFrameMetadata.crs_ = kGeodeticCrs;
  geodeticFrameMetadata.datum_ = kGeodeticDatum;
  geodeticFrameMetadata.verticalDatum_ = kVerticalDatum;

  return geodeticFrameMetadata;
}

GeoVector3 convertLlaToEcef(const GnssLlaStamped& llaGnssMeasurement) {
  if (!isFiniteLla(llaGnssMeasurement)) {
    logging::log(EventSeverity::kWarning, "Failed to convert LLA to ECEF because LLA measurement contains non-finite coordinates.");
    return GeoVector3::Zero();
  }

  const GeographicLib::Geocentric geocentricEarth{GeographicLib::Geocentric::WGS84()};
  GeoFloatingPointType xMeters{0.0};
  GeoFloatingPointType yMeters{0.0};
  GeoFloatingPointType zMeters{0.0};
  geocentricEarth.Forward(llaGnssMeasurement.position_.latitudeDeg_, llaGnssMeasurement.position_.longitudeDeg_,
                          llaGnssMeasurement.position_.altitudeMeters_, xMeters, yMeters, zMeters);
  GeoVector3 t_ecef_gnss{xMeters, yMeters, zMeters};

  return t_ecef_gnss;
}

GeoRotationMatrix buildEcefToEnuRotation(const GeoFloatingPointType latitudeDeg, const GeoFloatingPointType longitudeDeg) {
  static constexpr int kRotationMatrixSize{9};

  if (!isFiniteGeoCoordinate(latitudeDeg) || !isFiniteGeoCoordinate(longitudeDeg)) {
    logging::log(EventSeverity::kWarning, "Failed to build ECEF-to-ENU rotation because latitude or longitude is non-finite.");
    // TODO Rather return std::nullopt!!!
    return GeoRotationMatrix::Identity();
  }

  const GeographicLib::Geocentric geocentricEarth{GeographicLib::Geocentric::WGS84()};
  std::vector<GeoFloatingPointType> rotationMatrixEcefFromEnu(kRotationMatrixSize, 0.0);
  GeoFloatingPointType xMeters{0.0};
  GeoFloatingPointType yMeters{0.0};
  GeoFloatingPointType zMeters{0.0};
  geocentricEarth.Forward(latitudeDeg, longitudeDeg, 0.0, xMeters, yMeters, zMeters, rotationMatrixEcefFromEnu);

  GeoRotationMatrix R_ecef_enu = GeoRotationMatrix::Zero();
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      R_ecef_enu(row, col) = rotationMatrixEcefFromEnu[static_cast<size_t>(row * 3 + col)];
    }
  }

  if (!R_ecef_enu.allFinite()) {
    logging::log(EventSeverity::kWarning, "Failed to build ECEF-to-ENU rotation because GeographicLib returned a non-finite matrix.");
    return GeoRotationMatrix::Identity();
    // TODO Rather return std::nullopt!!!
  }

  const GeoRotationMatrix R_enu_ecef = R_ecef_enu.transpose();
  return R_enu_ecef;
}

std::optional<slam::GnssUtmPosition> convertLlaToUtm(const GnssLlaStamped& llaGnssMeasurement) {
  if (!isFiniteLla(llaGnssMeasurement)) {
    logging::log(EventSeverity::kWarning, "Failed to convert LLA to UTM because LLA measurement contains non-finite coordinates.");
    return std::nullopt;
  }

  int zone{0};
  bool isNorthHemisphere{true};
  GeoFloatingPointType eastingMeters{0.0};
  GeoFloatingPointType northingMeters{0.0};
  try {
    GeographicLib::UTMUPS::Forward(llaGnssMeasurement.position_.latitudeDeg_, llaGnssMeasurement.position_.longitudeDeg_, zone,
                                   isNorthHemisphere, eastingMeters, northingMeters);
  } catch (const std::exception& exception) {
    logging::log(EventSeverity::kWarning, "Failed to convert LLA to UTM: " + std::string(exception.what()));
    return std::nullopt;
  }

  slam::GnssUtmPosition result;
  result.zone_ = zone;
  result.hemisphere_ = isNorthHemisphere ? GnssUtmHemisphere::kNorth : GnssUtmHemisphere::kSouth;
  result.eastingMeters_ = eastingMeters;
  result.northingMeters_ = northingMeters;
  result.altitudeMeters_ = llaGnssMeasurement.position_.altitudeMeters_;
  return result;
}

std::optional<slam::GnssUtmPosition> convertEnuToUtm(const GeoVector3& t_enu_point, const GeodeticFrameMetadata& geodeticFrameMetadata,
                                                     const std::string& enuFrameId) {
  const auto llaMeasurement = convertEnuToLlaGnssMeasurement(t_enu_point, geodeticFrameMetadata, enuFrameId, geodeticFrameMetadata.stamp_);
  if (!llaMeasurement.has_value()) {
    return std::nullopt;
  }

  return convertLlaToUtm(llaMeasurement.value());
}

std::optional<GnssLlaStamped> convertEnuToLlaGnssMeasurement(const GeoVector3& t_enu_point,
                                                             const GeodeticFrameMetadata& geodeticFrameMetadata,
                                                             const std::string& enuFrameId, const TimePoint& stamp,
                                                             const GnssFixType fixType) {
  if (!t_enu_point.allFinite()) {
    logging::log(EventSeverity::kWarning, "Failed to convert ENU to LLA because ENU point contains non-finite coordinates.");
    return std::nullopt;
  }

  const GeographicLib::Geocentric geocentricEarth{GeographicLib::Geocentric::WGS84()};
  const GeographicLib::LocalCartesian localCartesian(geodeticFrameMetadata.T_lla_enu_.latitudeDeg_,
                                                     geodeticFrameMetadata.T_lla_enu_.longitudeDeg_,
                                                     geodeticFrameMetadata.T_lla_enu_.altitudeMeters_, geocentricEarth);
  GeoFloatingPointType latitudeDeg{0.0};
  GeoFloatingPointType longitudeDeg{0.0};
  GeoFloatingPointType altitudeMeters{0.0};
  localCartesian.Reverse(t_enu_point.x(), t_enu_point.y(), t_enu_point.z(), latitudeDeg, longitudeDeg, altitudeMeters);

  const GnssLlaStamped llaMeasurement(stamp, enuFrameId, latitudeDeg, longitudeDeg, altitudeMeters, fixType);
  return llaMeasurement;
}

std::optional<GnssEnuStamped> convertLlaToEnuGnssMeasurement(const GnssLlaStamped& llaGnssMeasurement,
                                                             const GeodeticFrameMetadata& geodeticFrameMetadata,
                                                             const std::string& enuFrameId) {
  if (!isFiniteLla(llaGnssMeasurement)) {
    logging::log(EventSeverity::kWarning, "Failed to convert LLA to ENU because LLA measurement contains non-finite coordinates.");
    return std::nullopt;
  }

  const GeographicLib::Geocentric geocentricEarth{GeographicLib::Geocentric::WGS84()};
  const GeographicLib::LocalCartesian localCartesian(geodeticFrameMetadata.T_lla_enu_.latitudeDeg_,
                                                     geodeticFrameMetadata.T_lla_enu_.longitudeDeg_,
                                                     geodeticFrameMetadata.T_lla_enu_.altitudeMeters_, geocentricEarth);
  GeoFloatingPointType eastMeters{0.0};
  GeoFloatingPointType northMeters{0.0};
  GeoFloatingPointType upMeters{0.0};
  localCartesian.Forward(llaGnssMeasurement.position_.latitudeDeg_, llaGnssMeasurement.position_.longitudeDeg_,
                         llaGnssMeasurement.position_.altitudeMeters_, eastMeters, northMeters, upMeters);
  GeoVector3 t_enu_gnss{eastMeters, northMeters, upMeters};

  return GnssEnuStamped(llaGnssMeasurement.stamp_, enuFrameId, std::move(t_enu_gnss), llaGnssMeasurement.fixType_,
                        llaGnssMeasurement.positionCovariance_);
}

}  // namespace spatial_atlas::slam::gnss
