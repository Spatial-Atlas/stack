#pragma once

#include <optional>
#include <string>

#include <Eigen/Core>

#include <sensors/GeodeticFrameMetadata.hpp>
#include <sensors/GnssEnuStamped.hpp>
#include <sensors/GnssLlaStamped.hpp>
#include <sensors/GnssPoseUtm.hpp>

#include "slam/data_structures/typedefs.hpp"

namespace spatial_atlas::slam::gnss {

GeodeticFrameMetadata initializeGeodeticFrameMetadata(const GnssLlaStamped& llaGnssAtEnuOrigin);

std::optional<GnssLlaPosition> convertUtmToLlaPosition(const GnssUtmPosition& utmGnssPosition);

GeoVector3 convertLlaToEcef(const GnssLlaStamped& llaGnssMeasurement);

GeoRotationMatrix buildEcefToEnuRotation(GeoFloatingPointType latitudeDeg, GeoFloatingPointType longitudeDeg);

std::optional<slam::GnssUtmPosition> convertLlaToUtm(const GnssLlaStamped& llaGnssMeasurement);

std::optional<slam::GnssUtmPosition> convertEnuToUtm(const GeoVector3& t_enu_point, const GeodeticFrameMetadata& geodeticFrameMetadata,
                                                     const std::string& enuFrameId);

std::optional<GnssLlaStamped> convertEnuToLlaGnssMeasurement(const GeoVector3& t_enu_point,
                                                             const GeodeticFrameMetadata& geodeticFrameMetadata,
                                                             const std::string& enuFrameId, const TimePoint& stamp,
                                                             GnssFixType fixType = GnssFixType::kFix);

std::optional<GnssEnuStamped> convertLlaToEnuGnssMeasurement(const GnssLlaStamped& llaGnssMeasurement,
                                                             const GeodeticFrameMetadata& geodeticFrameMetadata,
                                                             const std::string& enuFrameId);

}  // namespace spatial_atlas::slam::gnss
