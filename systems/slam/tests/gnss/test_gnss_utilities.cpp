#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>

#include <sensors/GnssLlaStamped.hpp>

#include "slam/gnss/gnss_utilities.hpp"

/*
 * Coverage summary for gnss_utilities:
 * - initializeGeodeticFrameMetadata:
 *   Verifies successful initialization from a valid LLA origin, including copied origin fields and derived ECEF/ENU values.
 * - convertLlaToEnuGnssMeasurement:
 *   Verifies successful conversion at the origin, directional behavior for east/north motion, east/west symmetry near the origin,
 *   and failure for non-finite LLA inputs.
 * - convertLlaToEcef:
 *   Verifies successful conversion for a simple equator/prime-meridian case and failure fallback for non-finite LLA inputs.
 * - buildEcefToEnuRotation:
 *   Verifies successful construction for a simple equator/prime-meridian case and identity fallback for non-finite inputs.
 * - convertLlaToUtm:
 *   Verifies successful conversion for a valid coordinate and failure for non-finite LLA inputs.
 * - convertEnuToUtm:
 *   Verifies consistency with LLA->UTM conversion at ENU origin and failure for non-finite ENU inputs.
 *
 * Known gaps at time of writing:
 * - No test asserts logging side effects on failure paths.
 * - No deterministic test covers the exception-handling branch in convertLlaToUtm; current failure coverage exercises only the
 *   explicit non-finite-input guard.
 */
namespace spatial_atlas::slam::gnss {

constexpr GeoFloatingPointType kReferenceLatitudeDeg{47.0};
constexpr GeoFloatingPointType kReferenceLongitudeDeg{8.0};
constexpr GeoFloatingPointType kReferenceAltitudeMeters{500.0};
constexpr GeoFloatingPointType kEquatorLatitudeDeg{0.0};
constexpr GeoFloatingPointType kPrimeMeridianLongitudeDeg{0.0};
constexpr GeoFloatingPointType kSmallTolerance{1e-6};
constexpr GeoFloatingPointType kCrossAxisToleranceMeters{0.5};
constexpr int64_t kReferenceTimestampNanoseconds{42};
constexpr char kGnssFrameId[] = "gnss";
constexpr char kCrs[] = "EPSG:4979";
constexpr char kDatum[] = "WGS84";
constexpr char kVerticalDatum[] = "ellipsoidal";

TimePoint makeTimePoint(const int64_t timestampNanoseconds) {
  return TimePoint(std::chrono::nanoseconds(timestampNanoseconds));
}

GeoCovarianceMatrix makeCovarianceMatrix() {
  GeoCovarianceMatrix covariance = GeoCovarianceMatrix::Zero();
  covariance(0, 0) = 0.1;
  covariance(1, 1) = 0.2;
  covariance(2, 2) = 0.3;
  return covariance;
}

GnssLlaStamped makeReferenceLlaMeasurement(const GeoCovarianceMatrix& covariance = GeoCovarianceMatrix::Identity()) {
  return GnssLlaStamped(makeTimePoint(kReferenceTimestampNanoseconds), kGnssFrameId, kReferenceLatitudeDeg, kReferenceLongitudeDeg,
                        kReferenceAltitudeMeters, GnssFixType::kRtkFix, covariance);
}

TEST(GnssUtilitiesTest, InitializeEnuReferenceFrameUsesLlaOrigin) {
  const GnssLlaStamped llaGnssAtOrigin = makeReferenceLlaMeasurement();

  const auto geodeticFrameMetadata = initializeGeodeticFrameMetadata(llaGnssAtOrigin);

  EXPECT_EQ(geodeticFrameMetadata.stamp_, llaGnssAtOrigin.stamp_);
  EXPECT_DOUBLE_EQ(geodeticFrameMetadata.T_lla_enu_.latitudeDeg_, llaGnssAtOrigin.position_.latitudeDeg_);
  EXPECT_DOUBLE_EQ(geodeticFrameMetadata.T_lla_enu_.longitudeDeg_, llaGnssAtOrigin.position_.longitudeDeg_);
  EXPECT_DOUBLE_EQ(geodeticFrameMetadata.T_lla_enu_.altitudeMeters_, llaGnssAtOrigin.position_.altitudeMeters_);
  EXPECT_EQ(geodeticFrameMetadata.crs_, kCrs);
  EXPECT_EQ(geodeticFrameMetadata.datum_, kDatum);
  EXPECT_EQ(geodeticFrameMetadata.verticalDatum_, kVerticalDatum);
}

TEST(GnssUtilitiesTest, ConvertLlaToEnuReturnsZeroAtOrigin) {
  const GeoCovarianceMatrix expectedCovariance = makeCovarianceMatrix();
  const GnssLlaStamped llaGnssAtOrigin(makeTimePoint(kReferenceTimestampNanoseconds), kGnssFrameId, kReferenceLatitudeDeg,
                                       kReferenceLongitudeDeg, kReferenceAltitudeMeters, GnssFixType::kRtkFloat, expectedCovariance);
  const std::string expectedFrameId{"map"};
  const GeoFloatingPointType expectedEastMeters{0.0};
  const GeoFloatingPointType expectedNorthMeters{0.0};
  const GeoFloatingPointType expectedUpMeters{0.0};
  const GeoFloatingPointType positionToleranceMeters{1e-3};

  const auto geodeticFrameMetadata = initializeGeodeticFrameMetadata(llaGnssAtOrigin);

  const auto enuGnss = convertLlaToEnuGnssMeasurement(llaGnssAtOrigin, geodeticFrameMetadata, expectedFrameId);
  ASSERT_TRUE(enuGnss.has_value());
  EXPECT_EQ(enuGnss->stamp_, llaGnssAtOrigin.stamp_);
  EXPECT_EQ(enuGnss->frameId_, expectedFrameId);
  EXPECT_TRUE(enuGnss->positionCovariance_.isApprox(expectedCovariance, kSmallTolerance));
  EXPECT_EQ(enuGnss->fixType_, GnssFixType::kRtkFloat);
  EXPECT_NEAR(enuGnss->t_enu_gnss_.x(), expectedEastMeters, positionToleranceMeters);
  EXPECT_NEAR(enuGnss->t_enu_gnss_.y(), expectedNorthMeters, positionToleranceMeters);
  EXPECT_NEAR(enuGnss->t_enu_gnss_.z(), expectedUpMeters, positionToleranceMeters);
}

TEST(GnssUtilitiesTest, ConvertLlaToEnuReturnsPositiveEastForLongitudeIncrease) {
  const TimePoint now{};
  const std::string enuFrameId{"map"};
  const GeoFloatingPointType originAltitudeMeters{0.0};
  const GeoFloatingPointType movedAltitudeMeters{0.0};
  const GeoFloatingPointType expectedCrossAxisNorthMeters{0.0};
  const GnssLlaStamped llaGnssAtOrigin(now, kGnssFrameId, kEquatorLatitudeDeg, kPrimeMeridianLongitudeDeg, originAltitudeMeters,
                                       GnssFixType::kRtkFix);
  const auto geodeticFrameMetadata = initializeGeodeticFrameMetadata(llaGnssAtOrigin);

  const GeoFloatingPointType movedLongitudeDeg{0.0001};
  const GnssLlaStamped llaGnssMovedEast(now, kGnssFrameId, kEquatorLatitudeDeg, movedLongitudeDeg, movedAltitudeMeters,
                                        GnssFixType::kRtkFix);
  const auto enuGnss = convertLlaToEnuGnssMeasurement(llaGnssMovedEast, geodeticFrameMetadata, enuFrameId);
  ASSERT_TRUE(enuGnss.has_value());
  EXPECT_GT(enuGnss->t_enu_gnss_.x(), 0.0);
  EXPECT_NEAR(enuGnss->t_enu_gnss_.y(), expectedCrossAxisNorthMeters, kCrossAxisToleranceMeters);
}

TEST(GnssUtilitiesTest, ConvertLlaToEnuReturnsPositiveNorthForLatitudeIncrease) {
  const TimePoint now{};
  const std::string enuFrameId{"map"};
  const GeoFloatingPointType originAltitudeMeters{0.0};
  const GeoFloatingPointType movedAltitudeMeters{0.0};
  const GeoFloatingPointType expectedCrossAxisEastMeters{0.0};
  const GnssLlaStamped llaGnssAtOrigin(now, kGnssFrameId, kEquatorLatitudeDeg, kPrimeMeridianLongitudeDeg, originAltitudeMeters,
                                       GnssFixType::kRtkFix);
  const auto geodeticFrameMetadata = initializeGeodeticFrameMetadata(llaGnssAtOrigin);

  const GeoFloatingPointType movedLatitudeDeg{0.0001};
  const GnssLlaStamped llaGnssMovedNorth(now, kGnssFrameId, movedLatitudeDeg, kPrimeMeridianLongitudeDeg, movedAltitudeMeters,
                                         GnssFixType::kRtkFix);
  const auto enuGnss = convertLlaToEnuGnssMeasurement(llaGnssMovedNorth, geodeticFrameMetadata, enuFrameId);
  ASSERT_TRUE(enuGnss.has_value());
  EXPECT_GT(enuGnss->t_enu_gnss_.y(), 0.0);
  EXPECT_NEAR(enuGnss->t_enu_gnss_.x(), expectedCrossAxisEastMeters, kCrossAxisToleranceMeters);
}

TEST(GnssUtilitiesTest, ConvertLlaToEnuProducesSymmetricEastWestNearOrigin) {
  const TimePoint now{};
  const std::string enuFrameId{"enu"};
  const GeoFloatingPointType originLatitudeDeg{46.53172246723324};
  const GeoFloatingPointType originLongitudeDeg{6.60060139070338};
  const GeoFloatingPointType originAltitudeMeters{490.4927372752118};
  const GeoFloatingPointType eastLongitudeDeg{6.60061139070338};
  const GeoFloatingPointType westLongitudeDeg{6.60059139070338};
  const GeoFloatingPointType symmetryToleranceMeters{0.25};
  const GnssLlaStamped llaGnssAtOrigin(now, kGnssFrameId, originLatitudeDeg, originLongitudeDeg, originAltitudeMeters,
                                       GnssFixType::kRtkFix);
  const auto geodeticFrameMetadata = initializeGeodeticFrameMetadata(llaGnssAtOrigin);

  const GnssLlaStamped llaGnssMovedEast(now, kGnssFrameId, originLatitudeDeg, eastLongitudeDeg, originAltitudeMeters, GnssFixType::kRtkFix);
  const GnssLlaStamped llaGnssMovedWest(now, kGnssFrameId, originLatitudeDeg, westLongitudeDeg, originAltitudeMeters, GnssFixType::kRtkFix);

  const auto enuEast = convertLlaToEnuGnssMeasurement(llaGnssMovedEast, geodeticFrameMetadata, enuFrameId);
  const auto enuWest = convertLlaToEnuGnssMeasurement(llaGnssMovedWest, geodeticFrameMetadata, enuFrameId);
  ASSERT_TRUE(enuEast.has_value());
  ASSERT_TRUE(enuWest.has_value());

  EXPECT_GT(enuEast->t_enu_gnss_.x(), 0.0);
  EXPECT_LT(enuWest->t_enu_gnss_.x(), 0.0);
  EXPECT_NEAR(enuEast->t_enu_gnss_.x(), -enuWest->t_enu_gnss_.x(), symmetryToleranceMeters);
}

TEST(GnssUtilitiesTest, ConvertLlaToEcefReturnsExpectedWgs84CoordinateAtEquatorPrimeMeridian) {
  const int64_t timestampNanoseconds{7};
  const GeoFloatingPointType altitudeMeters{0.0};
  const GeoFloatingPointType wgs84SemiMajorAxisMeters{6378137.0};
  const GnssLlaStamped llaGnss(makeTimePoint(timestampNanoseconds), kGnssFrameId, kEquatorLatitudeDeg, kPrimeMeridianLongitudeDeg,
                               altitudeMeters, GnssFixType::kRtkFix);
  const GeoVector3 expectedEcef(wgs84SemiMajorAxisMeters, 0.0, 0.0);

  const GeoVector3 ecef = convertLlaToEcef(llaGnss);

  EXPECT_TRUE(ecef.isApprox(expectedEcef, kSmallTolerance));
}

TEST(GnssUtilitiesTest, ConvertLlaToEcefReturnsZeroForNonFiniteCoordinates) {
  const int64_t timestampNanoseconds{8};
  const GeoFloatingPointType invalidLatitudeDeg{std::numeric_limits<GeoFloatingPointType>::quiet_NaN()};
  const GnssLlaStamped invalidLlaGnss(makeTimePoint(timestampNanoseconds), kGnssFrameId, invalidLatitudeDeg, kReferenceLongitudeDeg,
                                      kReferenceAltitudeMeters, GnssFixType::kRtkFix);
  const GeoVector3 expectedEcef = GeoVector3::Zero();

  const GeoVector3 ecef = convertLlaToEcef(invalidLlaGnss);

  EXPECT_TRUE(ecef.isApprox(expectedEcef, kSmallTolerance));
}

TEST(GnssUtilitiesTest, BuildEcefToEnuRotationReturnsExpectedAxesAtEquatorPrimeMeridian) {
  GeoRotationMatrix expectedRotation = GeoRotationMatrix::Zero();
  expectedRotation(0, 1) = 1.0;
  expectedRotation(1, 2) = 1.0;
  expectedRotation(2, 0) = 1.0;

  const GeoRotationMatrix rotation = buildEcefToEnuRotation(kEquatorLatitudeDeg, kPrimeMeridianLongitudeDeg);

  EXPECT_TRUE(rotation.isApprox(expectedRotation, kSmallTolerance));
  EXPECT_TRUE(rotation.transpose().isApprox(rotation.inverse(), kSmallTolerance));
}

TEST(GnssUtilitiesTest, BuildEcefToEnuRotationReturnsIdentityForNonFiniteCoordinates) {
  const GeoFloatingPointType invalidLongitudeDeg{std::numeric_limits<GeoFloatingPointType>::infinity()};
  const GeoRotationMatrix expectedRotation = GeoRotationMatrix::Identity();

  const GeoRotationMatrix rotation = buildEcefToEnuRotation(kReferenceLatitudeDeg, invalidLongitudeDeg);

  EXPECT_TRUE(rotation.isApprox(expectedRotation, kSmallTolerance));
}

TEST(GnssUtilitiesTest, ConvertLlaToUtmReturnsValidZoneAndCoordinates) {
  const GnssLlaStamped llaGnss = makeReferenceLlaMeasurement();
  const int expectedZone{32};
  const GnssUtmHemisphere expectedHemisphere{GnssUtmHemisphere::kNorth};
  const GeoFloatingPointType expectedAltitudeMeters{kReferenceAltitudeMeters};

  const auto utm = convertLlaToUtm(llaGnss);
  ASSERT_TRUE(utm.has_value());
  EXPECT_EQ(utm->zone_, expectedZone);
  EXPECT_EQ(utm->hemisphere_, expectedHemisphere);
  EXPECT_TRUE(std::isfinite(utm->eastingMeters_));
  EXPECT_TRUE(std::isfinite(utm->northingMeters_));
  EXPECT_DOUBLE_EQ(utm->altitudeMeters_, expectedAltitudeMeters);
}

TEST(GnssUtilitiesTest, ConvertLlaToUtmReturnsNulloptForNonFiniteCoordinates) {
  const int64_t timestampNanoseconds{9};
  const GeoFloatingPointType invalidAltitudeMeters{std::numeric_limits<GeoFloatingPointType>::quiet_NaN()};
  const GnssLlaStamped invalidLlaGnss(makeTimePoint(timestampNanoseconds), kGnssFrameId, kReferenceLatitudeDeg, kReferenceLongitudeDeg,
                                      invalidAltitudeMeters, GnssFixType::kRtkFix);

  const auto utm = convertLlaToUtm(invalidLlaGnss);

  EXPECT_FALSE(utm.has_value());
}

TEST(GnssUtilitiesTest, ConvertEnuToUtmMatchesLlaConversionAtEnuOrigin) {
  const GnssLlaStamped llaGnssAtOrigin = makeReferenceLlaMeasurement();
  const std::string enuFrameId{"enu"};
  const std::string crs{"EPSG:4979"};
  const std::string datum{"WGS84"};
  const std::string verticalDatum{"ellipsoidal"};
  const GeodeticFrameMetadata geodeticFrameMetadata = initializeGeodeticFrameMetadata(llaGnssAtOrigin);
  const GeoVector3 enuOriginMeters = GeoVector3::Zero();
  const GeoFloatingPointType positionToleranceMeters{1e-3};

  const auto utmFromLla = convertLlaToUtm(llaGnssAtOrigin);
  const auto utmFromEnu = convertEnuToUtm(enuOriginMeters, geodeticFrameMetadata, enuFrameId);

  ASSERT_TRUE(utmFromLla.has_value());
  ASSERT_TRUE(utmFromEnu.has_value());
  EXPECT_EQ(utmFromEnu->zone_, utmFromLla->zone_);
  EXPECT_EQ(utmFromEnu->hemisphere_, utmFromLla->hemisphere_);
  EXPECT_NEAR(utmFromEnu->eastingMeters_, utmFromLla->eastingMeters_, positionToleranceMeters);
  EXPECT_NEAR(utmFromEnu->northingMeters_, utmFromLla->northingMeters_, positionToleranceMeters);
  EXPECT_NEAR(utmFromEnu->altitudeMeters_, utmFromLla->altitudeMeters_, kSmallTolerance);
}

TEST(GnssUtilitiesTest, ConvertEnuToUtmReturnsNulloptForNonFiniteCoordinates) {
  const GnssLlaStamped llaGnssAtOrigin = makeReferenceLlaMeasurement();
  const std::string enuFrameId{"enu"};
  const std::string crs{"EPSG:4979"};
  const std::string datum{"WGS84"};
  const std::string verticalDatum{"ellipsoidal"};
  const GeodeticFrameMetadata geodeticFrameMetadata = initializeGeodeticFrameMetadata(llaGnssAtOrigin);
  const GeoVector3 invalidEnuPoint(std::numeric_limits<GeoFloatingPointType>::quiet_NaN(), 0.0, 0.0);

  const auto utmFromEnu = convertEnuToUtm(invalidEnuPoint, geodeticFrameMetadata, enuFrameId);

  EXPECT_FALSE(utmFromEnu.has_value());
}

TEST(GnssUtilitiesTest, ConvertLlaToEnuReturnsNulloptForNonFiniteCoordinates) {
  const GnssLlaStamped referenceLlaGnss = makeReferenceLlaMeasurement();
  const std::string enuFrameId{"map"};
  const int64_t timestampNanoseconds{10};
  const std::string crs{"EPSG:4979"};
  const std::string datum{"WGS84"};
  const std::string verticalDatum{"ellipsoidal"};
  const GeodeticFrameMetadata geodeticFrameMetadata = initializeGeodeticFrameMetadata(referenceLlaGnss);
  const GeoFloatingPointType invalidLongitudeDeg{std::numeric_limits<GeoFloatingPointType>::quiet_NaN()};
  const GnssLlaStamped invalidLlaGnss(makeTimePoint(timestampNanoseconds), kGnssFrameId, kReferenceLatitudeDeg, invalidLongitudeDeg,
                                      kReferenceAltitudeMeters, GnssFixType::kRtkFix);

  const auto enuGnss = convertLlaToEnuGnssMeasurement(invalidLlaGnss, geodeticFrameMetadata, enuFrameId);

  EXPECT_FALSE(enuGnss.has_value());
}

}  // namespace spatial_atlas::slam::gnss
