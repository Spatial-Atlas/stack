#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>

#include <sensors/GnssLlaStamped.hpp>

#include <slam/gnss/gnss_utilities.hpp>

namespace spatial_atlas::slam::ros2 {

constexpr slam::GeoFloatingPointType kTolerance{1e-6};
constexpr slam::GeoFloatingPointType kPositionToleranceMeters{1e-3};
constexpr slam::GeoFloatingPointType kReferenceLatitudeDeg{47.0};
constexpr slam::GeoFloatingPointType kReferenceLongitudeDeg{8.0};
constexpr slam::GeoFloatingPointType kReferenceAltitudeMeters{500.0};

slam::TimePoint makeTimePoint(const int32_t seconds, const uint32_t nanoseconds) {
  return slam::TimePoint(std::chrono::seconds(seconds) + std::chrono::nanoseconds(nanoseconds));
}

slam::GnssLlaStamped makeReferenceLlaMeasurement() {
  return slam::GnssLlaStamped(makeTimePoint(42, 1000U), "gnss", kReferenceLatitudeDeg, kReferenceLongitudeDeg, kReferenceAltitudeMeters,
                              slam::GnssFixType::kFix);
}

TEST(GnssUtilitiesTest, InitializeGeodeticFrameMetadataCopiesOriginAndEnuFrame) {
  const slam::GnssLlaStamped p_lla_gnss = makeReferenceLlaMeasurement();
  const std::string crs{"EPSG:4979"};
  const std::string datum{"WGS84"};
  const std::string verticalDatum{"ellipsoidal"};

  const slam::GeodeticFrameMetadata geodeticFrameMetadata = slam::gnss::initializeGeodeticFrameMetadata(p_lla_gnss);

  EXPECT_EQ(geodeticFrameMetadata.stamp_, p_lla_gnss.stamp_);
  EXPECT_DOUBLE_EQ(geodeticFrameMetadata.T_lla_enu_.latitudeDeg_, p_lla_gnss.position_.latitudeDeg_);
  EXPECT_DOUBLE_EQ(geodeticFrameMetadata.T_lla_enu_.longitudeDeg_, p_lla_gnss.position_.longitudeDeg_);
  EXPECT_DOUBLE_EQ(geodeticFrameMetadata.T_lla_enu_.altitudeMeters_, p_lla_gnss.position_.altitudeMeters_);
  EXPECT_EQ(geodeticFrameMetadata.crs_, crs);
  EXPECT_EQ(geodeticFrameMetadata.datum_, datum);
  EXPECT_EQ(geodeticFrameMetadata.verticalDatum_, verticalDatum);
}

TEST(GnssUtilitiesTest, ConvertLlaToUtmReturnsValidCoordinateForFiniteInput) {
  const slam::GnssLlaStamped p_lla_gnss = makeReferenceLlaMeasurement();

  const auto p_utm = slam::gnss::convertLlaToUtm(p_lla_gnss);

  ASSERT_TRUE(p_utm.has_value());
  EXPECT_GT(p_utm->zone_, 0);
  EXPECT_TRUE(std::isfinite(p_utm->eastingMeters_));
  EXPECT_TRUE(std::isfinite(p_utm->northingMeters_));
  EXPECT_DOUBLE_EQ(p_utm->altitudeMeters_, kReferenceAltitudeMeters);
}

TEST(GnssUtilitiesTest, ConvertLlaToUtmRejectsNonFiniteInput) {
  const slam::GeoFloatingPointType invalidLatitudeDeg{std::numeric_limits<slam::GeoFloatingPointType>::quiet_NaN()};
  const slam::GnssLlaStamped p_lla_gnss_invalid(makeTimePoint(7, 0U), "gnss", invalidLatitudeDeg, kReferenceLongitudeDeg,
                                                kReferenceAltitudeMeters, slam::GnssFixType::kFix);

  const auto p_utm = slam::gnss::convertLlaToUtm(p_lla_gnss_invalid);

  EXPECT_FALSE(p_utm.has_value());
}

TEST(GnssUtilitiesTest, ConvertLlaToEnuReturnsOriginAtReferencePoint) {
  const slam::GnssLlaStamped p_lla_gnss_origin = makeReferenceLlaMeasurement();
  const std::string enuFrameId{"enu"};
  const slam::GeodeticFrameMetadata geodeticFrameMetadata = slam::gnss::initializeGeodeticFrameMetadata(p_lla_gnss_origin);

  const auto p_enu_gnss = slam::gnss::convertLlaToEnuGnssMeasurement(p_lla_gnss_origin, geodeticFrameMetadata, enuFrameId);

  ASSERT_TRUE(p_enu_gnss.has_value());
  EXPECT_NEAR(p_enu_gnss->t_enu_gnss_.x(), 0.0, kPositionToleranceMeters);
  EXPECT_NEAR(p_enu_gnss->t_enu_gnss_.y(), 0.0, kPositionToleranceMeters);
  EXPECT_NEAR(p_enu_gnss->t_enu_gnss_.z(), 0.0, kPositionToleranceMeters);
}

TEST(GnssUtilitiesTest, ConvertEnuToUtmMatchesLlaToUtmAtEnuOrigin) {
  const slam::GnssLlaStamped p_lla_gnss_origin = makeReferenceLlaMeasurement();
  const std::string enuFrameId{"enu"};
  const slam::GeodeticFrameMetadata geodeticFrameMetadata = slam::gnss::initializeGeodeticFrameMetadata(p_lla_gnss_origin);
  const slam::GeoVector3 p_enu_origin = slam::GeoVector3::Zero();

  const auto p_utm_from_lla = slam::gnss::convertLlaToUtm(p_lla_gnss_origin);
  const auto p_utm_from_enu = slam::gnss::convertEnuToUtm(p_enu_origin, geodeticFrameMetadata, enuFrameId);

  ASSERT_TRUE(p_utm_from_lla.has_value());
  ASSERT_TRUE(p_utm_from_enu.has_value());
  EXPECT_EQ(p_utm_from_enu->zone_, p_utm_from_lla->zone_);
  EXPECT_EQ(p_utm_from_enu->hemisphere_, p_utm_from_lla->hemisphere_);
  EXPECT_NEAR(p_utm_from_enu->eastingMeters_, p_utm_from_lla->eastingMeters_, kPositionToleranceMeters);
  EXPECT_NEAR(p_utm_from_enu->northingMeters_, p_utm_from_lla->northingMeters_, kPositionToleranceMeters);
  EXPECT_NEAR(p_utm_from_enu->altitudeMeters_, p_utm_from_lla->altitudeMeters_, kTolerance);
}

}  // namespace spatial_atlas::slam::ros2
