#include <gtest/gtest.h>

#include <flatbuffers/flatbuffers.h>

#include <sensors/GnssLlaStamped.hpp>

#include "file_handling_flatbuffers/serialization_geodetics.hpp"

namespace file_handling_flatbuffers {

TEST(SerializationGeodeticsTest, GnssLlaPositionRoundTripPreservesData) {
  const spatial_atlas::sensors::GnssLlaPosition original{
      .latitudeDeg_ = 46.5317,
      .longitudeDeg_ = 6.6006,
      .altitudeMeters_ = 490.49,
  };

  flatbuffers::FlatBufferBuilder builder;
  const auto serialized = serializeGnssLlaPosition(builder, original);
  ASSERT_TRUE(serialized.has_value()) << serialized.error().details_;
  builder.Finish(serialized.value());

  const auto* root = flatbuffers::GetRoot<file_handling::fbs::GnssLlaPosition>(builder.GetBufferPointer());
  const auto deserialized = deserializeGnssLlaPosition(*root);
  ASSERT_TRUE(deserialized.has_value()) << deserialized.error().details_;

  EXPECT_DOUBLE_EQ(deserialized->latitudeDeg_, original.latitudeDeg_);
  EXPECT_DOUBLE_EQ(deserialized->longitudeDeg_, original.longitudeDeg_);
  EXPECT_DOUBLE_EQ(deserialized->altitudeMeters_, original.altitudeMeters_);
}

TEST(SerializationGeodeticsTest, UtmPositionRoundTripPreservesData) {
  const spatial_atlas::sensors::GnssUtmPosition original{
      .zone_ = 32,
      .hemisphere_ = spatial_atlas::sensors::GnssUtmHemisphere::kNorth,
      .eastingMeters_ = 259123.45,
      .northingMeters_ = 5123456.78,
      .altitudeMeters_ = 489.12,
  };

  flatbuffers::FlatBufferBuilder builder;
  const auto serialized = serializeUtmPosition(builder, original);
  ASSERT_TRUE(serialized.has_value()) << serialized.error().details_;
  builder.Finish(serialized.value());

  const auto* root = flatbuffers::GetRoot<file_handling::fbs::UtmPosition>(builder.GetBufferPointer());
  const auto deserialized = deserializeUtmPosition(*root);
  ASSERT_TRUE(deserialized.has_value()) << deserialized.error().details_;

  EXPECT_EQ(deserialized->zone_, original.zone_);
  EXPECT_EQ(deserialized->hemisphere_, original.hemisphere_);
  EXPECT_DOUBLE_EQ(deserialized->eastingMeters_, original.eastingMeters_);
  EXPECT_DOUBLE_EQ(deserialized->northingMeters_, original.northingMeters_);
  EXPECT_DOUBLE_EQ(deserialized->altitudeMeters_, original.altitudeMeters_);
}

TEST(SerializationGeodeticsTest, UtmPoseRoundTripPreservesData) {
  const spatial_atlas::sensors::GnssPoseUtm original{
      spatial_atlas::sensors::TimePoint{},
      "utm",
      "map",
      spatial_atlas::sensors::GnssUtmPosition{
          .zone_ = 32,
          .hemisphere_ = spatial_atlas::sensors::GnssUtmHemisphere::kSouth,
          .eastingMeters_ = 123.0,
          .northingMeters_ = 456.0,
          .altitudeMeters_ = 789.0,
      },
      spatial_atlas::sensors::Quaternion(0.9F, 0.1F, -0.2F, 0.3F).normalized(),
  };

  flatbuffers::FlatBufferBuilder builder;
  const auto serialized = serializeUtmPose(builder, original);
  ASSERT_TRUE(serialized.has_value()) << serialized.error().details_;
  builder.Finish(serialized.value());

  const auto* root = flatbuffers::GetRoot<file_handling::fbs::UtmPose>(builder.GetBufferPointer());
  const auto deserialized = deserializeUtmPose(*root, "utm", "map");
  ASSERT_TRUE(deserialized.has_value()) << deserialized.error().details_;

  EXPECT_EQ(deserialized->parentFrameId_, original.parentFrameId_);
  EXPECT_EQ(deserialized->childFrameId_, original.childFrameId_);
  EXPECT_EQ(deserialized->utmPosition_.zone_, original.utmPosition_.zone_);
  EXPECT_EQ(deserialized->utmPosition_.hemisphere_, original.utmPosition_.hemisphere_);
  EXPECT_DOUBLE_EQ(deserialized->utmPosition_.eastingMeters_, original.utmPosition_.eastingMeters_);
  EXPECT_DOUBLE_EQ(deserialized->utmPosition_.northingMeters_, original.utmPosition_.northingMeters_);
  EXPECT_DOUBLE_EQ(deserialized->utmPosition_.altitudeMeters_, original.utmPosition_.altitudeMeters_);
  EXPECT_TRUE(deserialized->orientation_.coeffs().isApprox(original.orientation_.coeffs()));
}

TEST(SerializationGeodeticsTest, GeodeticFrameMetadataRoundTripPreservesData) {
  const spatial_atlas::sensors::GeodeticFrameMetadata original{
      .stamp_ = spatial_atlas::sensors::TimePoint{},
      .T_lla_enu_ =
          {
              .latitudeDeg_ = 46.5317,
              .longitudeDeg_ = 6.6006,
              .altitudeMeters_ = 490.49,
          },
      .crs_ = "EPSG:4979",
      .datum_ = "WGS84",
      .verticalDatum_ = "ellipsoidal",
  };

  flatbuffers::FlatBufferBuilder builder;
  const auto serialized = serializeGeodeticFrameMetadata(builder, original);
  ASSERT_TRUE(serialized.has_value()) << serialized.error().details_;
  builder.Finish(serialized.value());

  const auto* root = flatbuffers::GetRoot<file_handling::fbs::GeodeticFrameMetadata>(builder.GetBufferPointer());
  const auto deserialized = deserializeGeodeticFrameMetadata(*root);
  ASSERT_TRUE(deserialized.has_value()) << deserialized.error().details_;

  EXPECT_DOUBLE_EQ(deserialized->T_lla_enu_.latitudeDeg_, original.T_lla_enu_.latitudeDeg_);
  EXPECT_DOUBLE_EQ(deserialized->T_lla_enu_.longitudeDeg_, original.T_lla_enu_.longitudeDeg_);
  EXPECT_DOUBLE_EQ(deserialized->T_lla_enu_.altitudeMeters_, original.T_lla_enu_.altitudeMeters_);
  EXPECT_EQ(deserialized->crs_, original.crs_);
  EXPECT_EQ(deserialized->datum_, original.datum_);
  EXPECT_EQ(deserialized->verticalDatum_, original.verticalDatum_);
}

}  // namespace file_handling_flatbuffers
