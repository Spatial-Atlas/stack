#include "file_handling_flatbuffers/serialization_geodetics.hpp"

#include <utility>

#include "file_handling_flatbuffers/serialization_time.hpp"

namespace file_handling_flatbuffers {

tl::expected<flatbuffers::Offset<file_handling::fbs::GnssLlaPosition>, FileErrorDescriptor> serializeGnssLlaPosition(
    flatbuffers::FlatBufferBuilder& builder, const spatial_atlas::sensors::GnssLlaPosition& llaPosition) {
  return file_handling::fbs::CreateGnssLlaPosition(builder, llaPosition.latitudeDeg_, llaPosition.longitudeDeg_,
                                                   llaPosition.altitudeMeters_);
}

tl::expected<spatial_atlas::sensors::GnssLlaPosition, FileErrorDescriptor> deserializeGnssLlaPosition(
    const file_handling::fbs::GnssLlaPosition& serializedLlaPosition) {
  return spatial_atlas::sensors::GnssLlaPosition{
      .latitudeDeg_ = serializedLlaPosition.latitude_deg(),
      .longitudeDeg_ = serializedLlaPosition.longitude_deg(),
      .altitudeMeters_ = serializedLlaPosition.altitude_m(),
  };
}

tl::expected<file_handling::fbs::UtmHemisphere, FileErrorDescriptor> serializeUtmHemisphere(
    const spatial_atlas::sensors::GnssUtmHemisphere hemisphere) {
  switch (hemisphere) {
    case spatial_atlas::sensors::GnssUtmHemisphere::kNorth:
      return file_handling::fbs::UtmHemisphere_North;
    case spatial_atlas::sensors::GnssUtmHemisphere::kSouth:
      return file_handling::fbs::UtmHemisphere_South;
  }
  return tl::unexpected(FileErrorDescriptor{
      .code_ = FileErrorDescriptor::Code::kInvalidRequest,
      .details_ = "UTM hemisphere enum value is invalid.",
  });
}

tl::expected<spatial_atlas::sensors::GnssUtmHemisphere, FileErrorDescriptor> deserializeUtmHemisphere(
    const file_handling::fbs::UtmHemisphere hemisphere) {
  switch (hemisphere) {
    case file_handling::fbs::UtmHemisphere_North:
      return spatial_atlas::sensors::GnssUtmHemisphere::kNorth;
    case file_handling::fbs::UtmHemisphere_South:
      return spatial_atlas::sensors::GnssUtmHemisphere::kSouth;
    default:
      return tl::unexpected(FileErrorDescriptor{
          .code_ = FileErrorDescriptor::Code::kMalformedFileContent,
          .details_ = "Serialized UTM hemisphere enum is invalid.",
      });
  }
}

tl::expected<flatbuffers::Offset<file_handling::fbs::UtmPosition>, FileErrorDescriptor> serializeUtmPosition(
    flatbuffers::FlatBufferBuilder& builder, const spatial_atlas::sensors::GnssUtmPosition& utmPosition) {
  const auto hemisphere = serializeUtmHemisphere(utmPosition.hemisphere_);
  if (!hemisphere.has_value()) {
    return tl::unexpected(hemisphere.error());
  }

  return file_handling::fbs::CreateUtmPosition(builder, utmPosition.zone_, hemisphere.value(), utmPosition.eastingMeters_,
                                               utmPosition.northingMeters_, utmPosition.altitudeMeters_);
}

tl::expected<spatial_atlas::sensors::GnssUtmPosition, FileErrorDescriptor> deserializeUtmPosition(
    const file_handling::fbs::UtmPosition& serializedUtmPosition) {
  const auto hemisphere = deserializeUtmHemisphere(serializedUtmPosition.hemisphere());
  if (!hemisphere.has_value()) {
    return tl::unexpected(hemisphere.error());
  }

  return spatial_atlas::sensors::GnssUtmPosition{
      .zone_ = serializedUtmPosition.zone(),
      .hemisphere_ = hemisphere.value(),
      .eastingMeters_ = serializedUtmPosition.easting_m(),
      .northingMeters_ = serializedUtmPosition.northing_m(),
      .altitudeMeters_ = serializedUtmPosition.altitude_m(),
  };
}

tl::expected<flatbuffers::Offset<file_handling::fbs::UtmPose>, FileErrorDescriptor> serializeUtmPose(
    flatbuffers::FlatBufferBuilder& builder, const spatial_atlas::sensors::GnssPoseUtm& T_utm_child) {
  const auto utmPositionOffset = serializeUtmPosition(builder, T_utm_child.utmPosition_);
  if (!utmPositionOffset.has_value()) {
    return tl::unexpected(utmPositionOffset.error());
  }

  const auto orientationOffset = serializeQuaternionF64(builder, T_utm_child.orientation_.cast<double>());
  return file_handling::fbs::CreateUtmPose(builder, utmPositionOffset.value(), orientationOffset);
}

tl::expected<spatial_atlas::sensors::GnssPoseUtm, FileErrorDescriptor> deserializeUtmPose(
    const file_handling::fbs::UtmPose& serializedUtmPose, const std::string& parentFrameId, const std::string& childFrameId) {
  if (serializedUtmPose.utm_position() == nullptr || serializedUtmPose.orientation() == nullptr) {
    return tl::unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kMalformedFileContent,
        .details_ = "Serialized UTM pose has null mandatory fields.",
    });
  }

  const auto utmPosition = deserializeUtmPosition(*serializedUtmPose.utm_position());
  if (!utmPosition.has_value()) {
    return tl::unexpected(utmPosition.error());
  }

  const auto orientation = deserializeQuaternionF64(*serializedUtmPose.orientation()).cast<spatial_atlas::sensors::FloatingPointType>();

  return spatial_atlas::sensors::GnssPoseUtm(spatial_atlas::sensors::TimePoint{}, parentFrameId, childFrameId, utmPosition.value(),
                                             orientation);
}

tl::expected<flatbuffers::Offset<file_handling::fbs::GeodeticFrameMetadata>, FileErrorDescriptor> serializeGeodeticFrameMetadata(
    flatbuffers::FlatBufferBuilder& builder, const spatial_atlas::sensors::GeodeticFrameMetadata& geodeticFrameMetadata) {
  const auto stampOffset = serializeTimePoint(builder, geodeticFrameMetadata.stamp_);
  const auto llaPositionOffset = serializeGnssLlaPosition(builder, geodeticFrameMetadata.T_lla_enu_);
  if (!llaPositionOffset.has_value()) {
    return tl::unexpected(llaPositionOffset.error());
  }

  const auto crsOffset = builder.CreateString(geodeticFrameMetadata.crs_);
  const auto datumOffset = builder.CreateString(geodeticFrameMetadata.datum_);
  const auto verticalDatumOffset = builder.CreateString(geodeticFrameMetadata.verticalDatum_);

  file_handling::fbs::GeodeticFrameMetadataBuilder geodeticFrameMetadataBuilder(builder);
  geodeticFrameMetadataBuilder.add_stamp(stampOffset);
  geodeticFrameMetadataBuilder.add_t_lla_enu(llaPositionOffset.value());
  geodeticFrameMetadataBuilder.add_crs(crsOffset);
  geodeticFrameMetadataBuilder.add_datum(datumOffset);
  geodeticFrameMetadataBuilder.add_vertical_datum(verticalDatumOffset);
  return geodeticFrameMetadataBuilder.Finish();
}

tl::expected<spatial_atlas::sensors::GeodeticFrameMetadata, FileErrorDescriptor> deserializeGeodeticFrameMetadata(
    const file_handling::fbs::GeodeticFrameMetadata& serializedGeodeticFrameMetadata) {
  if (serializedGeodeticFrameMetadata.stamp() == nullptr || serializedGeodeticFrameMetadata.t_lla_enu() == nullptr ||
      serializedGeodeticFrameMetadata.crs() == nullptr || serializedGeodeticFrameMetadata.datum() == nullptr ||
      serializedGeodeticFrameMetadata.vertical_datum() == nullptr) {
    return tl::unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kMalformedFileContent,
        .details_ = "Serialized geodetic frame metadata has null mandatory fields.",
    });
  }

  const auto llaPosition = deserializeGnssLlaPosition(*serializedGeodeticFrameMetadata.t_lla_enu());
  if (!llaPosition.has_value()) {
    return tl::unexpected(llaPosition.error());
  }

  return spatial_atlas::sensors::GeodeticFrameMetadata{
      .stamp_ = deserializeTimePoint(*serializedGeodeticFrameMetadata.stamp()),
      .T_lla_enu_ = llaPosition.value(),
      .crs_ = serializedGeodeticFrameMetadata.crs()->str(),
      .datum_ = serializedGeodeticFrameMetadata.datum()->str(),
      .verticalDatum_ = serializedGeodeticFrameMetadata.vertical_datum()->str(),
  };
}

}  // namespace file_handling_flatbuffers
