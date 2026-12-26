#include "slam/file_handling/serialization_map.hpp"

#include <logging/typedefs.hpp>

#include <file_handling_flatbuffers/serialization_geodetics.hpp>
#include <file_handling_flatbuffers/serialization_kinematics.hpp>
#include <file_handling_flatbuffers/serialization_point_clouds.hpp>
#include <file_handling_flatbuffers/serialization_time.hpp>

#include "slam/kinematics/CoordinateFramesManager.hpp"

namespace spatial_atlas::slam {

tl::expected<flatbuffers::Offset<::file_handling::fbs::TempMap>, ::file_handling::FileErrorDescriptor> serializeMap(
    flatbuffers::FlatBufferBuilder& builder, const Map& map) {
  const auto mapPointCloud = map.renderAllPoints();
  const TimePoint stamp{logging::Clock::now()};

  const auto stampOffset = file_handling_flatbuffers::serializeTimePoint(builder, stamp);

  flatbuffers::Offset<::file_handling::fbs::GeodeticAnchor> geodeticAnchorOffset;
  if (map.geodeticAnchor().has_value()) {
    if (!map.geodeticAnchor()->T_enu_map_.has_value()) {
      return tl::make_unexpected(::file_handling::FileErrorDescriptor{
          .code_ = ::file_handling::FileErrorDescriptor::Code::kMalformedFileContent,
          .details_ = "Geodetic anchor is present but T_enu_map is missing.",
      });
    }
    const auto serializedMetadata =
        file_handling_flatbuffers::serializeGeodeticFrameMetadata(builder, map.geodeticAnchor()->geodeticFrameMetadata_);
    if (!serializedMetadata.has_value()) {
      return tl::make_unexpected(serializedMetadata.error());
    }
    const auto serializedTransform = file_handling_flatbuffers::serializeTransformSe3F32(builder, map.geodeticAnchor()->T_enu_map_.value());
    if (!serializedTransform.has_value()) {
      return tl::make_unexpected(serializedTransform.error());
    }
    geodeticAnchorOffset = ::file_handling::fbs::CreateGeodeticAnchor(builder, serializedMetadata.value(), serializedTransform.value());
  }

  const auto pointCloudOffset = file_handling_flatbuffers::serializeDataPoints(builder, mapPointCloud.points_);
  if (!pointCloudOffset.has_value()) {
    return tl::make_unexpected(pointCloudOffset.error());
  }

  return ::file_handling::fbs::CreateTempMap(builder, stampOffset, geodeticAnchorOffset, pointCloudOffset.value());
}

tl::expected<void, ::file_handling::FileErrorDescriptor> deserializeMap(const ::file_handling::fbs::TempMap& serializedMap, Map& map) {
  if (serializedMap.stamp() == nullptr || serializedMap.point_cloud() == nullptr) {
    return tl::make_unexpected(::file_handling::FileErrorDescriptor{
        .code_ = ::file_handling::FileErrorDescriptor::Code::kMalformedFileContent,
        .details_ = "Serialized map has null mandatory fields.",
    });
  }

  const auto deserializedPointCloud = file_handling_flatbuffers::deserializeDataPoints(*serializedMap.point_cloud());
  if (!deserializedPointCloud.has_value()) {
    return tl::make_unexpected(deserializedPointCloud.error());
  }

  std::optional<GeodeticAnchor> geodeticAnchor{std::nullopt};
  if (serializedMap.geodetic_anchor() != nullptr) {
    if (serializedMap.geodetic_anchor()->geodetic_frame_metadata() == nullptr ||
        serializedMap.geodetic_anchor()->transform_enu_map() == nullptr) {
      return tl::make_unexpected(::file_handling::FileErrorDescriptor{
          .code_ = ::file_handling::FileErrorDescriptor::Code::kMalformedFileContent,
          .details_ = "Serialized geodetic anchor has null mandatory fields.",
      });
    }
    const auto deserializedMetadata =
        file_handling_flatbuffers::deserializeGeodeticFrameMetadata(*serializedMap.geodetic_anchor()->geodetic_frame_metadata());
    if (!deserializedMetadata.has_value()) {
      return tl::make_unexpected(deserializedMetadata.error());
    }
    const auto deserializedTransform =
        file_handling_flatbuffers::deserializeTransformSe3F32(*serializedMap.geodetic_anchor()->transform_enu_map());
    if (!deserializedTransform.has_value()) {
      return tl::make_unexpected(deserializedTransform.error());
    }
    geodeticAnchor = GeodeticAnchor{
        .geodeticFrameMetadata_ = std::move(deserializedMetadata.value()),
        .T_enu_map_ = std::move(deserializedTransform.value()),
    };
  }

  const auto stamp = file_handling_flatbuffers::deserializeTimePoint(*serializedMap.stamp());
  const auto mapFrameId = CoordinateFramesManager::instance().coordinateFrames().mapFrameId_;

  PointCloudStamped pointCloudInMapFrame{stamp, mapFrameId, std::move(deserializedPointCloud.value())};
  const TrajPoint identityTrajPoint{stamp, mapFrameId, mapFrameId, Vector3::Zero(), Quaternion::Identity()};

  map.clear();
  if (!map.addPoints(identityTrajPoint, pointCloudInMapFrame)) {
    return tl::make_unexpected(::file_handling::FileErrorDescriptor{
        .code_ = ::file_handling::FileErrorDescriptor::Code::kInternalError,
        .details_ = "Failed to insert deserialized points into map.",
    });
  }

  if (geodeticAnchor.has_value()) {
    map.setGeodeticAnchor(std::move(geodeticAnchor.value()));
  }
  return {};
}

}  // namespace spatial_atlas::slam
