#pragma once

#include <flatbuffers/flatbuffers.h>
#include <tl/expected.hpp>

#include <sensors/GeodeticFrameMetadata.hpp>
#include <sensors/GnssPoseUtm.hpp>

#include <file_handling/FileErrorDescriptor.hpp>

#include <file_handling_flatbuffers/Geodetics_generated.h>
#include <file_handling_flatbuffers/serialization_linear_algebra.hpp>
#include <file_handling_flatbuffers/typedefs.hpp>

namespace file_handling_flatbuffers {

tl::expected<flatbuffers::Offset<file_handling::fbs::GnssLlaPosition>, FileErrorDescriptor> serializeGnssLlaPosition(
    flatbuffers::FlatBufferBuilder& builder, const spatial_atlas::sensors::GnssLlaPosition& llaPosition);

tl::expected<spatial_atlas::sensors::GnssLlaPosition, FileErrorDescriptor> deserializeGnssLlaPosition(
    const file_handling::fbs::GnssLlaPosition& serializedLlaPosition);

tl::expected<flatbuffers::Offset<file_handling::fbs::UtmPosition>, FileErrorDescriptor> serializeUtmPosition(
    flatbuffers::FlatBufferBuilder& builder, const spatial_atlas::sensors::GnssUtmPosition& utmPosition);

tl::expected<spatial_atlas::sensors::GnssUtmPosition, FileErrorDescriptor> deserializeUtmPosition(
    const file_handling::fbs::UtmPosition& serializedUtmPosition);

tl::expected<flatbuffers::Offset<file_handling::fbs::UtmPose>, FileErrorDescriptor> serializeUtmPose(
    flatbuffers::FlatBufferBuilder& builder, const spatial_atlas::sensors::GnssPoseUtm& T_utm_child);

tl::expected<spatial_atlas::sensors::GnssPoseUtm, FileErrorDescriptor> deserializeUtmPose(
    const file_handling::fbs::UtmPose& serializedUtmPose, const std::string& parentFrameId, const std::string& childFrameId);

tl::expected<flatbuffers::Offset<file_handling::fbs::GeodeticFrameMetadata>, FileErrorDescriptor> serializeGeodeticFrameMetadata(
    flatbuffers::FlatBufferBuilder& builder, const spatial_atlas::sensors::GeodeticFrameMetadata& geodeticFrameMetadata);

tl::expected<spatial_atlas::sensors::GeodeticFrameMetadata, FileErrorDescriptor> deserializeGeodeticFrameMetadata(
    const file_handling::fbs::GeodeticFrameMetadata& serializedGeodeticFrameMetadata);

}  // namespace file_handling_flatbuffers
