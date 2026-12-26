#pragma once

#include <tl/expected.hpp>

#include <flatbuffers/flatbuffers.h>

#include <file_handling/FileErrorDescriptor.hpp>

#include <file_handling_flatbuffers/TempMap_generated.h>

#include "slam/data_structures/Map.hpp"

namespace spatial_atlas::slam {

tl::expected<flatbuffers::Offset<::file_handling::fbs::TempMap>, ::file_handling::FileErrorDescriptor> serializeMap(
    flatbuffers::FlatBufferBuilder& builder, const Map& map);

tl::expected<void, ::file_handling::FileErrorDescriptor> deserializeMap(const ::file_handling::fbs::TempMap& serializedMap, Map& map);

}  // namespace spatial_atlas::slam
