#pragma once

#include <tl/expected.hpp>

#include <PointMatcher.h>

#include <flatbuffers/flatbuffers.h>

#include <file_handling/FileErrorDescriptor.hpp>

#include <file_handling_flatbuffers/DataPoints_generated.h>
#include <file_handling_flatbuffers/serialization_linear_algebra.hpp>
#include <file_handling_flatbuffers/typedefs.hpp>

namespace file_handling_flatbuffers {

using DataPoints = PointMatcher<float>::DataPoints;
using IndexMatrix = PointMatcher<float>::IndexMatrix;

tl::expected<flatbuffers::Offset<file_handling::fbs::DataPoints>, FileErrorDescriptor> serializeDataPoints(
    flatbuffers::FlatBufferBuilder& builder, const DataPoints& dataPoints);

tl::expected<DataPoints, FileErrorDescriptor> deserializeDataPoints(const file_handling::fbs::DataPoints& serializedDataPoints);

}  // namespace file_handling_flatbuffers
