#pragma once

#include <flatbuffers/flatbuffers.h>
#include <tl/expected.hpp>

#include <kinematics_cpp/TransformSe3.hpp>

#include <file_handling/FileErrorDescriptor.hpp>

#include <file_handling_flatbuffers/Kinematics_generated.h>
#include <file_handling_flatbuffers/serialization_linear_algebra.hpp>
#include <file_handling_flatbuffers/typedefs.hpp>

namespace file_handling_flatbuffers {

using TransformSe3F32 = spatial_atlas::kinematics::TransformSe3T<float>;

tl::expected<flatbuffers::Offset<file_handling::fbs::TransformSe3F32>, FileErrorDescriptor> serializeTransformSe3F32(
    flatbuffers::FlatBufferBuilder& builder, const TransformSe3F32& transform);

tl::expected<TransformSe3F32, FileErrorDescriptor> deserializeTransformSe3F32(
    const file_handling::fbs::TransformSe3F32& serializedTransform);

}  // namespace file_handling_flatbuffers
