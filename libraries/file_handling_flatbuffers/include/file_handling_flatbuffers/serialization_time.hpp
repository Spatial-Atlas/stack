#pragma once

#include <flatbuffers/flatbuffers.h>

#include <file_handling_flatbuffers/Time_generated.h>
#include <file_handling_flatbuffers/typedefs.hpp>

namespace file_handling_flatbuffers {

flatbuffers::Offset<file_handling::fbs::TimePoint> serializeTimePoint(flatbuffers::FlatBufferBuilder& builder, TimePoint timePoint);

TimePoint deserializeTimePoint(const file_handling::fbs::TimePoint& serializedTimePoint);

}  // namespace file_handling_flatbuffers
