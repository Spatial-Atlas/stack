#include <gtest/gtest.h>

#include <chrono>

#include <flatbuffers/flatbuffers.h>

#include "file_handling_flatbuffers/serialization_time.hpp"

namespace file_handling_flatbuffers {

TEST(SerializationTimeTest, RoundTripPreservesTimePoint) {
  const spatial_atlas::logging::TimePoint original(std::chrono::nanoseconds(1725000000456789012LL));

  flatbuffers::FlatBufferBuilder builder;
  const auto serializedOffset = serializeTimePoint(builder, original);
  builder.Finish(serializedOffset);

  const auto* root = flatbuffers::GetRoot<file_handling::fbs::TimePoint>(builder.GetBufferPointer());
  const auto deserialized = deserializeTimePoint(*root);

  EXPECT_EQ(deserialized.time_since_epoch().count(), original.time_since_epoch().count());
}

}  // namespace file_handling_flatbuffers
