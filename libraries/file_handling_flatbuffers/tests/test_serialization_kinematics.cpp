#include <gtest/gtest.h>

#include <flatbuffers/flatbuffers.h>

#include "file_handling_flatbuffers/serialization_kinematics.hpp"

namespace file_handling_flatbuffers {

TEST(SerializationKinematicsTest, TransformSe3F32RoundTripPreservesData) {
  const TransformSe3F32 original("utm", "map", Vector3F32(123.4F, -56.7F, 8.9F), QuaternionF32(0.98F, 0.1F, -0.02F, 0.15F).normalized());

  flatbuffers::FlatBufferBuilder builder;
  const auto serialized = serializeTransformSe3F32(builder, original);
  ASSERT_TRUE(serialized.has_value()) << serialized.error().details_;
  builder.Finish(serialized.value());

  const auto* root = flatbuffers::GetRoot<file_handling::fbs::TransformSe3F32>(builder.GetBufferPointer());
  const auto deserialized = deserializeTransformSe3F32(*root);
  ASSERT_TRUE(deserialized.has_value()) << deserialized.error().details_;

  EXPECT_EQ(deserialized->parentFrameId_, original.parentFrameId_);
  EXPECT_EQ(deserialized->childFrameId_, original.childFrameId_);
  EXPECT_TRUE(deserialized->translation_.isApprox(original.translation_));
  EXPECT_TRUE(deserialized->rotation_.coeffs().isApprox(original.rotation_.coeffs()));
}

}  // namespace file_handling_flatbuffers
