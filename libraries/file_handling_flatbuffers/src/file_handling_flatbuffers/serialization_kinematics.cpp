#include "file_handling_flatbuffers/serialization_kinematics.hpp"

namespace file_handling_flatbuffers {

tl::expected<flatbuffers::Offset<file_handling::fbs::TransformSe3F32>, FileErrorDescriptor> serializeTransformSe3F32(
    flatbuffers::FlatBufferBuilder& builder, const TransformSe3F32& transform) {
  const auto translationOffset = serializeVector3F32(builder, transform.translation_);
  const auto rotationOffset = serializeQuaternionF32(builder, transform.rotation_);

  return file_handling::fbs::CreateTransformSe3F32Direct(builder, transform.parentFrameId_.c_str(), transform.childFrameId_.c_str(),
                                                         translationOffset, rotationOffset);
}

tl::expected<TransformSe3F32, FileErrorDescriptor> deserializeTransformSe3F32(
    const file_handling::fbs::TransformSe3F32& serializedTransform) {
  if (serializedTransform.parent_frame_id() == nullptr || serializedTransform.child_frame_id() == nullptr ||
      serializedTransform.translation() == nullptr || serializedTransform.rotation() == nullptr) {
    return tl::unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kMalformedFileContent,
        .details_ = "Serialized transform has null mandatory fields.",
    });
  }

  const auto translation = deserializeVector3F32(*serializedTransform.translation());
  const auto rotation = deserializeQuaternionF32(*serializedTransform.rotation());

  return TransformSe3F32(serializedTransform.parent_frame_id()->str(), serializedTransform.child_frame_id()->str(), translation, rotation);
}

}  // namespace file_handling_flatbuffers
