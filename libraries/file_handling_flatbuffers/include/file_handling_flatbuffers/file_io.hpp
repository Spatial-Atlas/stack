#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <flatbuffers/flatbuffers.h>
#include <tl/expected.hpp>

#include <file_handling_flatbuffers/typedefs.hpp>

namespace file_handling_flatbuffers {

tl::expected<void, FileErrorDescriptor> writeBytesToFile(const std::string& filePath, const std::uint8_t* data, std::size_t size);

tl::expected<std::vector<std::uint8_t>, FileErrorDescriptor> readBytesFromFile(const std::string& filePath);

template <typename DomainType, typename SerializeFn>
tl::expected<void, FileErrorDescriptor> saveFlatbufferToFile(const DomainType& object, const std::string& filePath,
                                                             const SerializeFn& serializeFn) {
  flatbuffers::FlatBufferBuilder builder;
  const auto serializedOffset = serializeFn(builder, object);
  if (!serializedOffset.has_value()) {
    return tl::make_unexpected(serializedOffset.error());
  }

  builder.Finish(serializedOffset.value());
  return writeBytesToFile(filePath, builder.GetBufferPointer(), builder.GetSize());
}

template <typename FlatbufferType, typename DomainType, typename DeserializeFn>
tl::expected<DomainType, FileErrorDescriptor> loadFlatbufferFromFile(const std::string& filePath, const DeserializeFn& deserializeFn) {
  const auto maybeBytes = readBytesFromFile(filePath);
  if (!maybeBytes.has_value()) {
    return tl::make_unexpected(maybeBytes.error());
  }

  const auto& bytes = maybeBytes.value();
  if (bytes.empty()) {
    return tl::make_unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kMalformedFileContent,
        .details_ = "Input file is empty.",
    });
  }

  const auto* root = flatbuffers::GetRoot<FlatbufferType>(bytes.data());
  return deserializeFn(*root);
}

}  // namespace file_handling_flatbuffers
