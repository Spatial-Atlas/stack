#include "file_handling_flatbuffers/file_io.hpp"

#include <fstream>
#include <iterator>

namespace file_handling_flatbuffers {

tl::expected<void, FileErrorDescriptor> writeBytesToFile(const std::string& filePath, const std::uint8_t* data, const std::size_t size) {
  std::ofstream outputFile(filePath, std::ios::binary | std::ios::trunc);
  if (!outputFile.is_open()) {
    return tl::make_unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kFileReadError,
        .details_ = "Failed to open output file: '" + filePath + "'.",
    });
  }

  outputFile.write(reinterpret_cast<const char*>(data), static_cast<std::streamsize>(size));
  if (!outputFile.good()) {
    return tl::make_unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kFileReadError,
        .details_ = "Failed while writing file: '" + filePath + "'.",
    });
  }

  return {};
}

tl::expected<std::vector<std::uint8_t>, FileErrorDescriptor> readBytesFromFile(const std::string& filePath) {
  std::ifstream inputFile(filePath, std::ios::binary);
  if (!inputFile.is_open()) {
    return tl::make_unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kFileNotFound,
        .details_ = "Failed to open input file: '" + filePath + "'.",
    });
  }

  std::vector<std::uint8_t> fileBytes((std::istreambuf_iterator<char>(inputFile)), std::istreambuf_iterator<char>());
  if (!inputFile.good() && !inputFile.eof()) {
    return tl::make_unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kFileReadError,
        .details_ = "Failed while reading input file: '" + filePath + "'.",
    });
  }

  return fileBytes;
}

}  // namespace file_handling_flatbuffers
