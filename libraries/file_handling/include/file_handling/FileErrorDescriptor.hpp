#pragma once

#include <cstdint>
#include <string>

namespace file_handling {

struct FileErrorDescriptor {
  enum class Code : uint8_t {
    kOk = 0U,
    kInvalidRequest = 1U,
    kFileNotFound = 2U,
    kPermissionDenied = 3U,
    kPathIsNotAFile = 4U,
    kMissingExtension = 5U,
    kUnsupportedExtension = 6U,
    kFileReadError = 7U,
    kMalformedFileContent = 8U,
    kInternalError = 9U,
  };

  Code code_{Code::kOk};
  std::string details_;
};

std::string convertToString(FileErrorDescriptor::Code code);

}  // namespace file_handling
