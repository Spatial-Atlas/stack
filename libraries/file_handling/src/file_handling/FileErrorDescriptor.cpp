#include "file_handling/FileErrorDescriptor.hpp"

namespace file_handling {

std::string convertToString(const FileErrorDescriptor::Code code) {
  switch (code) {
    case FileErrorDescriptor::Code::kOk:
      return "OK";
    case FileErrorDescriptor::Code::kInvalidRequest:
      return "Invalid request";
    case FileErrorDescriptor::Code::kFileNotFound:
      return "File not found";
    case FileErrorDescriptor::Code::kPermissionDenied:
      return "Permission denied";
    case FileErrorDescriptor::Code::kPathIsNotAFile:
      return "Path is not a file";
    case FileErrorDescriptor::Code::kMissingExtension:
      return "Missing extension";
    case FileErrorDescriptor::Code::kUnsupportedExtension:
      return "Unsupported extension";
    case FileErrorDescriptor::Code::kFileReadError:
      return "File read error";
    case FileErrorDescriptor::Code::kMalformedFileContent:
      return "Malformed file content";
    case FileErrorDescriptor::Code::kInternalError:
      return "Internal error";
  }
  return "Unknown error";
}

}  // namespace file_handling
