#include "file_handling/file_path_validation.hpp"

#include <unistd.h>
#include <filesystem>

#include <logging/EventSink.hpp>

namespace file_handling {

using spatial_atlas::logging::EventSeverity;
using spatial_atlas::logging::log;

bool isDirectoryWritable(const std::filesystem::path& directoryPath) {
  return ::access(directoryPath.c_str(), W_OK) == 0;
}

tl::expected<void, FileErrorDescriptor> validateFilePathForLoad(const std::string& filePath) {
  // Validate that the file path is not empty
  if (filePath.empty()) {
    log(EventSeverity::kWarning, "File path is empty");
    return tl::make_unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kInvalidRequest,
        .details_ = "Request is invalid: file_path is empty.",
    });
  }

  // Validate that the file exists
  const std::filesystem::path path(filePath);
  if (!std::filesystem::exists(path)) {
    log(EventSeverity::kWarning, "Input file does not exist");
    return tl::make_unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kFileNotFound,
        .details_ = "Input file does not exist: '" + filePath + "'.",
    });
  }

  // Validate that the file has an extension
  if (!path.has_extension() || path.extension().empty()) {
    log(EventSeverity::kWarning, "File path does not have an extension");
    return tl::make_unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kMissingExtension,
        .details_ = "File path does not have an extension: '" + filePath + "'.",
    });
  }

  // Validate that the path is a regular file (i.e., not a directory, symlink, etc.)
  if (!std::filesystem::is_regular_file(path)) {
    log(EventSeverity::kWarning, "Input path is not a regular file");
    return tl::make_unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kPathIsNotAFile,
        .details_ = "Input path is not a regular file: '" + filePath + "'.",
    });
  }

  return {};
}

tl::expected<void, FileErrorDescriptor> validateFilePathForSave(const std::string& filePath) {
  // Validate that the file path is not empty
  if (filePath.empty()) {
    log(EventSeverity::kWarning, "File path is empty");
    return tl::make_unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kInvalidRequest,
        .details_ = "Request is invalid: file_path is empty.",
    });
  }

  // Validate that the parent directory exists and is writable
  const std::filesystem::path outputPath(filePath);
  const std::filesystem::path parentPath{outputPath.parent_path()};
  if (parentPath.empty()) {
    log(EventSeverity::kWarning, "Output path must include a parent directory");
    return tl::make_unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kInvalidRequest,
        .details_ = "Output path must include a parent directory: '" + filePath + "'.",
    });
  }

  if (!std::filesystem::exists(parentPath)) {
    log(EventSeverity::kWarning, "Parent directory does not exist");
    return tl::make_unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kInvalidRequest,
        .details_ = "Parent directory does not exist: '" + parentPath.string() + "'.",
    });
  }

  if (!std::filesystem::is_directory(parentPath)) {
    log(EventSeverity::kWarning, "Parent path is not a directory");
    return tl::make_unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kInvalidRequest,
        .details_ = "Parent path is not a directory: '" + parentPath.string() + "'.",
    });
  }

  // Validate that the directory is writable
  if (!isDirectoryWritable(parentPath)) {
    log(EventSeverity::kWarning, "Output directory is not writable");
    return tl::make_unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kPermissionDenied,
        .details_ = "Output directory is not writable: '" + parentPath.string() + "'.",
    });
  }

  // Validate that the file has an extension
  if (!outputPath.has_extension() || outputPath.extension().empty()) {
    log(EventSeverity::kWarning, "File path does not have an extension");
    return tl::make_unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kMissingExtension,
        .details_ = "File path does not have an extension: '" + filePath + "'.",
    });
  }

  // Validate that if the file already exists, it is a regular file (i.e., not a directory, symlink, etc.)
  if (std::filesystem::exists(outputPath) && !std::filesystem::is_regular_file(outputPath)) {
    log(EventSeverity::kWarning, "Output path exists and is not a regular file");
    return tl::make_unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kPathIsNotAFile,
        .details_ = "Output path is not a regular file: '" + filePath + "'.",
    });
  }

  return {};
}

}  // namespace file_handling
