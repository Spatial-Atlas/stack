#pragma once

#include <filesystem>
#include <string>

#include <tl/expected.hpp>

#include "file_handling/FileErrorDescriptor.hpp"

namespace file_handling {

tl::expected<void, FileErrorDescriptor> validateFilePathForLoad(const std::string& filePath);

tl::expected<void, FileErrorDescriptor> validateFilePathForSave(const std::string& filePath);

// Returns true when the current process can create files in the given existing directory.
bool isDirectoryWritable(const std::filesystem::path& directoryPath);

}  // namespace file_handling
