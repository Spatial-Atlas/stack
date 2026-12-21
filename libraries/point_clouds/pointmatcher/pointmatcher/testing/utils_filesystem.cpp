
#include "utils_filesystem.h"

#include <iostream>
#include <filesystem>

bool createDirectory(const std::string& directoryPath) {
  // If the folder doesn't exist, create it.
  try {
    return std::filesystem::create_directories(directoryPath);
  } catch (const std::filesystem::filesystem_error& exception) {
    std::cout << "Caught an exception trying to create directory: " << exception.what();
  }
  std::cout << "Directory '" << directoryPath.c_str() << "' doesn't exist and could not be created";

  return false;
}

bool checkFileExists(const std::string& filePathStr) {
  const std::filesystem::path filePath(filePathStr);
  return std::filesystem::exists(filePath);
}

bool checkDirectoryExists(const std::string& directoryPathStr) {
  const std::filesystem::path directoryPath(directoryPathStr);
  return std::filesystem::is_directory(directoryPath);
}

bool removeDirectory(const std::string& directoryPath) {
  try {
    return std::filesystem::remove_all(directoryPath);
  } catch (const std::filesystem::filesystem_error& exception) {
    std::cout << "Caught an exception trying to remove directory: " << exception.what();
  }
  std::cout << "Directory '" << directoryPath.c_str() << "' doesn't exist and could not be removed";

  return false;
}