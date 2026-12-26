#pragma once

#include <optional>
#include <string>
#include <unordered_map>

#include <tl/expected.hpp>

#include <file_handling/FileErrorDescriptor.hpp>

#include "slam/data_structures/Map.hpp"
#include "slam/data_structures/typedefs.hpp"

namespace spatial_atlas::slam {

class MapFileManager {
 public:
  enum class FileType {
    kTempMap,  // NOLINT
    kPly
  };

  tl::expected<void, ::file_handling::FileErrorDescriptor> loadMapFromFile(const std::string& filePath, Map& map) const;

  tl::expected<void, ::file_handling::FileErrorDescriptor> saveMapToFile(const std::string& filePath, const Map& map) const;

 private:
  tl::expected<FileType, ::file_handling::FileErrorDescriptor> findFileTypeFromExtension(const std::string& filePath) const;

  tl::expected<void, ::file_handling::FileErrorDescriptor> loadMapFromFileTempFlatbuffer(const std::string& filePath, Map& map) const;

  tl::expected<void, ::file_handling::FileErrorDescriptor> saveMapToFileTempFlatBuffer(const std::string& filePath, const Map& map) const;

  tl::expected<void, ::file_handling::FileErrorDescriptor> loadMapFromFilePly(const std::string& filePath, Map& map) const;

  tl::expected<void, ::file_handling::FileErrorDescriptor> saveMapToFilePly(const std::string& filePath, const Map& map) const;

  inline static const std::unordered_map<FileType, std::string> kFileTypeToExtension{
      {FileType::kTempMap, ".tmap"},
      {FileType::kPly, ".ply"},
  };
};

}  // namespace spatial_atlas::slam
