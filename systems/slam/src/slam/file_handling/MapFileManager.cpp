#include "slam/file_handling/MapFileManager.hpp"

#include <filesystem>

#include <boost/algorithm/string/predicate.hpp>

#include <logging/EventSink.hpp>

#include <file_handling/file_path_validation.hpp>
#include <file_handling_flatbuffers/file_io.hpp>

#include "slam/file_handling/ply.hpp"
#include "slam/file_handling/serialization_map.hpp"

namespace spatial_atlas::slam {

tl::expected<MapFileManager::FileType, ::file_handling::FileErrorDescriptor> MapFileManager::findFileTypeFromExtension(
    const std::string& filePath) const {
  // Extra the file extension
  const std::filesystem::path path(filePath);
  const std::string extension{path.extension().string()};

  // Compare against supported extensions (case-insensitive)
  for (const auto& [fileType, supportedExtension] : kFileTypeToExtension) {
    if (boost::iequals(extension, supportedExtension)) {
      return fileType;
    }
  }

  return tl::make_unexpected(::file_handling::FileErrorDescriptor{
      .code_ = ::file_handling::FileErrorDescriptor::Code::kUnsupportedExtension,
      .details_ = "Unsupported file extension: '" + extension + "'.",
  });
}

tl::expected<void, ::file_handling::FileErrorDescriptor> MapFileManager::loadMapFromFile(const std::string& filePath, Map& map) const {
  // Validate path
  const auto validPath = ::file_handling::validateFilePathForLoad(filePath);
  if (!validPath.has_value()) {
    logging::log(logging::EventSeverity::kWarning, "Invalid file path for loading map");
    return tl::make_unexpected(validPath.error());
  }

  // Find file type based on extension
  const auto fileType = findFileTypeFromExtension(filePath);
  if (!fileType.has_value()) {
    logging::log(logging::EventSeverity::kWarning, "Failed to determine map file type");
    return tl::make_unexpected(fileType.error());
  }

  // Clear the map before loading new content into it.
  map.clear();

  // Delegate to appropriate load method based on file type
  switch (fileType.value()) {
    case FileType::kTempMap:
      return loadMapFromFileTempFlatbuffer(filePath, map);
    case FileType::kPly:
      return loadMapFromFilePly(filePath, map);
  }

  return tl::make_unexpected(::file_handling::FileErrorDescriptor{
      .code_ = ::file_handling::FileErrorDescriptor::Code::kUnsupportedExtension,
      .details_ = "Unsupported map file type.",
  });
}

tl::expected<void, ::file_handling::FileErrorDescriptor> MapFileManager::saveMapToFile(const std::string& filePath, const Map& map) const {
  // Validate path
  const auto validPath = ::file_handling::validateFilePathForSave(filePath);
  if (!validPath.has_value()) {
    logging::log(logging::EventSeverity::kWarning, "Invalid file path for saving map");
    return tl::make_unexpected(validPath.error());
  }

  // Find file type based on extension
  const auto fileType = findFileTypeFromExtension(filePath);
  if (!fileType.has_value()) {
    logging::log(logging::EventSeverity::kWarning, "Failed to determine map file type");
    return tl::make_unexpected(fileType.error());
  }

  // Delegate to appropriate save method based on file type
  switch (fileType.value()) {
    case FileType::kTempMap:
      return saveMapToFileTempFlatBuffer(filePath, map);
    case FileType::kPly:
      return saveMapToFilePly(filePath, map);
  }

  return tl::make_unexpected(::file_handling::FileErrorDescriptor{
      .code_ = ::file_handling::FileErrorDescriptor::Code::kUnsupportedExtension,
      .details_ = "Unsupported map file type.",
  });
}

tl::expected<void, ::file_handling::FileErrorDescriptor> MapFileManager::loadMapFromFileTempFlatbuffer(const std::string& filePath,
                                                                                                       Map& map) const {
  const auto maybeBytes = file_handling_flatbuffers::readBytesFromFile(filePath);
  if (!maybeBytes.has_value()) {
    logging::log(logging::EventSeverity::kWarning, "Failed to read bytes from Flat Buffers file");
    return tl::make_unexpected(maybeBytes.error());
  }

  const auto& bytes = maybeBytes.value();
  if (bytes.empty()) {
    logging::log(logging::EventSeverity::kWarning, "Provided Flat Buffers file is empty");
    return tl::make_unexpected(::file_handling::FileErrorDescriptor{
        .code_ = ::file_handling::FileErrorDescriptor::Code::kMalformedFileContent,
        .details_ = "Input file is empty.",
    });
  }

  const auto* serializedMap = flatbuffers::GetRoot<::file_handling::fbs::TempMap>(bytes.data());
  return deserializeMap(*serializedMap, map);
}

tl::expected<void, ::file_handling::FileErrorDescriptor> MapFileManager::saveMapToFileTempFlatBuffer(const std::string& filePath,
                                                                                                     const Map& map) const {
  flatbuffers::FlatBufferBuilder builder;
  const auto serializedMap = serializeMap(builder, map);
  if (!serializedMap.has_value()) {
    logging::log(logging::EventSeverity::kWarning, "Failed to serialize map to Flat Buffers format");
    return tl::make_unexpected(serializedMap.error());
  }

  builder.Finish(serializedMap.value(), ::file_handling::fbs::TempMapIdentifier());
  return file_handling_flatbuffers::writeBytesToFile(filePath, builder.GetBufferPointer(), builder.GetSize());
}

tl::expected<void, ::file_handling::FileErrorDescriptor> MapFileManager::loadMapFromFilePly(const std::string& filePath, Map& map) const {
  // Geodetic frame metadata and T_enu_map are not stored in PLY files, so we reset them to nullopt after loading.
  map.geodeticAnchorMutable() = std::nullopt;

  // Loading points into map storage
  logging::log(logging::EventSeverity::kDebug,
               "Loading map from PLY file: '" + filePath + "'. This may take some time depending on the number of points...");
  auto loadedMap = file_handling::loadVoxelHashMapFromPly(filePath, map.voxels().parameters_);
  if (!loadedMap.has_value()) {
    return tl::make_unexpected(loadedMap.error());
  }
  map.voxelsMutable() = std::move(loadedMap.value());

  // Estimating surface normals for the loaded points
  logging::log(logging::EventSeverity::kDebug,
               "Estimating normals for loaded map from PLY. This may take some time depending on the number of points...");
  if (!map.estimateSurfaceNormalsInPlace(Vector{0.0F, 0.0F, 0.0F})) {
    logging::log(logging::EventSeverity::kWarning, "Failed to estimate surface normals for loaded PLY map");
    return tl::make_unexpected(::file_handling::FileErrorDescriptor{
        .code_ = ::file_handling::FileErrorDescriptor::Code::kInternalError,
        .details_ = "Failed to estimate map surface normals after loading PLY.",
    });
  }
  return {};
}

tl::expected<void, ::file_handling::FileErrorDescriptor> MapFileManager::saveMapToFilePly(const std::string& filePath,
                                                                                          const Map& map) const {
  return file_handling::saveVoxelHashMapToPly(map.voxels(), filePath);
}

}  // namespace spatial_atlas::slam
