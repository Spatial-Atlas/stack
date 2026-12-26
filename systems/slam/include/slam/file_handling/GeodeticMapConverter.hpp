#pragma once

#include <cstddef>
#include <filesystem>
#include <iosfwd>
#include <optional>
#include <string>

#include <tl/expected.hpp>

#include <file_handling/FileErrorDescriptor.hpp>

#include "slam/data_structures/typedefs.hpp"
#include "slam/file_handling/MapFileManager.hpp"

namespace spatial_atlas::slam::file_handling {

class GeodeticMapConverter {
 public:
  struct ConversionOptions {
    std::filesystem::path inputPath_;
    std::filesystem::path outputPath_;
    FloatingPointType mapResolutionMeters_{0.1F};
    FloatingPointType mapSideLengthMeters_{500.0F};
    std::optional<std::filesystem::path> offsetFilePath_{std::nullopt};
    std::optional<Vector3> t_enu_map_{std::nullopt};
    std::optional<std::string> utmZone_{std::nullopt};
    bool computeOffset_{false};
    bool applyOffsetToPointCloud_{false};
  };

  struct ConversionResult {
    size_t inputPointCount_{0U};
    size_t outputPointCount_{0U};
    FloatingPointType mapResolutionMeters_{0.0F};
    FloatingPointType mapSideLengthMeters_{0.0F};
    bool appliedPointCloudOffset_{false};
    std::optional<std::string> utmZone_{std::nullopt};
    std::optional<Vector3> pointCloudOffset_{std::nullopt};
    std::optional<Vector3> t_enu_map_{std::nullopt};
    std::optional<Vector3> t_utm_enu_{std::nullopt};
    std::optional<GnssLlaPosition> t_lla_enu_{std::nullopt};
  };

  tl::expected<ConversionResult, ::file_handling::FileErrorDescriptor> convertMapFile(const ConversionOptions& request) const;

  tl::expected<Vector3, ::file_handling::FileErrorDescriptor> loadOffsetFromFile(const std::filesystem::path& offsetFilePath) const;

  std::optional<GnssUtmPosition> buildUtmAnchorFromOffset(const Vector3& t_utm_enu, const std::string& utmZoneSpecification) const;

 private:
  template <typename PointCloudType>
  std::optional<Vector3> findClosestPointToCentroid(const PointCloudType& pointCloud) const;

  template <typename PointCloudType>
  void translatePointCloudInPlace(PointCloudType& pointCloud, const Vector3& translation) const;

  tl::expected<void, ::file_handling::FileErrorDescriptor> rebuildMapFromPointCloud(Map& map, const DataPoints& pointCloud) const;
};

std::ostream& operator<<(std::ostream& os, const GeodeticMapConverter::ConversionResult& result);

}  // namespace spatial_atlas::slam::file_handling
