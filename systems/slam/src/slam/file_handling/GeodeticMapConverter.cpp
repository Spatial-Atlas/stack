#include "slam/file_handling/GeodeticMapConverter.hpp"

#include <fstream>
#include <limits>
#include <ostream>
#include <sstream>
#include <type_traits>

#include <boost/algorithm/string/predicate.hpp>

#include <file_handling/file_path_validation.hpp>

#include "slam/data_structures/AxisAlignedBoundingBox.hpp"
#include "slam/data_structures/GeodeticAnchor.hpp"
#include "slam/data_structures/Map.hpp"
#include "slam/file_handling/ply.hpp"
#include "slam/gnss/gnss_utilities.hpp"

namespace spatial_atlas::slam::file_handling {

std::ostream& operator<<(std::ostream& os, const GeodeticMapConverter::ConversionResult& result) {
  os << "{"                                                     // NOLINT
     << "\n Input point count = " << result.inputPointCount_    // NOLINT
     << "\n Output point count = " << result.outputPointCount_  // NOLINT
     << "\n Map resolution (m) = " << result.mapResolutionMeters_ << "\n Map side length (m) = " << result.mapSideLengthMeters_
     << "\n Applied point-cloud offset? " << (result.appliedPointCloudOffset_ ? "Yes" : "No");
  if (result.pointCloudOffset_.has_value()) {
    os << "\n Point-cloud offset (m) = [" << result.pointCloudOffset_->x() << ", " << result.pointCloudOffset_->y() << ", "
       << result.pointCloudOffset_->z() << "]";
  }
  if (result.t_enu_map_.has_value()) {
    os << "\n t_enu_map (m) = [" << result.t_enu_map_->x() << ", " << result.t_enu_map_->y() << ", " << result.t_enu_map_->z() << "]";
  }
  if (result.t_utm_enu_.has_value()) {
    os << "\n t_utm_enu = [" << result.t_utm_enu_->x() << ", " << result.t_utm_enu_->y() << ", " << result.t_utm_enu_->z() << "]";
  }
  if (result.utmZone_.has_value()) {
    os << "\n UTM zone = " << result.utmZone_.value();
  }
  if (result.t_lla_enu_.has_value()) {
    os << "\n t_lla_enu = [" << result.t_lla_enu_->latitudeDeg_ << ", " << result.t_lla_enu_->longitudeDeg_ << ", "
       << result.t_lla_enu_->altitudeMeters_ << "]";
  }
  os << "\n}";
  return os;
}

template <typename PointCloudType>
std::optional<Vector3> GeodeticMapConverter::findClosestPointToCentroid(const PointCloudType& pointCloud) const {
  if (pointCloud.getNbPoints() == 0U || pointCloud.features.rows() < 3) {
    return std::nullopt;
  }

  using ScalarT = typename std::remove_reference_t<decltype(pointCloud.features)>::Scalar;
  using Matrix3NT = Eigen::Matrix<ScalarT, 3, Eigen::Dynamic>;
  using VectorNT = Eigen::Matrix<ScalarT, 1, Eigen::Dynamic>;
  using Vector3T = Eigen::Matrix<ScalarT, 3, 1>;

  const Matrix3NT xyz{pointCloud.features.topRows(3)};
  const Vector3T centroid{xyz.rowwise().mean()};
  const Matrix3NT centered{xyz.colwise() - centroid};
  const VectorNT squaredDistance{centered.colwise().squaredNorm()};

  Eigen::Index closestPointIndex{0};
  squaredDistance.minCoeff(&closestPointIndex);
  const Vector3T closestPoint{xyz.col(closestPointIndex)};
  return Vector3{static_cast<FloatingPointType>(closestPoint.x()), static_cast<FloatingPointType>(closestPoint.y()),
                 static_cast<FloatingPointType>(closestPoint.z())};
}

template <typename PointCloudType>
void GeodeticMapConverter::translatePointCloudInPlace(PointCloudType& pointCloud, const Vector3& translation) const {
  using Scalar = typename std::remove_reference_t<decltype(pointCloud.features)>::Scalar;
  pointCloud.features.row(0).array() -= static_cast<Scalar>(translation.x());
  pointCloud.features.row(1).array() -= static_cast<Scalar>(translation.y());
  pointCloud.features.row(2).array() -= static_cast<Scalar>(translation.z());
}

tl::expected<GeodeticMapConverter::ConversionResult, ::file_handling::FileErrorDescriptor> GeodeticMapConverter::convertMapFile(
    const ConversionOptions& request) const {
  log(EventSeverity::kInfo, "GeodeticMapConverter conversion requested: input='" + request.inputPath_.string() + "', output='" +
                                request.outputPath_.string() + "'.");

  // Validate file paths
  const auto validatedInputPath = ::file_handling::validateFilePathForLoad(request.inputPath_.string());
  if (!validatedInputPath.has_value()) {
    return tl::make_unexpected(validatedInputPath.error());
  }
  const auto validatedOutputPath = ::file_handling::validateFilePathForSave(request.outputPath_.string());
  if (!validatedOutputPath.has_value()) {
    return tl::make_unexpected(validatedOutputPath.error());
  }

  const std::string inputExtension = request.inputPath_.extension().string();
  if (!boost::iequals(inputExtension, ".ply")) {
    return tl::make_unexpected(::file_handling::FileErrorDescriptor{
        .code_ = ::file_handling::FileErrorDescriptor::Code::kInvalidRequest,
        .details_ = "Only .ply input is supported by GeodeticMapConverter.",
    });
  }

  // Ensure valid options
  if (request.computeOffset_ && request.offsetFilePath_.has_value()) {
    return tl::make_unexpected(::file_handling::FileErrorDescriptor{
        .code_ = ::file_handling::FileErrorDescriptor::Code::kInvalidRequest,
        .details_ = "Please provide only one offset source: computeOffset or offsetFilePath.",
    });
  }

  // Create containers for the map
  Map map;
  voxel_hashing::VoxelHashMapCpu::Parameters voxelHashMapParameters;
  voxelHashMapParameters.voxelSize_ = request.mapResolutionMeters_;
  const voxel_hashing::SurfaceNormalEstimator::Parameters surfaceNormalParameters{};
  if (!map.configure(voxelHashMapParameters, surfaceNormalParameters)) {
    return tl::make_unexpected(::file_handling::FileErrorDescriptor{
        .code_ = ::file_handling::FileErrorDescriptor::Code::kInternalError,
        .details_ = "Failed to configure map for conversion.",
    });
  }

  ConversionResult result;
  result.mapResolutionMeters_ = request.mapResolutionMeters_;
  result.mapSideLengthMeters_ = request.mapSideLengthMeters_;
  result.utmZone_ = request.utmZone_;

  // Load data into a high resolution container with double precision
  DataPoints pointCloud;
  auto pointCloudDoubleResult = file_handling::loadDataPointsFromPly<double>(request.inputPath_.string());
  if (!pointCloudDoubleResult.has_value()) {
    return tl::make_unexpected(pointCloudDoubleResult.error());
  }
  auto pointCloudDouble = std::move(pointCloudDoubleResult.value());
  result.inputPointCount_ = pointCloudDouble.getNbPoints();
  log(EventSeverity::kInfo, "Loaded input map point cloud with " + std::to_string(result.inputPointCount_) + " points.");

  // Load or compute offset for UTM coordinates
  if (request.offsetFilePath_.has_value()) {
    auto loadedOffset = loadOffsetFromFile(request.offsetFilePath_.value());
    if (!loadedOffset.has_value()) {
      return tl::make_unexpected(loadedOffset.error());
    }
    result.t_utm_enu_ = loadedOffset.value();
  } else if (request.computeOffset_) {
    const auto computedOffset = findClosestPointToCentroid(pointCloudDouble);
    if (!computedOffset.has_value()) {
      return tl::make_unexpected(::file_handling::FileErrorDescriptor{
          .code_ = ::file_handling::FileErrorDescriptor::Code::kInternalError,
          .details_ = "Failed to compute offset from point-cloud centroid.",
      });
    }
    result.t_utm_enu_ = computedOffset.value();
  }

  // Validate if the UTM zone option is available
  if (request.utmZone_.has_value() && !result.t_utm_enu_.has_value()) {
    return tl::make_unexpected(::file_handling::FileErrorDescriptor{
        .code_ = ::file_handling::FileErrorDescriptor::Code::kInvalidRequest,
        .details_ =
            "UTM zone was provided but no primary offset is available. Provide --compute-offset or --offset-file when using --utm-zone.",
    });
  }

  // Apply offset to point cloud
  if (request.applyOffsetToPointCloud_ && result.t_utm_enu_.has_value()) {
    translatePointCloudInPlace(pointCloudDouble, result.t_utm_enu_.value());
    result.appliedPointCloudOffset_ = true;
    result.pointCloudOffset_ = result.t_utm_enu_.value();
    std::ostringstream stream;
    stream << "Applied computed/file offset to point cloud: offset=[" << result.t_utm_enu_->x() << ", " << result.t_utm_enu_->y() << ", "
           << result.t_utm_enu_->z() << "].";
    log(EventSeverity::kInfo, stream.str());
  } else if (result.t_utm_enu_.has_value()) {
    log(EventSeverity::kInfo, "Offset is available but not applied to point cloud coordinates.");
  }

  // Move point cloud into a single precision representation
  const std::size_t pointCount = pointCloudDouble.getNbPoints();
  pointCloud = DataPoints::createEmptyXyzNormals(pointCount);
  pointCloud.features.topRows(3) = pointCloudDouble.features.topRows(3).cast<FloatingPointType>();
  pointCloud.descriptors.topRows(3) = pointCloudDouble.descriptors.topRows(3).cast<FloatingPointType>();

  if (result.t_utm_enu_.has_value()) {
    std::ostringstream stream;
    stream << (request.offsetFilePath_.has_value() ? "Using offset from file: t_utm_enu=["
                                                   : "Computed offset from centroid-nearest point: t_utm_enu=[")
           << result.t_utm_enu_->x() << ", " << result.t_utm_enu_->y() << ", " << result.t_utm_enu_->z() << "].";
    log(EventSeverity::kInfo, stream.str());
  }

  // Add points to map
  auto rebuildResult = rebuildMapFromPointCloud(map, pointCloud);
  if (!rebuildResult.has_value()) {
    return tl::make_unexpected(rebuildResult.error());
  }

  // Estimate surface normals
  log(EventSeverity::kInfo, "Estimating surface normals for converted map. This may take some time depending on the number of points...");
  if (!map.estimateSurfaceNormalsInPlace(Vector{0.0F, 0.0F, 0.0F})) {
    return tl::make_unexpected(::file_handling::FileErrorDescriptor{
        .code_ = ::file_handling::FileErrorDescriptor::Code::kInternalError,
        .details_ = "Failed to estimate map surface normals after setting geodetic anchor.",
    });
  }

  // Create geodetic anchor
  GeodeticAnchor geodeticAnchor;
  // TODO at loading time we need to override these coordinate frame IDs.
  geodeticAnchor.T_enu_map_ = TransformSe3{"enu", "map"};
  if (request.t_enu_map_.has_value()) {
    geodeticAnchor.T_enu_map_ = TransformSe3{"enu", "map", request.t_enu_map_.value(), TransformSe3::RotationQuaternion::Identity()};
    result.t_enu_map_ = request.t_enu_map_;
  }
  if (request.utmZone_.has_value()) {
    const auto utmAnchor = buildUtmAnchorFromOffset(result.t_utm_enu_.value(), request.utmZone_.value());
    if (!utmAnchor.has_value()) {
      return tl::make_unexpected(::file_handling::FileErrorDescriptor{
          .code_ = ::file_handling::FileErrorDescriptor::Code::kInvalidRequest,
          .details_ = "Invalid UTM zone specification: '" + request.utmZone_.value() + "'.",
      });
    }

    // Convert UTM anchor to LLA for geodetic frame metadata
    const auto t_lla_enu = gnss::convertUtmToLlaPosition(utmAnchor.value());
    if (!t_lla_enu.has_value()) {
      return tl::make_unexpected(::file_handling::FileErrorDescriptor{
          .code_ = ::file_handling::FileErrorDescriptor::Code::kInternalError,
          .details_ = "Failed to convert UTM anchor to LLA.",
      });
    }

    // Compute full geodetic anchor and store in map
    const GnssLlaStamped T_lla_enu{spatial_atlas::logging::Clock::now(),
                                   "enu",
                                   t_lla_enu->latitudeDeg_,
                                   t_lla_enu->longitudeDeg_,
                                   t_lla_enu->altitudeMeters_,
                                   GnssFixType::kFix};
    geodeticAnchor.geodeticFrameMetadata_ = gnss::initializeGeodeticFrameMetadata(T_lla_enu);

    // Set anchor
    map.setGeodeticAnchor(geodeticAnchor);

    // Store resuling anchor
    result.t_lla_enu_ = t_lla_enu.value();
    std::ostringstream stream;
    stream << "Stored geodetic metadata for UTM zone '" << request.utmZone_.value() << "' with t_lla_enu=["
           << result.t_lla_enu_->latitudeDeg_ << ", " << result.t_lla_enu_->longitudeDeg_ << ", " << result.t_lla_enu_->altitudeMeters_
           << "].";
    log(EventSeverity::kInfo, stream.str());
  } else {
    log(EventSeverity::kWarning,
        "No UTM zone was provided; converted map will not include geodetic frame metadata. "
        "Downstream components that request a geodetic anchor (for example Orchestrator -> SLAM anchor fetch) "
        "will report: 'Geodetic anchor is unavailable'. Provide --utm-zone together with a primary offset source "
        "(--compute-offset or --offset-file) to embed a geodetic anchor in the output map.");
  }

  MapFileManager mapFileManager;
  auto saveResult = mapFileManager.saveMapToFile(request.outputPath_.string(), map);
  if (!saveResult.has_value()) {
    return tl::make_unexpected(saveResult.error());
  }

  result.outputPointCount_ = map.numPoints();
  log(EventSeverity::kInfo, "Saved converted map with " + std::to_string(result.outputPointCount_) + " octree points.");
  return result;
}

tl::expected<Vector3, ::file_handling::FileErrorDescriptor> GeodeticMapConverter::loadOffsetFromFile(
    const std::filesystem::path& offsetFilePath) const {
  std::ifstream offsetFile(offsetFilePath.string());
  if (!offsetFile.is_open()) {
    return tl::make_unexpected(::file_handling::FileErrorDescriptor{
        .code_ = ::file_handling::FileErrorDescriptor::Code::kFileReadError,
        .details_ = "Failed to open offset file: '" + offsetFilePath.string() + "'.",
    });
  }

  FloatingPointType offsetX{0.0F};
  FloatingPointType offsetY{0.0F};
  FloatingPointType offsetZ{0.0F};
  if (!(offsetFile >> offsetX >> offsetY >> offsetZ)) {
    return tl::make_unexpected(::file_handling::FileErrorDescriptor{
        .code_ = ::file_handling::FileErrorDescriptor::Code::kMalformedFileContent,
        .details_ = "Offset file must contain three numeric values: x y z.",
    });
  }

  std::string trailingToken;
  if (offsetFile >> trailingToken) {
    return tl::make_unexpected(::file_handling::FileErrorDescriptor{
        .code_ = ::file_handling::FileErrorDescriptor::Code::kMalformedFileContent,
        .details_ = "Offset file contains extra content after x y z values.",
    });
  }

  return Vector3{offsetX, offsetY, offsetZ};
}

std::optional<GnssUtmPosition> GeodeticMapConverter::buildUtmAnchorFromOffset(const Vector3& t_utm_enu,
                                                                              const std::string& utmZoneSpecification) const {
  if (utmZoneSpecification.size() < 2U) {
    return std::nullopt;
  }

  const std::string zoneNumberString = utmZoneSpecification.substr(0, utmZoneSpecification.size() - 1U);
  const char hemisphereChar = utmZoneSpecification.back();

  int zone{0};
  try {
    zone = std::stoi(zoneNumberString);
  } catch (const std::exception&) {
    return std::nullopt;
  }
  if (zone < 1 || zone > 60) {
    return std::nullopt;
  }

  GnssUtmHemisphere hemisphere;
  switch (hemisphereChar) {
    case 'N':
    case 'n':
      hemisphere = GnssUtmHemisphere::kNorth;
      break;
    case 'S':
    case 's':
      hemisphere = GnssUtmHemisphere::kSouth;
      break;
    default:
      return std::nullopt;
  }

  return GnssUtmPosition{
      .zone_ = zone,
      .hemisphere_ = hemisphere,
      .eastingMeters_ = t_utm_enu.x(),
      .northingMeters_ = t_utm_enu.y(),
      .altitudeMeters_ = t_utm_enu.z(),
  };
}

tl::expected<void, ::file_handling::FileErrorDescriptor> GeodeticMapConverter::rebuildMapFromPointCloud(
    Map& map, const DataPoints& pointCloud) const {
  // Add points to map
  const size_t numPointsBeforeRebuild = pointCloud.getNbPoints();
  const TimePoint stamp = spatial_atlas::logging::Clock::now();
  const std::string frameId{"map"};
  const TrajPoint identityTrajPoint(stamp, frameId, frameId, Vector3::Zero(), Quaternion::Identity());
  const PointCloudStamped pointCloudStamped{stamp, frameId, pointCloud};
  if (!map.addPoints(identityTrajPoint, pointCloudStamped)) {
    return tl::make_unexpected(::file_handling::FileErrorDescriptor{
        .code_ = ::file_handling::FileErrorDescriptor::Code::kInternalError,
        .details_ = "Failed to rebuild map from input point cloud.",
    });
  }

  // Validate that some points were added to the map
  const size_t numPointsAfterRebuild = map.numPoints();
  if (numPointsAfterRebuild == 0U) {
    return tl::make_unexpected(::file_handling::FileErrorDescriptor{
        .code_ = ::file_handling::FileErrorDescriptor::Code::kInternalError,
        .details_ = "Converted map is empty after rebuild.",
    });
  }

  // Print warning if some points couldn't be added to the map
  if (numPointsAfterRebuild != numPointsBeforeRebuild) {
    std::ostringstream stream;
    stream << "Rebuilt map kept " << numPointsAfterRebuild << " / " << numPointsBeforeRebuild
           << " points. Some points were outside octree bounds.";
    log(EventSeverity::kWarning, stream.str());
  }
  return {};
}

template std::optional<Vector3> GeodeticMapConverter::findClosestPointToCentroid<PointMatcher<float>::DataPoints>(
    const PointMatcher<float>::DataPoints& pointCloud) const;
template std::optional<Vector3> GeodeticMapConverter::findClosestPointToCentroid<PointMatcher<double>::DataPoints>(
    const PointMatcher<double>::DataPoints& pointCloud) const;

template void GeodeticMapConverter::translatePointCloudInPlace<PointMatcher<float>::DataPoints>(PointMatcher<float>::DataPoints& pointCloud,
                                                                                                const Vector3& translation) const;
template void GeodeticMapConverter::translatePointCloudInPlace<PointMatcher<double>::DataPoints>(
    PointMatcher<double>::DataPoints& pointCloud, const Vector3& translation) const;

}  // namespace spatial_atlas::slam::file_handling
