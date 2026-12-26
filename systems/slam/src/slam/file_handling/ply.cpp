#include "slam/file_handling/ply.hpp"

#include <cstddef>
#include <exception>
#include <initializer_list>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <pdal/Options.hpp>
#include <pdal/PointLayout.hpp>
#include <pdal/PointRef.hpp>
#include <pdal/PointTable.hpp>
#include <pdal/PointView.hpp>
#include <pdal/StageFactory.hpp>
#include <pdal/filters/StreamCallbackFilter.hpp>
#include <pdal/io/BufferReader.hpp>

namespace spatial_atlas::slam::file_handling {

struct PointCloudSpatialSummary {
  Vector3 minBounds_{Vector3::Zero()};
  Vector3 maxBounds_{Vector3::Zero()};
  Vector3 extent_{Vector3::Zero()};
  Vector3 centroid_{Vector3::Zero()};
};

tl::expected<PointCloudSpatialSummary, ::file_handling::FileErrorDescriptor> computePointCloudSpatialSummary(const DataPoints& pointCloud) {
  if (pointCloud.getNbPoints() == 0U || pointCloud.features.rows() < 3) {
    return tl::make_unexpected(::file_handling::FileErrorDescriptor{
        .code_ = ::file_handling::FileErrorDescriptor::Code::kMalformedFileContent,
        .details_ = "PLY point cloud is empty or does not contain XYZ features.",
    });
  }

  const auto xyzFeatures{pointCloud.features.topRows(3)};
  const Vector3 minBounds{xyzFeatures.rowwise().minCoeff()};
  const Vector3 maxBounds{xyzFeatures.rowwise().maxCoeff()};
  const Vector3 centroid{xyzFeatures.rowwise().mean()};
  const Vector3 extent{maxBounds - minBounds};
  return PointCloudSpatialSummary{
      .minBounds_ = minBounds,
      .maxBounds_ = maxBounds,
      .extent_ = extent,
      .centroid_ = centroid,
  };
}

bool arePointCloudBoundsOutsideRootAabb(const PointCloudSpatialSummary& summary, const AxisAlignedBoundingBox& rootAabb) {
  return summary.minBounds_.x() < rootAabb.min_.x_ || summary.maxBounds_.x() > rootAabb.max_.x_ ||  // NOLINT
         summary.minBounds_.y() < rootAabb.min_.y_ || summary.maxBounds_.y() > rootAabb.max_.y_ ||  // NOLINT
         summary.minBounds_.z() < rootAabb.min_.z_ || summary.maxBounds_.z() > rootAabb.max_.z_;    // NOLINT
}

struct PdalPlyDimensions {
  pdal::Dimension::Id x_;
  pdal::Dimension::Id y_;
  pdal::Dimension::Id z_;
  std::optional<pdal::Dimension::Id> normalX_;
  std::optional<pdal::Dimension::Id> normalY_;
  std::optional<pdal::Dimension::Id> normalZ_;
  bool hasNormals_{false};
};

std::optional<pdal::Dimension::Id> findPdalDimensionId(const pdal::PointLayout& layout, const std::vector<std::string>& candidateNames) {
  for (const std::string& candidateName : candidateNames) {
    const pdal::Dimension::Id candidateId{layout.findDim(candidateName)};
    if (candidateId != pdal::Dimension::Id::Unknown) {
      return candidateId;
    }
  }

  return std::nullopt;
}

tl::expected<PdalPlyDimensions, ::file_handling::FileErrorDescriptor> resolvePdalPlyDimensions(const pdal::PointLayout& layout) {
  const std::vector<std::string> xDimensionCandidateNames{"X", "x"};
  const std::optional<pdal::Dimension::Id> xDimensionId{findPdalDimensionId(layout, xDimensionCandidateNames)};
  const std::vector<std::string> yDimensionCandidateNames{"Y", "y"};
  const std::optional<pdal::Dimension::Id> yDimensionId{findPdalDimensionId(layout, yDimensionCandidateNames)};
  const std::vector<std::string> zDimensionCandidateNames{"Z", "z"};
  const std::optional<pdal::Dimension::Id> zDimensionId{findPdalDimensionId(layout, zDimensionCandidateNames)};
  if (!xDimensionId.has_value() || !yDimensionId.has_value() || !zDimensionId.has_value()) {
    return tl::make_unexpected(::file_handling::FileErrorDescriptor{::file_handling::FileErrorDescriptor::Code::kMalformedFileContent,
                                                                    "PDAL PLY schema does not expose x/y/z dimensions."});
  }

  const std::vector<std::string> normalXDimensionCandidateNames{"NormalX", "normal_x", "nx"};
  const std::optional<pdal::Dimension::Id> normalXDimensionId{findPdalDimensionId(layout, normalXDimensionCandidateNames)};
  const std::vector<std::string> normalYDimensionCandidateNames{"NormalY", "normal_y", "ny"};
  const std::optional<pdal::Dimension::Id> normalYDimensionId{findPdalDimensionId(layout, normalYDimensionCandidateNames)};
  const std::vector<std::string> normalZDimensionCandidateNames{"NormalZ", "normal_z", "nz"};
  const std::optional<pdal::Dimension::Id> normalZDimensionId{findPdalDimensionId(layout, normalZDimensionCandidateNames)};

  return PdalPlyDimensions{
      .x_ = xDimensionId.value(),
      .y_ = yDimensionId.value(),
      .z_ = zDimensionId.value(),
      .normalX_ = normalXDimensionId,
      .normalY_ = normalYDimensionId,
      .normalZ_ = normalZDimensionId,
      .hasNormals_ = normalXDimensionId.has_value() && normalYDimensionId.has_value() && normalZDimensionId.has_value()};
}

template <typename PointType>
tl::expected<typename PointMatcher<PointType>::DataPoints, ::file_handling::FileErrorDescriptor> loadDataPointsFromPly(
    const std::string& filePath) {
  static constexpr std::size_t kEstimatedBytesPerPoint{64U};
  static constexpr std::size_t kPdalStreamingPointTableTargetBytes{500U * 1024U * 1024U};
  static constexpr std::size_t kPdalStreamingPointTableCapacityPoints{kPdalStreamingPointTableTargetBytes / kEstimatedBytesPerPoint};

  std::vector<PointType> xCoordinates;
  std::vector<PointType> yCoordinates;
  std::vector<PointType> zCoordinates;

  try {
    pdal::StageFactory stageFactory;
    pdal::Stage* reader{stageFactory.createStage("readers.ply")};
    if (reader == nullptr) {
      return tl::make_unexpected(::file_handling::FileErrorDescriptor{::file_handling::FileErrorDescriptor::Code::kInternalError,
                                                                      "PDAL could not create readers.ply stage."});
    }

    pdal::Options readerOptions;
    readerOptions.add("filename", filePath);
    reader->setOptions(readerOptions);

    pdal::StreamCallbackFilter streamCallbackFilter;
    streamCallbackFilter.setInput(*reader);

    pdal::FixedPointTable pointTable(kPdalStreamingPointTableCapacityPoints);
    streamCallbackFilter.prepare(pointTable);

    // Extract dimension layout and resolve x/y/z dimension IDs, validating that required dimensions are present before streaming points
    const auto dimensions = resolvePdalPlyDimensions(*pointTable.layout());
    if (!dimensions.has_value()) {
      return tl::make_unexpected(dimensions.error());
    }
    const auto& dim = dimensions.value();

    // Set callback to stream points into coordinate vectors
    streamCallbackFilter.setCallback([&xCoordinates, &yCoordinates, &zCoordinates, dim](pdal::PointRef& pointRef) {
      xCoordinates.push_back(pointRef.getFieldAs<PointType>(dim.x_));
      yCoordinates.push_back(pointRef.getFieldAs<PointType>(dim.y_));
      zCoordinates.push_back(pointRef.getFieldAs<PointType>(dim.z_));
      return true;
    });

    // Execute streaming read
    streamCallbackFilter.execute(pointTable);
  } catch (const std::exception& exception) {
    return tl::make_unexpected(::file_handling::FileErrorDescriptor{::file_handling::FileErrorDescriptor::Code::kFileReadError,
                                                                    "PDAL failed while loading PLY: " + std::string(exception.what())});
  }

  using DataPointsT = typename PointMatcher<PointType>::DataPoints;
  const std::size_t numPoints{xCoordinates.size()};
  DataPointsT pointCloud{DataPointsT::createEmptyXyzNormals(numPoints)};
  for (std::size_t pointIndex = 0; pointIndex < numPoints; ++pointIndex) {
    pointCloud.features(0, pointIndex) = xCoordinates[pointIndex];
    pointCloud.features(1, pointIndex) = yCoordinates[pointIndex];
    pointCloud.features(2, pointIndex) = zCoordinates[pointIndex];
  }

  return pointCloud;
}

template tl::expected<PointMatcher<float>::DataPoints, ::file_handling::FileErrorDescriptor> loadDataPointsFromPly<float>(
    const std::string& filePath);
template tl::expected<PointMatcher<double>::DataPoints, ::file_handling::FileErrorDescriptor> loadDataPointsFromPly<double>(
    const std::string& filePath);

tl::expected<octree::Octree, ::file_handling::FileErrorDescriptor> loadOctreeFromPly(const std::string& filePath,
                                                                                     const octree::Octree::Parameters& octreeParameters) {
  // Load data
  auto loadedPointCloud = loadDataPointsFromPly<FloatingPointType>(filePath);
  if (!loadedPointCloud.has_value()) {
    return tl::make_unexpected(loadedPointCloud.error());
  }

  // Compute stats
  const DataPoints& pointCloud = loadedPointCloud.value();
  const auto summary = computePointCloudSpatialSummary(pointCloud);
  if (!summary.has_value()) {
    return tl::make_unexpected(summary.error());
  }
  {
    std::ostringstream stream;
    stream << "Loaded PLY point cloud with " << pointCloud.getNbPoints() << " points. " << "centroid=[" << summary->centroid_.x() << ", "
           << summary->centroid_.y() << ", " << summary->centroid_.z() << "], " << "extent=[" << summary->extent_.x() << ", "
           << summary->extent_.y() << ", " << summary->extent_.z() << "], " << "bounds_min=[" << summary->minBounds_.x() << ", "
           << summary->minBounds_.y() << ", " << summary->minBounds_.z() << "], " << "bounds_max=[" << summary->maxBounds_.x() << ", "
           << summary->maxBounds_.y() << ", " << summary->maxBounds_.z() << "].";
    log(EventSeverity::kInfo, stream.str());
  }

  // Print a warning if the point cloud is outside bounds
  const auto& rootAabb = octreeParameters.rootAabb_;
  if (arePointCloudBoundsOutsideRootAabb(summary.value(), rootAabb)) {
    std::ostringstream stream;
    stream << "PLY cloud bounds exceed configured octree bounds. " << "cloud_min=[" << summary->minBounds_.x() << ", "
           << summary->minBounds_.y() << ", " << summary->minBounds_.z() << "], " << "cloud_max=[" << summary->maxBounds_.x() << ", "
           << summary->maxBounds_.y() << ", " << summary->maxBounds_.z() << "], " << "octree_min=[" << rootAabb.min_.x_ << ", "
           << rootAabb.min_.y_ << ", " << rootAabb.min_.z_ << "], " << "octree_max=[" << rootAabb.max_.x_ << ", " << rootAabb.max_.y_
           << ", " << rootAabb.max_.z_ << "]. "
           << "Points outside bounds may be dropped. Consider increasing map side length or applying an offset.";
    log(EventSeverity::kWarning, stream.str());
  }

  // Insert point cloud into octree
  octree::Octree outputOctree{octreeParameters};
  const auto featuresView = pointCloud.features.topRows(3);
  const auto normalsView = pointCloud.getDescriptorViewByName("normals");
  for (DataPoints::Index pointIndex = 0; pointIndex < pointCloud.getNbPoints(); ++pointIndex) {
    const Vector pointPosition{featuresView(0, pointIndex), featuresView(1, pointIndex), featuresView(2, pointIndex)};
    if (!rootAabb.contains(pointPosition)) {
      continue;
    }
    const Vector pointNormal{normalsView(0, pointIndex), normalsView(1, pointIndex), normalsView(2, pointIndex)};
    outputOctree.insert(Voxel{pointPosition, pointNormal});
  }

  return outputOctree;
}

tl::expected<voxel_hashing::VoxelHashMapCpu, ::file_handling::FileErrorDescriptor> loadVoxelHashMapFromPly(
    const std::string& filePath, const voxel_hashing::VoxelHashMapCpu::Parameters& voxelHashMapParameters) {
  auto loadedPointCloud = loadDataPointsFromPly<FloatingPointType>(filePath);
  if (!loadedPointCloud.has_value()) {
    return tl::make_unexpected(loadedPointCloud.error());
  }

  const DataPoints& pointCloud = loadedPointCloud.value();
  const auto summary = computePointCloudSpatialSummary(pointCloud);
  if (!summary.has_value()) {
    return tl::make_unexpected(summary.error());
  }
  {
    std::ostringstream stream;
    stream << "Loaded PLY point cloud with " << pointCloud.getNbPoints() << " points. " << "centroid=[" << summary->centroid_.x() << ", "
           << summary->centroid_.y() << ", " << summary->centroid_.z() << "], " << "extent=[" << summary->extent_.x() << ", "
           << summary->extent_.y() << ", " << summary->extent_.z() << "], " << "bounds_min=[" << summary->minBounds_.x() << ", "
           << summary->minBounds_.y() << ", " << summary->minBounds_.z() << "], " << "bounds_max=[" << summary->maxBounds_.x() << ", "
           << summary->maxBounds_.y() << ", " << summary->maxBounds_.z() << "].";
    log(EventSeverity::kInfo, stream.str());
  }

  voxel_hashing::VoxelHashMapCpu outputMap{voxelHashMapParameters};
  const auto featuresView = pointCloud.features.topRows(3);
  const auto normalsView = pointCloud.getDescriptorViewByName("normals");
  for (DataPoints::Index pointIndex = 0; pointIndex < pointCloud.getNbPoints(); ++pointIndex) {
    const Vector pointPosition{featuresView(0, pointIndex), featuresView(1, pointIndex), featuresView(2, pointIndex)};
    const Vector pointNormal{normalsView(0, pointIndex), normalsView(1, pointIndex), normalsView(2, pointIndex)};
    outputMap.insert(Voxel{pointPosition, pointNormal});
  }

  return outputMap;
}

tl::expected<void, ::file_handling::FileErrorDescriptor> saveOctreeToPly(const octree::Octree& octree, const std::string& filePath) {
  try {
    // Collect all points to be saved
    const std::vector<Voxel*> points{octree.collectLeafPoints()};

    // Create PDAL point table
    pdal::PointTable pointTable;
    pdal::PointLayoutPtr layout{pointTable.layout()};
    const pdal::Dimension::Id xDimensionId{layout->registerOrAssignDim("X", pdal::Dimension::Type::Float)};
    const pdal::Dimension::Id yDimensionId{layout->registerOrAssignDim("Y", pdal::Dimension::Type::Float)};
    const pdal::Dimension::Id zDimensionId{layout->registerOrAssignDim("Z", pdal::Dimension::Type::Float)};
    const pdal::Dimension::Id normalXDimensionId{layout->registerOrAssignDim("NormalX", pdal::Dimension::Type::Float)};
    const pdal::Dimension::Id normalYDimensionId{layout->registerOrAssignDim("NormalY", pdal::Dimension::Type::Float)};
    const pdal::Dimension::Id normalZDimensionId{layout->registerOrAssignDim("NormalZ", pdal::Dimension::Type::Float)};

    // Create PDAL point view and fill with points from octree
    pdal::PointViewPtr pointView{new pdal::PointView(pointTable)};
    pdal::PointId pointId{0U};
    for (const Voxel* point : points) {
      pointView->setField(xDimensionId, pointId, point->position_.x_);
      pointView->setField(yDimensionId, pointId, point->position_.y_);
      pointView->setField(zDimensionId, pointId, point->position_.z_);
      pointView->setField(normalXDimensionId, pointId, point->normal_.x_);
      pointView->setField(normalYDimensionId, pointId, point->normal_.y_);
      pointView->setField(normalZDimensionId, pointId, point->normal_.z_);
      ++pointId;
    }

    // Create PDAL buffer reader to stream point view to PLY writer
    pdal::BufferReader bufferReader;
    bufferReader.addView(pointView);

    // Create PLY writer
    pdal::StageFactory stageFactory;
    pdal::Stage* writer{stageFactory.createStage("writers.ply")};
    if (writer == nullptr) {
      return tl::make_unexpected(::file_handling::FileErrorDescriptor{::file_handling::FileErrorDescriptor::Code::kInternalError,
                                                                      "PDAL could not create writers.ply stage."});
    }

    // Set writer options
    pdal::Options writerOptions;
    writerOptions.add("filename", filePath);
    writerOptions.add("storage_mode", "little endian");
    writer->setOptions(writerOptions);
    writer->setInput(bufferReader);

    // Execute write
    writer->prepare(pointTable);
    writer->execute(pointTable);
  } catch (const std::exception& exception) {
    return tl::make_unexpected(::file_handling::FileErrorDescriptor{::file_handling::FileErrorDescriptor::Code::kFileReadError,
                                                                    "PDAL failed while writing PLY: " + std::string(exception.what())});
  }

  return {};
}

tl::expected<void, ::file_handling::FileErrorDescriptor> saveVoxelHashMapToPly(const voxel_hashing::VoxelHashMapCpu& voxelHashMap,
                                                                               const std::string& filePath) {
  try {
    const std::vector<Voxel*> points{voxelHashMap.collectAllPoints()};

    pdal::PointTable pointTable;
    pdal::PointLayoutPtr layout{pointTable.layout()};
    const pdal::Dimension::Id xDimensionId{layout->registerOrAssignDim("X", pdal::Dimension::Type::Float)};
    const pdal::Dimension::Id yDimensionId{layout->registerOrAssignDim("Y", pdal::Dimension::Type::Float)};
    const pdal::Dimension::Id zDimensionId{layout->registerOrAssignDim("Z", pdal::Dimension::Type::Float)};
    const pdal::Dimension::Id normalXDimensionId{layout->registerOrAssignDim("NormalX", pdal::Dimension::Type::Float)};
    const pdal::Dimension::Id normalYDimensionId{layout->registerOrAssignDim("NormalY", pdal::Dimension::Type::Float)};
    const pdal::Dimension::Id normalZDimensionId{layout->registerOrAssignDim("NormalZ", pdal::Dimension::Type::Float)};

    pdal::PointViewPtr pointView{new pdal::PointView(pointTable)};
    pdal::PointId pointId{0U};
    for (const Voxel* point : points) {
      pointView->setField(xDimensionId, pointId, point->position_.x_);
      pointView->setField(yDimensionId, pointId, point->position_.y_);
      pointView->setField(zDimensionId, pointId, point->position_.z_);
      pointView->setField(normalXDimensionId, pointId, point->normal_.x_);
      pointView->setField(normalYDimensionId, pointId, point->normal_.y_);
      pointView->setField(normalZDimensionId, pointId, point->normal_.z_);
      ++pointId;
    }

    pdal::BufferReader bufferReader;
    bufferReader.addView(pointView);

    pdal::StageFactory stageFactory;
    pdal::Stage* writer{stageFactory.createStage("writers.ply")};
    if (writer == nullptr) {
      return tl::make_unexpected(::file_handling::FileErrorDescriptor{::file_handling::FileErrorDescriptor::Code::kInternalError,
                                                                      "PDAL could not create writers.ply stage."});
    }

    pdal::Options writerOptions;
    writerOptions.add("filename", filePath);
    writerOptions.add("storage_mode", "little endian");
    writer->setOptions(writerOptions);
    writer->setInput(bufferReader);

    writer->prepare(pointTable);
    writer->execute(pointTable);
  } catch (const std::exception& exception) {
    return tl::make_unexpected(::file_handling::FileErrorDescriptor{::file_handling::FileErrorDescriptor::Code::kFileReadError,
                                                                    "PDAL failed while writing PLY: " + std::string(exception.what())});
  }

  return {};
}

}  // namespace spatial_atlas::slam::file_handling
