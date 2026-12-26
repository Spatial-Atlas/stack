#include "slam/data_structures/Map.hpp"

#include <utility>
#include <vector>

#include <logging/EventSink.hpp>
#include <logging/typedefs.hpp>

#include "slam/data_structures/Voxel.hpp"

namespace spatial_atlas::slam {

Vector convertToVector(const Vector3& vector) {
  return Vector{vector.x(), vector.y(), vector.z()};
}

bool Map::configure(voxel_hashing::VoxelHashMapCpu::Parameters voxelHashMapParameters,
                    voxel_hashing::SurfaceNormalEstimator::Parameters normalEstimatorParameters) {
  voxels_ = voxel_hashing::VoxelHashMapCpu(std::move(voxelHashMapParameters));
  return normalEstimator_.configure(std::move(normalEstimatorParameters));
}

const voxel_hashing::VoxelHashMapCpu& Map::voxels() const {
  return voxels_;
}

voxel_hashing::VoxelHashMapCpu& Map::voxelsMutable() {
  return voxels_;
}

const std::optional<GeodeticAnchor>& Map::geodeticAnchor() const {
  return geodeticAnchor_;
}

std::optional<GeodeticAnchor>& Map::geodeticAnchorMutable() {
  return geodeticAnchor_;
}

void Map::setGeodeticAnchor(GeodeticAnchor geodeticAnchor) {
  geodeticAnchor_ = std::move(geodeticAnchor);
}

void Map::clear() {
  voxels_.clear();
  geodeticAnchor_ = std::nullopt;
}

size_t Map::numPoints() const {
  return voxels_.numPoints_;
}

PointCloudStamped Map::renderAllPoints() const {
  using View = Pm::DataPoints::View;

  std::vector<Voxel*> allPoints{voxels_.collectAllPoints()};
  const DataPoints::Index numPoints{static_cast<DataPoints::Index>(allPoints.size())};

  DataPoints dataPoints{DataPoints::createEmptyXyzNormals(numPoints)};
  View featuresView(dataPoints.features.block(0, 0, dataPoints.features.rows(), dataPoints.features.cols()));
  View normalsView(dataPoints.getDescriptorViewByName("normals"));

  for (DataPoints::Index i = 0; i < numPoints; ++i) {
    featuresView(0, i) = allPoints[i]->position_.x_;
    featuresView(1, i) = allPoints[i]->position_.y_;
    featuresView(2, i) = allPoints[i]->position_.z_;
    normalsView(0, i) = allPoints[i]->normal_.x_;
    normalsView(1, i) = allPoints[i]->normal_.y_;
    normalsView(2, i) = allPoints[i]->normal_.z_;
  }

  const logging::TimePoint now{logging::Clock::now()};
  return PointCloudStamped{now, "map", std::move(dataPoints)};
}

bool Map::addPoints(const TrajPoint& TrajP_map_robot, const PointCloudStamped& pointCloudInRobotFrame) {
  const TransformSe3 T_map_robot{TrajPoint::convertToTransformSe3(TrajP_map_robot)};
  const Vector sensorOriginInMap{convertToVector(T_map_robot.translation_)};
  PointCloudStamped pointCloudInMapFrame{pointCloudInRobotFrame};
  if (!pointCloudInMapFrame.multiplyOnTheLeft(T_map_robot)) {
    logging::log(EventSeverity::kWarning, "Failed to transform point cloud to Map frame. Skipping map integration.");
    return false;
  }

  // Map storage
  using View = Pm::DataPoints::View;
  DataPoints& points{pointCloudInMapFrame.points_};
  View featuresView(points.features.block(0, 0, points.features.rows(), points.features.cols()));

  for (DataPoints::Index i = 0; i < points.getNbPoints(); ++i) {
    const Vector position{featuresView(0, i), featuresView(1, i), featuresView(2, i)};
    Voxel point{position, Vector{0.0F, 0.0F, 0.0F}};
    voxels_.insert(std::move(point));
  }

  const std::vector<Voxel*> dirtyPoints{voxels_.collectDirtyPoints()};
  if (!dirtyPoints.empty() && !normalEstimator_.computeForPoints(voxels_, dirtyPoints, sensorOriginInMap)) {
    logging::log(EventSeverity::kWarning, "Failed to estimate surface normals for dirty map points.");
  }
  voxels_.clearDirtyPoints();

  return true;
}

bool Map::estimateSurfaceNormalsInPlace(const Vector& sensorOrigin) {
  return normalEstimator_.computeInPlace(voxels_, sensorOrigin);
}

}  // namespace spatial_atlas::slam
