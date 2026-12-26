#include "slam/data_structures/voxel_hashing/SurfaceNormalEstimator.hpp"

#include <utility>

#include <pointmatcher/PointMatcher.h>
#include <logging/EventSink.hpp>
#include <logging/typedefs.hpp>

#include <omp.h>

#include "slam/data_structures/voxel_hashing/Knn.hpp"

namespace spatial_atlas::slam::voxel_hashing {

FloatingPointType computeDotProduct(const Vector& a, const Vector& b) {
  return a.x_ * b.x_ + a.y_ * b.y_ + a.z_ * b.z_;
}

bool SurfaceNormalEstimator::configure(Parameters parameters) {
  if (parameters.minNumberOfPoints_ < 4U) {
    logging::log(EventSeverity::kWarning, "Cannot configure normal estimator: minNumberOfPoints must be >= 4.");
    return false;
  }
  if (parameters.maxRadiusMeters_ <= FloatingPointType{0}) {
    logging::log(EventSeverity::kWarning, "Cannot configure normal estimator: maxRadiusMeters must be > 0.");
    return false;
  }

  parameters_ = std::move(parameters);
  return true;
}

bool SurfaceNormalEstimator::computeInPlace(VoxelHashMapCpu& map, const Vector& sensorOrigin) const {
  std::vector<Voxel*> points{map.collectAllPoints()};
  return computeForPoints(map, points, sensorOrigin);
}

bool SurfaceNormalEstimator::computeForPoints(VoxelHashMapCpu& map, const std::vector<Voxel*>& points, const Vector& sensorOrigin) const {
  if (parameters_.minNumberOfPoints_ == 0U) {
    logging::log(EventSeverity::kWarning, "Cannot estimate normals: knn is zero.");
    return false;
  }
  if (parameters_.maxRadiusMeters_ <= FloatingPointType{0}) {
    logging::log(EventSeverity::kWarning, "Cannot estimate normals: radius is non-positive.");
    return false;
  }
  if (points.empty()) {
    return false;
  }

  Pm::SurfaceNormalEstimatorPCA estimator;
  const int numThreads{omp_get_max_threads()};
  const int numberOfPointsPerThread{128};
#pragma omp parallel for num_threads(numThreads) schedule(guided, numberOfPointsPerThread)
  for (size_t i = 0; i < points.size(); ++i) {
    Voxel* point{points[i]};
    const KnnResult neighbors{Knn::searchWithinRadius(map, point->position_, parameters_.minNumberOfPoints_, parameters_.maxRadiusMeters_)};
    if (neighbors.size() < parameters_.minNumberOfPoints_) {
      continue;
    }

    const Eigen::Index numNeighborsFound{static_cast<Eigen::Index>(neighbors.size())};
    Pm::Matrix neighborhoodPointsMatrix(Pm::kPointDimension, numNeighborsFound);
    for (Eigen::Index neighborIndex{0}; neighborIndex < numNeighborsFound; ++neighborIndex) {
      Voxel* neighborPoint{neighbors.point(static_cast<size_t>(neighborIndex))};
      neighborhoodPointsMatrix(0, neighborIndex) = neighborPoint->position_.x_;
      neighborhoodPointsMatrix(1, neighborIndex) = neighborPoint->position_.y_;
      neighborhoodPointsMatrix(2, neighborIndex) = neighborPoint->position_.z_;
    }

    Pm::Vector normal;
    FloatingPointType linearity{0.0F};
    FloatingPointType planarity{0.0F};
    FloatingPointType curvature{0.0F};
    if (!estimator.computeNormalVector(neighborhoodPointsMatrix, normal, linearity, planarity, curvature, parameters_.minNumberOfPoints_)) {
      continue;
    }

    const Vector pointNormal{static_cast<FloatingPointType>(normal(0)), static_cast<FloatingPointType>(normal(1)),
                             static_cast<FloatingPointType>(normal(2))};
    const Vector pointToSensor{sensorOrigin - point->position_};
    if (computeDotProduct(pointNormal, pointToSensor) < FloatingPointType{0}) {
      normal *= -1.0F;
    }

    point->normal_.x_ = static_cast<FloatingPointType>(normal(0));
    point->normal_.y_ = static_cast<FloatingPointType>(normal(1));
    point->normal_.z_ = static_cast<FloatingPointType>(normal(2));
  }

  return true;
}

}  // namespace spatial_atlas::slam::voxel_hashing
