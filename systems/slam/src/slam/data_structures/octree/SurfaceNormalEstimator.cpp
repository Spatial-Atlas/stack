#include "slam/data_structures/octree/SurfaceNormalEstimator.hpp"

#include <utility>

#include <pointmatcher/PointMatcher.h>

#include "slam/data_structures/octree/Knn.hpp"
#include "slam/data_structures/typedefs.hpp"

namespace spatial_atlas::slam::octree {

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

bool SurfaceNormalEstimator::computeInPlace(Octree& octree) {
  if (parameters_.minNumberOfPoints_ == 0U) {
    logging::log(EventSeverity::kWarning, "Cannot estimate normals: knn is zero.");
    return false;
  }
  if (parameters_.maxRadiusMeters_ <= FloatingPointType{0}) {
    logging::log(EventSeverity::kWarning, "Cannot estimate normals: radius is non-positive.");
    return false;
  }

  // TODO can we prevent collecting all points at once and instead compute normals on the fly during traversal to save memory? This would
  // require changing the Knn search to take a point and return neighbors instead of taking a point and returning neighbors for all points.
  std::vector<Voxel*> points{octree.collectLeafPoints()};
  if (points.empty()) {
    return false;
  }

  // Init normal estimator.
  Pm::SurfaceNormalEstimatorPCA estimator;

  const int numThreads{omp_get_max_threads()};
  const int numberOfPointsPerThread{128};
#pragma omp parallel for num_threads(numThreads) schedule(guided, numberOfPointsPerThread)
  for (size_t i = 0; i < points.size(); ++i) {
    Voxel* point{points[i]};
    const KnnResult neighbors{
        Knn::searchWithinRadius(octree, point->position_, parameters_.minNumberOfPoints_, parameters_.maxRadiusMeters_)};
    if (neighbors.size() < parameters_.minNumberOfPoints_) {
      continue;
    }

    const Eigen::Index numNeighborsFound{static_cast<Eigen::Index>(neighbors.size())};
    Pm::Matrix neighborhoodPointsMatrix(Pm::kPointDimension, numNeighborsFound);
    for (Eigen::Index neighborIndex = 0; neighborIndex < numNeighborsFound; ++neighborIndex) {
      Voxel* neighborVoxel{neighbors.point(static_cast<size_t>(neighborIndex))};
      neighborhoodPointsMatrix(0, neighborIndex) = neighborVoxel->position_.x_;
      neighborhoodPointsMatrix(1, neighborIndex) = neighborVoxel->position_.y_;
      neighborhoodPointsMatrix(2, neighborIndex) = neighborVoxel->position_.z_;
    }

    Pm::Vector normal;
    FloatingPointType linearity{0.0F};
    FloatingPointType planarity{0.0F};
    FloatingPointType curvature{0.0F};
    if (!estimator.computeNormalVector(neighborhoodPointsMatrix, normal, linearity, planarity, curvature, parameters_.minNumberOfPoints_)) {
      continue;
    }

    // Assign results
    point->normal_.x_ = static_cast<FloatingPointType>(normal(0));
    point->normal_.y_ = static_cast<FloatingPointType>(normal(1));
    point->normal_.z_ = static_cast<FloatingPointType>(normal(2));
  }

  return true;
}

}  // namespace spatial_atlas::slam::octree
