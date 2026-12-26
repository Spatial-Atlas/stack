#pragma once

#include <cstddef>
#include <vector>

#include "slam/data_structures/Vector.hpp"
#include "slam/data_structures/Voxel.hpp"
#include "slam/data_structures/typedefs.hpp"
#include "slam/data_structures/voxel_hashing/VoxelHashMapCpu.hpp"

namespace spatial_atlas::slam::voxel_hashing {

struct SurfaceNormalEstimator {
  struct Parameters {
    std::size_t minNumberOfPoints_{30U};
    FloatingPointType maxRadiusMeters_{0.5F};
  };

  /**
   * @brief Configures normal estimator parameters.
   *
   * @param parameters Parameters to apply.
   * @return True if parameters are valid and were applied, false otherwise.
   */
  bool configure(Parameters parameters);

  /**
   * @brief Estimates normals for all points in the voxel hash map.
   *
   * @param map Voxel hash map containing the points.
   * @param sensorOrigin Sensor origin used to orient normals.
   * @return True if normals were successfully estimated, false otherwise.
   */
  bool computeInPlace(VoxelHashMapCpu& map, const Vector& sensorOrigin) const;

  /**
   * @brief Estimates normals for the provided point pointers using the voxel hash map for neighbor search.
   *
   * @param map Voxel hash map containing the points.
   * @param points Points whose normals should be estimated.
   * @param sensorOrigin Sensor origin used to orient normals.
   * @return True if normals were successfully estimated, false otherwise.
   */
  bool computeForPoints(VoxelHashMapCpu& map, const std::vector<Voxel*>& points, const Vector& sensorOrigin) const;

  Parameters parameters_;
};

}  // namespace spatial_atlas::slam::voxel_hashing
