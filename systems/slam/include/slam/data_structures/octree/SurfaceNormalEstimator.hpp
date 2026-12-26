#pragma once

#include <cstddef>

#include "slam/data_structures/octree/Octree.hpp"
#include "slam/data_structures/typedefs.hpp"

namespace spatial_atlas::slam::octree {

struct SurfaceNormalEstimator {
  struct Parameters {
    std::size_t minNumberOfPoints_{30};
    FloatingPointType maxRadiusMeters_{0.5};
  };

  /**
   * @brief Configures normal estimator parameters.
   *
   * @param parameters Parameters to apply.
   * @return True if parameters are valid and were applied, false otherwise.
   */
  bool configure(Parameters parameters);

  /**
   * @brief Estimates point normals directly on the octree using PCA.
   *
   * @param octree The octree containing the points.
   * @return True if the normals were successfully estimated, false otherwise.
   */
  bool computeInPlace(Octree& octree);

  Parameters parameters_;
};

}  // namespace spatial_atlas::slam::octree
