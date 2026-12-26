#pragma once

#include <cstddef>
#include <optional>

#include <pointmatcher/PointMatcher.h>

#include <kinematics_cpp/TrajPoint.hpp>

#include <sensors/PointCloudStamped.hpp>

#include "slam/data_structures/GeodeticAnchor.hpp"
#include "slam/data_structures/typedefs.hpp"
#include "slam/data_structures/voxel_hashing/SurfaceNormalEstimator.hpp"
#include "slam/data_structures/voxel_hashing/VoxelHashMapCpu.hpp"

namespace spatial_atlas::slam {

class Map {
 public:
  bool configure(voxel_hashing::VoxelHashMapCpu::Parameters voxelHashMapParameters,
                 voxel_hashing::SurfaceNormalEstimator::Parameters normalEstimatorParameters);

  const voxel_hashing::VoxelHashMapCpu& voxels() const;
  voxel_hashing::VoxelHashMapCpu& voxelsMutable();

  const std::optional<GeodeticAnchor>& geodeticAnchor() const;
  std::optional<GeodeticAnchor>& geodeticAnchorMutable();
  void setGeodeticAnchor(GeodeticAnchor geodeticAnchor);

  size_t numPoints() const;

  void clear();

  PointCloudStamped renderAllPoints() const;

  bool addPoints(const TrajPoint& T_map_robot, const PointCloudStamped& pointCloudInRobotFrame);

  bool estimateSurfaceNormalsInPlace(const Vector& sensorOrigin);

 private:
  voxel_hashing::VoxelHashMapCpu voxels_{voxel_hashing::VoxelHashMapCpu::Parameters{}};
  voxel_hashing::SurfaceNormalEstimator normalEstimator_;
  std::optional<GeodeticAnchor> geodeticAnchor_{std::nullopt};
};

}  // namespace spatial_atlas::slam
