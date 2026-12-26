#pragma once

#include <optional>

#include <kinematics_cpp/Trajectory.hpp>

#include <sensors/PointCloudStamped.hpp>

#include "slam/data_structures/Map.hpp"
#include "slam/data_structures/typedefs.hpp"

namespace spatial_atlas::slam::behavior {

bool bootstrapMap(const PointCloudStamped& pointCloud, const Trajectory& trajectory, Map& map);

}  // namespace spatial_atlas::slam::behavior