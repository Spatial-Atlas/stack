#pragma once

#include <visualization_msgs/msg/marker.hpp>

#include <slam/data_structures/AxisAlignedBoundingBox.hpp>
#include <slam/data_structures/typedefs.hpp>

namespace spatial_atlas::slam::ros2 {

visualization_msgs::msg::Marker buildMapAabbMarker(const slam::AxisAlignedBoundingBox& mapAabb, const slam::TimePoint& stamp);

}  // namespace spatial_atlas::slam::ros2
