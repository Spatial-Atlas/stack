#include "slam_ros2/utilities/visualization_utils.hpp"

#include <array>
#include <cstddef>
#include <utility>

#include <geometry_msgs/msg/point.hpp>
#include <rclcpp/duration.hpp>

#include "slam_ros2/utilities/serialization.hpp"

namespace spatial_atlas::slam::ros2 {

visualization_msgs::msg::Marker buildMapAabbMarker(const slam::AxisAlignedBoundingBox& mapAabb, const slam::TimePoint& stamp) {
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = "map";
  marker.header.stamp = serialize(stamp);
  marker.ns = "aabb";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::LINE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = 1.0;
  marker.color.r = 0.0f;
  marker.color.g = 1.0f;
  marker.color.b = 0.0f;
  marker.color.a = 1.0f;
  marker.lifetime = rclcpp::Duration::from_seconds(0.0);

  const auto& min = mapAabb.min_;
  const auto& max = mapAabb.max_;

  const auto createPoint = [](double x, double y, double z) {
    geometry_msgs::msg::Point point;
    point.x = x;
    point.y = y;
    point.z = z;
    return point;
  };

  const std::array<geometry_msgs::msg::Point, 8> corners{
      createPoint(min.x_, min.y_, min.z_),  // NOLINT
      createPoint(max.x_, min.y_, min.z_),  // NOLINT
      createPoint(max.x_, max.y_, min.z_),  // NOLINT
      createPoint(min.x_, max.y_, min.z_),  // NOLINT
      createPoint(min.x_, min.y_, max.z_),  // NOLINT
      createPoint(max.x_, min.y_, max.z_),  // NOLINT
      createPoint(max.x_, max.y_, max.z_),  // NOLINT
      createPoint(min.x_, max.y_, max.z_),  // NOLINT
  };

  // Cube layout
  //  - 0..3 are the bottom face (z = min)
  //  - 4..7 are the top face (z = max)
  // Then edges are grouped as:
  //  - Bottom rectangle: 0-1, 1-2, 2-3, 3-0
  //  - Top rectangle: 4-5, 5-6, 6-7, 7-4
  //  - Vertical connectors: 0-4, 1-5, 2-6, 3-7
  constexpr std::array<std::pair<std::size_t, std::size_t>, 12> edges{{
      {0, 1},  // NOLINT
      {1, 2},  // NOLINT
      {2, 3},  // NOLINT
      {3, 0},  // NOLINT
      {4, 5},  // NOLINT
      {5, 6},  // NOLINT
      {6, 7},  // NOLINT
      {7, 4},  // NOLINT
      {0, 4},  // NOLINT
      {1, 5},  // NOLINT
      {2, 6},  // NOLINT
      {3, 7},  // NOLINT
  }};

  marker.points.reserve(edges.size() * 2u);
  for (const auto& [from, to] : edges) {
    marker.points.emplace_back(corners[from]);
    marker.points.emplace_back(corners[to]);
  }

  return marker;
}

}  // namespace spatial_atlas::slam::ros2
