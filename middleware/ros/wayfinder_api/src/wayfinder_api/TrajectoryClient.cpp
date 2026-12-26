#include "wayfinder_api/TrajectoryClient.hpp"

#include <stdexcept>

#include <geodetic_ros2_msgs/msg/geodetic_frame_metadata.hpp>
#include <geodetic_ros2_msgs/msg/utm_pose_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <kinematics_ros2_msgs/msg/traj_point.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <slam_ros2/utilities/deserialization.hpp>

#include "wayfinder_api/TopicRegistry.hpp"
#include "wayfinder_api/ros_utils.hpp"

namespace spatial_atlas::wayfinder_api {

TrajectoryClient::TrajectoryClient(const std::shared_ptr<rclcpp::Node>& node) : node_(node) {
  if (node_ == nullptr) {
    throw std::invalid_argument("TrajectoryClient requires a non-null ROS2 node.");
  }
}

std::optional<TransformSe3> TrajectoryClient::waitForOne_T_map_robot(const TimeoutDuration timeout) {
  return utils::waitForOne<geometry_msgs::msg::PoseStamped, TransformSe3>(
      node_, findSlamTopic(SlamTopics::T_map_robot), timeout,
      [](const geometry_msgs::msg::PoseStamped& msg) { return spatial_atlas::slam::ros2::deserialize(msg, "robot"); });
}

bool TrajectoryClient::subscribe_T_map_robot(const TransformCallback callback) {
  return utils::subscribe<geometry_msgs::msg::PoseStamped, TransformSe3>(
      node_, subscribers_, findSlamTopic(SlamTopics::T_map_robot), callback,
      [](const geometry_msgs::msg::PoseStamped& msg) { return spatial_atlas::slam::ros2::deserialize(msg, "robot"); });
}

bool TrajectoryClient::unsubscribe_T_map_robot() {
  return utils::unsubscribe(subscribers_, findSlamTopic(SlamTopics::T_map_robot));
}

std::optional<TrajPoint> TrajectoryClient::waitForOne_TrajP_map_robot(const TimeoutDuration timeout) {
  return utils::waitForOne<kinematics_ros2_msgs::msg::TrajPoint, TrajPoint>(
      node_, findSlamTopic(SlamTopics::TrajP_map_robot), timeout,
      [](const kinematics_ros2_msgs::msg::TrajPoint& msg) { return spatial_atlas::slam::ros2::deserialize(msg); });
}

bool TrajectoryClient::subscribe_TrajP_map_robot(const TrajPointCallback callback) {
  return utils::subscribe<kinematics_ros2_msgs::msg::TrajPoint, TrajPoint>(
      node_, subscribers_, findSlamTopic(SlamTopics::TrajP_map_robot), callback,
      [](const kinematics_ros2_msgs::msg::TrajPoint& msg) { return spatial_atlas::slam::ros2::deserialize(msg); });
}

bool TrajectoryClient::unsubscribe_TrajP_map_robot() {
  return utils::unsubscribe(subscribers_, findSlamTopic(SlamTopics::TrajP_map_robot));
}

std::optional<TransformSe3> TrajectoryClient::waitForOne_T_enu_robot(const TimeoutDuration timeout) {
  return utils::waitForOne<geometry_msgs::msg::PoseStamped, TransformSe3>(
      node_, findTrajectoryFusionTopic(TrajectoryFusionTopics::T_enu_robot), timeout,
      [](const geometry_msgs::msg::PoseStamped& msg) { return spatial_atlas::slam::ros2::deserialize(msg, "robot"); });
}

bool TrajectoryClient::subscribe_T_enu_robot(const TransformCallback callback) {
  return utils::subscribe<geometry_msgs::msg::PoseStamped, TransformSe3>(
      node_, subscribers_, findTrajectoryFusionTopic(TrajectoryFusionTopics::T_enu_robot), callback,
      [](const geometry_msgs::msg::PoseStamped& msg) { return spatial_atlas::slam::ros2::deserialize(msg, "robot"); });
}

bool TrajectoryClient::unsubscribe_T_enu_robot() {
  return utils::unsubscribe(subscribers_, findTrajectoryFusionTopic(TrajectoryFusionTopics::T_enu_robot));
}

std::optional<spatial_atlas::slam::GnssPoseUtm> TrajectoryClient::waitForOne_T_utm_robot(const TimeoutDuration timeout) {
  return utils::waitForOne<geodetic_ros2_msgs::msg::UtmPoseStamped, spatial_atlas::slam::GnssPoseUtm>(
      node_, findTrajectoryFusionTopic(TrajectoryFusionTopics::T_utm_robot), timeout,
      [](const geodetic_ros2_msgs::msg::UtmPoseStamped& msg) { return spatial_atlas::slam::ros2::deserialize(msg); });
}

bool TrajectoryClient::subscribe_T_utm_robot(const GnssPoseUtmCallback callback) {
  return utils::subscribe<geodetic_ros2_msgs::msg::UtmPoseStamped, spatial_atlas::slam::GnssPoseUtm>(
      node_, subscribers_, findTrajectoryFusionTopic(TrajectoryFusionTopics::T_utm_robot), callback,
      [](const geodetic_ros2_msgs::msg::UtmPoseStamped& msg) { return spatial_atlas::slam::ros2::deserialize(msg); });
}

bool TrajectoryClient::unsubscribe_T_utm_robot() {
  return utils::unsubscribe(subscribers_, findTrajectoryFusionTopic(TrajectoryFusionTopics::T_utm_robot));
}

std::optional<TransformSe3> TrajectoryClient::waitForOne_T_enu_map(const TimeoutDuration timeout) {
  return utils::waitForOne<geometry_msgs::msg::PoseStamped, TransformSe3>(
      node_, findTrajectoryFusionTopic(TrajectoryFusionTopics::T_enu_map), timeout,
      [](const geometry_msgs::msg::PoseStamped& msg) { return spatial_atlas::slam::ros2::deserialize(msg, "map"); });
}

bool TrajectoryClient::subscribe_T_enu_map(const TransformCallback callback) {
  return utils::subscribe<geometry_msgs::msg::PoseStamped, TransformSe3>(
      node_, subscribers_, findTrajectoryFusionTopic(TrajectoryFusionTopics::T_enu_map), callback,
      [](const geometry_msgs::msg::PoseStamped& msg) { return spatial_atlas::slam::ros2::deserialize(msg, "map"); });
}

bool TrajectoryClient::unsubscribe_T_enu_map() {
  return utils::unsubscribe(subscribers_, findTrajectoryFusionTopic(TrajectoryFusionTopics::T_enu_map));
}

std::optional<spatial_atlas::slam::GnssLlaStamped> TrajectoryClient::waitForOne_T_lla_robot(const TimeoutDuration timeout) {
  return utils::waitForOne<sensor_msgs::msg::NavSatFix, spatial_atlas::slam::GnssLlaStamped>(
      node_, findTrajectoryFusionTopic(TrajectoryFusionTopics::T_lla_robot), timeout,
      [](const sensor_msgs::msg::NavSatFix& msg) { return spatial_atlas::slam::ros2::deserialize(msg); });
}

bool TrajectoryClient::subscribe_T_lla_robot(const LlaGnssStampedCallback callback) {
  return utils::subscribe<sensor_msgs::msg::NavSatFix, spatial_atlas::slam::GnssLlaStamped>(
      node_, subscribers_, findTrajectoryFusionTopic(TrajectoryFusionTopics::T_lla_robot), callback,
      [](const sensor_msgs::msg::NavSatFix& msg) { return spatial_atlas::slam::ros2::deserialize(msg); });
}

bool TrajectoryClient::unsubscribe_T_lla_robot() {
  return utils::unsubscribe(subscribers_, findTrajectoryFusionTopic(TrajectoryFusionTopics::T_lla_robot));
}

std::optional<spatial_atlas::slam::GeodeticFrameMetadata> TrajectoryClient::waitForOne_geodesy_metadata(
    const TimeoutDuration timeout) {
  return utils::waitForOne<geodetic_ros2_msgs::msg::GeodeticFrameMetadata, spatial_atlas::slam::GeodeticFrameMetadata>(
      node_, findTrajectoryFusionTopic(TrajectoryFusionTopics::geodesy_metadata), timeout,
      [](const geodetic_ros2_msgs::msg::GeodeticFrameMetadata& msg) { return spatial_atlas::slam::ros2::deserialize(msg); });
}

bool TrajectoryClient::subscribe_geodesy_metadata(const GeodeticFrameMetadataCallback callback) {
  return utils::subscribe<geodetic_ros2_msgs::msg::GeodeticFrameMetadata, spatial_atlas::slam::GeodeticFrameMetadata>(
      node_, subscribers_, findTrajectoryFusionTopic(TrajectoryFusionTopics::geodesy_metadata), callback,
      [](const geodetic_ros2_msgs::msg::GeodeticFrameMetadata& msg) { return spatial_atlas::slam::ros2::deserialize(msg); });
}

bool TrajectoryClient::unsubscribe_geodesy_metadata() {
  return utils::unsubscribe(subscribers_, findTrajectoryFusionTopic(TrajectoryFusionTopics::geodesy_metadata));
}

}  // namespace spatial_atlas::wayfinder_api
