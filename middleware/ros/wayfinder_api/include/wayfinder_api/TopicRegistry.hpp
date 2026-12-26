#pragma once

#include <optional>
#include <string>
#include <unordered_map>

#include "wayfinder_api/ros_utils.hpp"

namespace spatial_atlas::wayfinder_api {

/** @brief Strongly typed keys for SLAM topics exposed in the Wayfinder API. */
enum class SlamTopics {
  T_map_robot,
  TrajP_map_robot,
  map_point_cloud,
  execution_stage,
  localization_quality,
  operation_mode,
};

/** @brief Strongly typed keys for Trajectory Fusion topics exposed in the Wayfinder API. */
enum class TrajectoryFusionTopics {
  T_enu_robot,
  TrajP_enu_robot,
  T_utm_robot,
  T_lla_robot,
  T_enu_map,
  geodesy_metadata,
};

/** @brief Registry mapping SLAM topic keys to ROS topic names. */
inline const std::unordered_map<SlamTopics, std::string, utils::EnumClassHash<SlamTopics>> kSlamTopics = {
    {SlamTopics::T_map_robot, "/slam/trajectory/T_map_robot"},              // NOLINT
    {SlamTopics::TrajP_map_robot, "/slam/trajectory/TrajPoint_map_robot"},  // NOLINT
    {SlamTopics::map_point_cloud, "/slam/map/point_cloud"},                 // NOLINT
    {SlamTopics::execution_stage, "/slam/execution_stage"},                 // NOLINT
    {SlamTopics::localization_quality, "/slam/localization_quality"},       // NOLINT
    {SlamTopics::operation_mode, "/slam/operation_mode"},                   // NOLINT
};

/** @brief Registry mapping Trajectory Fusion topic keys to ROS topic names. */
inline const std::unordered_map<TrajectoryFusionTopics, std::string, utils::EnumClassHash<TrajectoryFusionTopics>> kTrajectoryFusionTopics = {
    {TrajectoryFusionTopics::T_lla_robot, "/trajectory_fuser/trajectory/T_lla_robot"},              // NOLINT
    {TrajectoryFusionTopics::T_utm_robot, "/trajectory_fuser/trajectory/T_utm_robot"},              // NOLINT
    {TrajectoryFusionTopics::T_enu_robot, "/trajectory_fuser/trajectory/T_enu_robot"},              // NOLINT
    {TrajectoryFusionTopics::TrajP_enu_robot, "/trajectory_fuser/trajectory/TrajPoint_enu_robot"},  // NOLINT
    {TrajectoryFusionTopics::T_enu_map, "/trajectory_fuser/trajectory/T_enu_map"},                  // NOLINT
    {TrajectoryFusionTopics::geodesy_metadata, "/trajectory_fuser/geodesy/metadata"},               // NOLINT
};

/**
 * @brief Finds a SLAM topic name by key.
 * @param topic SLAM topic key.
 * @return Topic name when found; `std::nullopt` otherwise.
 */
inline std::optional<std::string> findSlamTopic(const SlamTopics topic) {
  return utils::findRegisteredName(topic, kSlamTopics);
}

/**
 * @brief Finds a Trajectory Fusion topic name by key.
 * @param topic Trajectory Fusion topic key.
 * @return Topic name when found; `std::nullopt` otherwise.
 */
inline std::optional<std::string> findTrajectoryFusionTopic(const TrajectoryFusionTopics topic) {
  return utils::findRegisteredName(topic, kTrajectoryFusionTopics);
}

}  // namespace spatial_atlas::wayfinder_api
