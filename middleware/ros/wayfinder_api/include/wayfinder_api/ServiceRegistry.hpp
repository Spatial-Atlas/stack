#pragma once

#include <optional>
#include <string>
#include <unordered_map>

#include "wayfinder_api/ros_utils.hpp"

namespace spatial_atlas::wayfinder_api {

/** @brief Strongly typed keys for SLAM services exposed in the Wayfinder API. */
enum class SlamServices {
  switch_operation_mode,
  load_map_from_file,
  save_map_to_file,
  publish_map,
};

/** @brief Strongly typed keys for Orchestrator services exposed in the Wayfinder API. */
enum class OrchestratorServices {
  load_map_from_file,
  save_map_to_file,
  workflow_build_map,
  workflow_relocalize_in_prior_map,
};

/** @brief Registry mapping SLAM service keys to ROS service names. */
inline const std::unordered_map<SlamServices, std::string, utils::EnumClassHash<SlamServices>> kSlamServices = {
    {SlamServices::switch_operation_mode, "/slam/switch_operation_mode"},  // NOLINT
    {SlamServices::load_map_from_file, "/slam/load_map_from_file"},        // NOLINT
    {SlamServices::save_map_to_file, "/slam/save_map_to_file"},            // NOLINT
    {SlamServices::publish_map, "/slam/publish_map"},                      // NOLINT
};

/** @brief Registry mapping Orchestrator service keys to ROS service names. */
inline const std::unordered_map<OrchestratorServices, std::string, utils::EnumClassHash<OrchestratorServices>> kOrchestratorServices = {
    {OrchestratorServices::load_map_from_file, "/orchestrator/load_map_from_file"},  // NOLINT
    {OrchestratorServices::save_map_to_file, "/orchestrator/save_map_to_file"},      // NOLINT
    {OrchestratorServices::workflow_build_map, "/orchestrator/workflow_build_map"},  // NOLINT
    {OrchestratorServices::workflow_relocalize_in_prior_map, "/orchestrator/workflow_relocalize_in_prior_map"},  // NOLINT
};

/**
 * @brief Finds a SLAM service name by key.
 * @param service SLAM service key.
 * @return Service name when found; `std::nullopt` otherwise.
 */
inline std::optional<std::string> findSlamService(const SlamServices service) {
  return utils::findRegisteredName(service, kSlamServices);
}

/**
 * @brief Finds an Orchestrator service name by key.
 * @param service Orchestrator service key.
 * @return Service name when found; `std::nullopt` otherwise.
 */
inline std::optional<std::string> findOrchestratorService(const OrchestratorServices service) {
  return utils::findRegisteredName(service, kOrchestratorServices);
}

}  // namespace spatial_atlas::wayfinder_api
