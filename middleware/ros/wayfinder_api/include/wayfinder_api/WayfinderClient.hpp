#pragma once

#include <memory>

#include <rclcpp/node.hpp>

#include "wayfinder_api/MapClient.hpp"
#include "wayfinder_api/TrajectoryClient.hpp"
#include "wayfinder_api/WorkflowClient.hpp"

namespace spatial_atlas::wayfinder_api {

/** @brief Top-level API entry point grouping Wayfinder client domains. */
struct WayfinderClient {
  /**
   * @brief Constructs this client using an externally created ROS node.
   * @param node Shared ROS node used by all API domains.
   */
  explicit WayfinderClient(const std::shared_ptr<rclcpp::Node>& node);

  /** @brief Trajectory-related API domain. */
  TrajectoryClient trajectory_;

  /** @brief Map IO API domain. */
  MapClient map_;

  /** @brief Workflow API domain. */
  WorkflowClient workflow_;

 private:
  std::shared_ptr<rclcpp::Node> node_;
};

}  // namespace spatial_atlas::wayfinder_api
