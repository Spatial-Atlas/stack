#pragma once

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>

#include <kinematics_cpp/TrajPoint.hpp>

#include <rclcpp/node.hpp>
#include <rclcpp/subscription_base.hpp>

#include <sensors/GeodeticFrameMetadata.hpp>
#include <sensors/GnssLlaStamped.hpp>
#include <sensors/GnssPoseUtm.hpp>

#include "wayfinder_api/typedefs.hpp"

namespace spatial_atlas::wayfinder_api {

/** @brief Client component for trajectory-related subscriptions and wait-for-one calls. */
struct TrajectoryClient {
  /** @brief Callback signature for TransformSe3 outputs. */
  using TransformCallback = std::function<void(const TransformSe3& transform)>;
  /** @brief Callback signature for TrajPoint outputs. */
  using TrajPointCallback = std::function<void(const TrajPoint& trajPoint)>;
  /** @brief Callback signature for LLA GNSS stamped outputs. */
  using LlaGnssStampedCallback = std::function<void(const spatial_atlas::sensors::GnssLlaStamped& T_lla_robot)>;
  /** @brief Callback signature for UTM GNSS pose outputs. */
  using GnssPoseUtmCallback = std::function<void(const spatial_atlas::sensors::GnssPoseUtm& T_utm_robot)>;
  /** @brief Callback signature for geodesy metadata outputs. */
  using GeodeticFrameMetadataCallback = std::function<void(const spatial_atlas::sensors::GeodeticFrameMetadata& geodeticFrameMetadata)>;

  /**
   * @brief Constructs a trajectory client bound to a ROS node.
   * @param node Shared ROS node used to create subscriptions and wait-for-one calls.
   */
  explicit TrajectoryClient(const std::shared_ptr<rclcpp::Node>& node);

  /**
   * @brief Waits for one SLAM `T_map_robot` message.
   * @param timeout Maximum time to wait for one message.
   * @return Deserialized transform when successful; `std::nullopt` otherwise.
   * @remark `geometry_msgs::msg::PoseStamped` does not encode a child frame id. The API therefore sets child frame id to `"robot"`.
   */
  std::optional<TransformSe3> waitForOne_T_map_robot(TimeoutDuration timeout = TimeoutDuration(1.0));
  /**
   * @brief Subscribes to SLAM `T_map_robot`.
   * @param callback User callback invoked for each deserialized message.
   * @return `true` when the subscription is created; `false` on invalid input or failure.
   * @remark `geometry_msgs::msg::PoseStamped` does not encode a child frame id. The API therefore sets child frame id to `"robot"`.
   */
  bool subscribe_T_map_robot(TransformCallback callback);
  /**
   * @brief Unsubscribes from SLAM `T_map_robot`.
   * @return `true` when a subscription existed and was removed; `false` otherwise.
   */
  bool unsubscribe_T_map_robot();

  /**
   * @brief Waits for one SLAM `TrajP_map_robot` message.
   * @param timeout Maximum time to wait for one message.
   * @return Deserialized trajectory point when successful; `std::nullopt` otherwise.
   */
  std::optional<TrajPoint> waitForOne_TrajP_map_robot(TimeoutDuration timeout = TimeoutDuration(1.0));
  /**
   * @brief Subscribes to SLAM `TrajP_map_robot`.
   * @param callback User callback invoked for each deserialized message.
   * @return `true` when the subscription is created; `false` on invalid input or failure.
   */
  bool subscribe_TrajP_map_robot(TrajPointCallback callback);
  /**
   * @brief Unsubscribes from SLAM `TrajP_map_robot`.
   * @return `true` when a subscription existed and was removed; `false` otherwise.
   */
  bool unsubscribe_TrajP_map_robot();

  /**
   * @brief Waits for one Trajectory Fusion `T_enu_robot` message.
   * @param timeout Maximum time to wait for one message.
   * @return Deserialized transform when successful; `std::nullopt` otherwise.
   * @remark `geometry_msgs::msg::PoseStamped` does not encode a child frame id. The API therefore sets child frame id to `"robot"`.
   */
  std::optional<TransformSe3> waitForOne_T_enu_robot(TimeoutDuration timeout = TimeoutDuration(1.0));
  /**
   * @brief Subscribes to Trajectory Fusion `T_enu_robot`.
   * @param callback User callback invoked for each deserialized message.
   * @return `true` when the subscription is created; `false` on invalid input or failure.
   * @remark `geometry_msgs::msg::PoseStamped` does not encode a child frame id. The API therefore sets child frame id to `"robot"`.
   */
  bool subscribe_T_enu_robot(TransformCallback callback);
  /**
   * @brief Unsubscribes from Trajectory Fusion `T_enu_robot`.
   * @return `true` when a subscription existed and was removed; `false` otherwise.
   */
  bool unsubscribe_T_enu_robot();

  /**
   * @brief Waits for one Trajectory Fusion `T_utm_robot` message.
   * @param timeout Maximum time to wait for one message.
   * @return Deserialized UTM pose when successful; `std::nullopt` otherwise.
   */
  std::optional<spatial_atlas::sensors::GnssPoseUtm> waitForOne_T_utm_robot(
      TimeoutDuration timeout = TimeoutDuration(1.0));
  /**
   * @brief Subscribes to Trajectory Fusion `T_utm_robot`.
   * @param callback User callback invoked for each deserialized message.
   * @return `true` when the subscription is created; `false` on invalid input or failure.
   */
  bool subscribe_T_utm_robot(GnssPoseUtmCallback callback);
  /**
   * @brief Unsubscribes from Trajectory Fusion `T_utm_robot`.
   * @return `true` when a subscription existed and was removed; `false` otherwise.
   */
  bool unsubscribe_T_utm_robot();

  /**
   * @brief Waits for one Trajectory Fusion `T_enu_map` message.
   * @param timeout Maximum time to wait for one message.
   * @return Deserialized transform when successful; `std::nullopt` otherwise.
   * @remark `geometry_msgs::msg::PoseStamped` does not encode a child frame id. The API therefore sets child frame id to `"map"`.
   */
  std::optional<TransformSe3> waitForOne_T_enu_map(TimeoutDuration timeout = TimeoutDuration(1.0));
  /**
   * @brief Subscribes to Trajectory Fusion `T_enu_map`.
   * @param callback User callback invoked for each deserialized message.
   * @return `true` when the subscription is created; `false` on invalid input or failure.
   * @remark `geometry_msgs::msg::PoseStamped` does not encode a child frame id. The API therefore sets child frame id to `"map"`.
   */
  bool subscribe_T_enu_map(TransformCallback callback);
  /**
   * @brief Unsubscribes from Trajectory Fusion `T_enu_map`.
   * @return `true` when a subscription existed and was removed; `false` otherwise.
   */
  bool unsubscribe_T_enu_map();

  /**
   * @brief Waits for one Trajectory Fusion `T_lla_robot` message.
   * @param timeout Maximum time to wait for one message.
   * @return Deserialized LLA GNSS sample when successful; `std::nullopt` otherwise.
   */
  std::optional<spatial_atlas::sensors::GnssLlaStamped> waitForOne_T_lla_robot(
      TimeoutDuration timeout = TimeoutDuration(1.0));
  /**
   * @brief Subscribes to Trajectory Fusion `T_lla_robot`.
   * @param callback User callback invoked for each deserialized message.
   * @return `true` when the subscription is created; `false` on invalid input or failure.
   */
  bool subscribe_T_lla_robot(LlaGnssStampedCallback callback);
  /**
   * @brief Unsubscribes from Trajectory Fusion `T_lla_robot`.
   * @return `true` when a subscription existed and was removed; `false` otherwise.
   */
  bool unsubscribe_T_lla_robot();

  /**
   * @brief Waits for one Trajectory Fusion `geodesy_metadata` message.
   * @param timeout Maximum time to wait for one message.
   * @return Deserialized GNSS reference frame when successful; `std::nullopt` otherwise.
   */
  std::optional<spatial_atlas::sensors::GeodeticFrameMetadata> waitForOne_geodesy_metadata(
      TimeoutDuration timeout = TimeoutDuration(1.0));
  /**
   * @brief Subscribes to Trajectory Fusion `geodesy_metadata`.
   * @param callback User callback invoked for each deserialized message.
   * @return `true` when the subscription is created; `false` on invalid input or failure.
   */
  bool subscribe_geodesy_metadata(GeodeticFrameMetadataCallback callback);
  /**
   * @brief Unsubscribes from Trajectory Fusion `geodesy_metadata`.
   * @return `true` when a subscription existed and was removed; `false` otherwise.
   */
  bool unsubscribe_geodesy_metadata();

 private:
  std::shared_ptr<rclcpp::Node> node_;
  std::unordered_map<std::string, rclcpp::SubscriptionBase::SharedPtr> subscribers_;
};

}  // namespace spatial_atlas::wayfinder_api
