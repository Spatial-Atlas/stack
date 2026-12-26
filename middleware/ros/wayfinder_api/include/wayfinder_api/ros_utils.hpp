#pragma once

#include <chrono>
#include <cmath>
#include <exception>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <type_traits>
#include <unordered_map>

#include <logging/EventSink.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/subscription_base.hpp>
#include <rclcpp/wait_for_message.hpp>

#include "wayfinder_api/typedefs.hpp"

namespace spatial_atlas::wayfinder_api::utils {

/** @brief Generic hash functor for enum classes used as unordered_map keys. */
template <typename EnumType>
struct EnumClassHash {
  /**
   * @brief Computes hash value for an enum key.
   * @param value Enum value used as key.
   * @return Hash value for unordered-map lookup.
   */
  std::size_t operator()(const EnumType value) const {
    return static_cast<std::size_t>(value);
  }
};

/**
 * @brief Finds a registered route/name in an enum-keyed registry.
 * @tparam EnumType Enum type used as registry key.
 * @param key Registry key to resolve.
 * @param registry Registry map that associates keys to route/name strings.
 * @return Registered string when found; `std::nullopt` otherwise.
 */
template <typename EnumType>
inline std::optional<std::string> findRegisteredName(
    const EnumType key, const std::unordered_map<EnumType, std::string, EnumClassHash<EnumType>>& registry) {
  const auto iterator = registry.find(key);
  if (iterator == registry.end()) {
    return std::nullopt;
  }
  return iterator->second;
}

/** @brief Builds the default QoS profile used by Wayfinder API subscriptions. */
inline rclcpp::QoS createDefaultQos() {
  rclcpp::QoS qos(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_sensor_data));
  qos.keep_last(1);
  qos.best_effort();
  qos.durability_volatile();
  return qos;
}

/**
 * @brief Validates timeout values used by wait-for-message operations.
 * @param timeout Timeout duration requested by the caller.
 * @return `true` when timeout is finite and strictly positive; `false` otherwise.
 */
inline bool isValidTimeout(const TimeoutDuration& timeout) {
  if (!std::isfinite(timeout.count()) || timeout <= TimeoutDuration::zero()) {
    logging::log(logging::EventSeverity::kWarning, "waitForOne requires a positive finite timeout.");
    return false;
  }
  return true;
}

/**
 * @brief Waits for one ROS message, deserializes it, and returns the value.
 * @tparam MessageT ROS message type.
 * @tparam ValueT Deserialized API value type.
 * @tparam DeserializeFn Callable type that converts `MessageT` to `std::optional<ValueT>`.
 * @param node ROS node used for `wait_for_message`.
 * @param topicName Topic to read from.
 * @param timeout Maximum time to wait for one message.
 * @param deserializeFn Message deserializer.
 * @return Deserialized value on success; `std::nullopt` on timeout, invalid input, or deserialization failure.
 */
template <typename MessageT, typename ValueT, typename DeserializeFn>
std::optional<ValueT> waitForOne(const std::shared_ptr<rclcpp::Node>& node, const std::optional<std::string>& topicName,
                                 const TimeoutDuration& timeout, DeserializeFn deserializeFn) {
  static_assert(std::is_invocable_r_v<std::optional<ValueT>, DeserializeFn, const MessageT&>,
                "deserializeFn must be callable as std::optional<ValueT>(const MessageT&).");

  if (!isValidTimeout(timeout)) {
    return std::nullopt;
  }
  if (!topicName.has_value()) {
    logging::log(logging::EventSeverity::kError, "Missing topic for waitForOne.");
    return std::nullopt;
  }

  MessageT message;
  if (!rclcpp::wait_for_message(message, node, topicName.value(), timeout, createDefaultQos())) {
    logging::log(logging::EventSeverity::kWarning, "Timeout waiting for one message from topic " + topicName.value() + ".");
    return std::nullopt;
  }

  const auto value = deserializeFn(message);
  if (!value.has_value()) {
    logging::log(logging::EventSeverity::kWarning, "Failed to deserialize message from topic " + topicName.value() + ".");
    return std::nullopt;
  }

  return value.value();
}

/**
 * @brief Creates and stores a ROS subscription, invoking callback with deserialized values.
 * @tparam MessageT ROS message type.
 * @tparam ValueT Deserialized API value type.
 * @tparam CallbackT Callable type used for user callbacks.
 * @tparam DeserializeFn Callable type that converts `MessageT` to `std::optional<ValueT>`.
 * @param node ROS node used to create subscriptions.
 * @param subscribers Subscription registry where the created subscription is stored.
 * @param topicName Topic to subscribe to.
 * @param callback User callback for deserialized values.
 * @param deserializeFn Message deserializer.
 * @return `true` when subscription creation succeeds; `false` otherwise.
 */
template <typename MessageT, typename ValueT, typename CallbackT, typename DeserializeFn>
bool subscribe(const std::shared_ptr<rclcpp::Node>& node, std::unordered_map<std::string, rclcpp::SubscriptionBase::SharedPtr>& subscribers,
               const std::optional<std::string>& topicName, CallbackT callback, DeserializeFn deserializeFn) {
  static_assert(std::is_invocable_r_v<std::optional<ValueT>, DeserializeFn, const MessageT&>,
                "deserializeFn must be callable as std::optional<ValueT>(const MessageT&).");

  if (!callback) {
    logging::log(logging::EventSeverity::kWarning, "subscribe callback cannot be null.");
    return false;
  }
  if (!topicName.has_value()) {
    logging::log(logging::EventSeverity::kError, "Missing topic for subscribe.");
    return false;
  }

  try {
    auto subscriber = node->create_subscription<MessageT>(
        topicName.value(), createDefaultQos(), [callback, deserializeFn, topicName](const typename MessageT::ConstSharedPtr msg) {
          const auto value = deserializeFn(*msg);
          if (!value.has_value()) {
            logging::log(logging::EventSeverity::kWarning, "Failed to deserialize message from topic " + topicName.value() + ".");
            return;
          }
          callback(value.value());
        });
    subscribers[topicName.value()] = subscriber;
  } catch (const std::exception& error) {
    logging::log(logging::EventSeverity::kError, "Failed to subscribe to topic " + topicName.value() + ": " + std::string(error.what()));
    return false;
  }

  return true;
}

/**
 * @brief Removes an active subscription from the local subscription registry.
 * @param subscribers Subscription registry that owns active subscriptions.
 * @param topicName Topic to unsubscribe from.
 * @return `true` when an active subscription was removed; `false` otherwise.
 */
inline bool unsubscribe(std::unordered_map<std::string, rclcpp::SubscriptionBase::SharedPtr>& subscribers,
                        const std::optional<std::string>& topicName) {
  if (!topicName.has_value()) {
    logging::log(logging::EventSeverity::kError, "Missing topic for unsubscribe.");
    return false;
  }

  const auto erasedCount = subscribers.erase(topicName.value());
  if (erasedCount == 0) {
    logging::log(logging::EventSeverity::kWarning, "No active subscription to remove for topic " + topicName.value() + ".");
    return false;
  }

  return true;
}

}  // namespace spatial_atlas::wayfinder_api::utils
