#pragma once

#include <string>
#include <vector>

#include "logging/ConsoleLogEvent.hpp"
#include "logging/LatencyMeasurement.hpp"

namespace spatial_atlas::logging {

/**
 * @brief Backend interface consumed by EventSink for latency and console events.
 */
class IEventSinkBackend {
 public:
  virtual ~IEventSinkBackend() = default;

  /**
   * @brief Publish latency measurements grouped under one aggregate identifier.
   */
  virtual void publish(const std::string& identifier, const std::vector<LatencyMeasurement>& events) = 0;

  /**
   * @brief Publish a console log event.
   */
  virtual void log(const ConsoleLogEvent& event) = 0;
};

}  // namespace spatial_atlas::logging
