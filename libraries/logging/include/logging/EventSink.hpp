#pragma once

#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "logging/ConsoleLogEvent.hpp"
#include "logging/EventSeverity.hpp"
#include "logging/IEventSinkBackend.hpp"
#include "logging/LatencyMeasurement.hpp"

namespace spatial_atlas::logging {

/**
 * @brief Thread-safe in-process sink that buffers latency measurements and forwards logs.
 */
class EventSink {
 public:
  /**
   * @brief Returns the process-wide EventSink instance.
   */
  static EventSink& instance();

  /**
   * @brief Sets/replaces the backend used for publishing events.
   */
  void setBackend(std::unique_ptr<IEventSinkBackend> backend);

  /**
   * @brief Sets/replaces the backend used for one logical context (e.g. node name).
   */
  void setBackendForContext(const std::string& contextId, std::unique_ptr<IEventSinkBackend> backend);

  /**
   * @brief Appends one latency measurement under an aggregate identifier.
   */
  void append(const std::string& identifier, LatencyMeasurement&& event);

  /**
   * @brief Flushes buffered latency measurements for one identifier.
   */
  void flush(const std::string& identifier);

  /**
   * @brief Writes one console message with the given severity.
   */
  void log(EventSeverity severity, const std::string& message);

  /**
   * @brief Sets active context for the current thread and returns previous context.
   */
  std::string setContextForCurrentThread(std::string contextId);

  /**
   * @brief Restores context for the current thread.
   */
  void restoreContextForCurrentThread(const std::string& previousContextId);

 private:
  EventSink();

  std::string resolveContextIdForCurrentThread() const;

  static constexpr const char* kFallbackContextId_ = "__default__";
  std::mutex mutex_;
  std::string defaultContextId_{kFallbackContextId_};
  std::unordered_map<std::string, std::unique_ptr<IEventSinkBackend>> backendsByContext_;
  std::unordered_map<std::string, std::unordered_map<std::string, std::vector<LatencyMeasurement>>> pendingEventsByContext_;
};

/**
 * @brief RAII helper for selecting an EventSink context on the current thread.
 */
class ScopedEventSinkContext {
 public:
  ScopedEventSinkContext(EventSink& eventSink, std::string contextId)
      : eventSink_(&eventSink), previousContextId_(eventSink_->setContextForCurrentThread(std::move(contextId))) {
  }

  ScopedEventSinkContext(const ScopedEventSinkContext&) = delete;
  ScopedEventSinkContext& operator=(const ScopedEventSinkContext&) = delete;
  ScopedEventSinkContext(ScopedEventSinkContext&&) = delete;
  ScopedEventSinkContext& operator=(ScopedEventSinkContext&&) = delete;

  ~ScopedEventSinkContext() noexcept {
    if (eventSink_ != nullptr) {
      eventSink_->restoreContextForCurrentThread(previousContextId_);
    }
  }

 private:
  EventSink* eventSink_{nullptr};
  std::string previousContextId_;
};

/**
 * @brief Logs a streamable payload at the requested severity.
 * @param severity Severity level for the emitted console log event.
 * @param streamer Streamable value/expression converted using operator<<.
 *
 * Usage: logging::log(severity, ... << ... << ...);
 */
template <typename Streamer>
inline void log(EventSeverity severity, Streamer&& streamer) {
  std::ostringstream oss;
  oss << std::forward<Streamer>(streamer);
  EventSink::instance().log(severity, oss.str());
}

}  // namespace spatial_atlas::logging
