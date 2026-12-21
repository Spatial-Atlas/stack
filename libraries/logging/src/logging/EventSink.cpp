#include "logging/EventSink.hpp"

#include <iostream>
#include <iterator>
#include <string_view>

#include "logging/StdoutEventSinkBackend.hpp"

namespace spatial_atlas::logging {

static std::string applyWatermark(const std::string& message) {
  constexpr std::string_view kWatermark{SPATIAL_ATLAS_LOG_WATERMARK};
  if (kWatermark.empty()) {
    return message;
  }

  return "<" + std::string(kWatermark) + "> " + message;
}

thread_local std::string threadLocalEventSinkContextId;

EventSink::EventSink() {
  setBackend(std::make_unique<StdoutEventSinkBackend>());
}

EventSink& EventSink::instance() {
  static EventSink instance;
  return instance;
}

void EventSink::setBackend(std::unique_ptr<IEventSinkBackend> backend) {
  std::lock_guard<std::mutex> lock(mutex_);
  defaultContextId_ = kFallbackContextId_;
  backendsByContext_[defaultContextId_] = std::move(backend);
}

void EventSink::setBackendForContext(const std::string& contextId, std::unique_ptr<IEventSinkBackend> backend) {
  std::lock_guard<std::mutex> lock(mutex_);
  const std::string resolvedContextId = contextId.empty() ? kFallbackContextId_ : contextId;
  backendsByContext_[resolvedContextId] = std::move(backend);
  defaultContextId_ = resolvedContextId;
}

void EventSink::append(const std::string& identifier, LatencyMeasurement&& event) {
  std::lock_guard<std::mutex> lock(mutex_);
  const std::string contextId = resolveContextIdForCurrentThread();
  pendingEventsByContext_[contextId][identifier].emplace_back(std::move(event));
}

void EventSink::flush(const std::string& identifier) {
  std::lock_guard<std::mutex> lock(mutex_);

  const std::string contextId = resolveContextIdForCurrentThread();
  auto backendIt = backendsByContext_.find(contextId);
  if (backendIt == backendsByContext_.end() || !(backendIt->second)) {
    return;
  }

  auto pendingByContextIt = pendingEventsByContext_.find(contextId);
  if (pendingByContextIt == pendingEventsByContext_.end()) {
    return;
  }

  auto pendingEventsIt = pendingByContextIt->second.find(identifier);
  if (pendingEventsIt == pendingByContextIt->second.end()) {
    return;
  }
  std::vector<LatencyMeasurement> events{std::move(pendingEventsIt->second)};
  pendingByContextIt->second.erase(pendingEventsIt);

  backendIt->second->publish(identifier, events);
}

void EventSink::log(EventSeverity severity, const std::string& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  const std::string contextId = resolveContextIdForCurrentThread();
  auto backendIt = backendsByContext_.find(contextId);
  if (backendIt == backendsByContext_.end() || !(backendIt->second)) {
    return;
  }

  backendIt->second->log(ConsoleLogEvent{severity, Clock::now(), applyWatermark(message)});
}

std::string EventSink::setContextForCurrentThread(std::string contextId) {
  std::string previousContextId = threadLocalEventSinkContextId;
  threadLocalEventSinkContextId = contextId.empty() ? kFallbackContextId_ : std::move(contextId);
  return previousContextId;
}

void EventSink::restoreContextForCurrentThread(const std::string& previousContextId) {
  threadLocalEventSinkContextId = previousContextId;
}

std::string EventSink::resolveContextIdForCurrentThread() const {
  if (threadLocalEventSinkContextId.empty()) {
    return defaultContextId_;
  }
  return threadLocalEventSinkContextId;
}

}  // namespace spatial_atlas::logging
