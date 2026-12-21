#pragma once

#include <memory>
#include <string>
#include <vector>

#include "logging/EventSink.hpp"
#include "logging/IEventSinkBackend.hpp"

namespace spatial_atlas::logging::testing {

class RecordingEventSinkBackend final : public IEventSinkBackend {
 public:
  void publish(const std::string& identifier, const std::vector<LatencyMeasurement>& events) override {
    aggregateIdentifiers_.push_back(identifier);
    aggregatedMeasurements_.push_back(events);
  }

  void log(const ConsoleLogEvent& event) override {
    consoleEvents_.push_back(event);
  }

  std::vector<std::string> aggregateIdentifiers_;
  std::vector<std::vector<LatencyMeasurement>> aggregatedMeasurements_;
  std::vector<ConsoleLogEvent> consoleEvents_;
};

inline RecordingEventSinkBackend& configureEventSinkWithRecordingBackend() {
  auto backend = std::make_unique<RecordingEventSinkBackend>();
  RecordingEventSinkBackend* backendPtr = backend.get();
  EventSink::instance().setBackend(std::move(backend));
  return *backendPtr;
}

inline bool hasLogMessageFragment(const std::vector<ConsoleLogEvent>& events, EventSeverity severity, const std::string& expectedFragment) {
  for (const auto& event : events) {
    if (event.severity_ != severity) {
      continue;
    }

    if (event.message_.find(expectedFragment) != std::string::npos) {
      return true;
    }
  }

  return false;
}

}  // namespace spatial_atlas::logging::testing
