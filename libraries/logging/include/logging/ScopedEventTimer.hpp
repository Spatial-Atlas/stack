#pragma once

#include <chrono>
#include <string>
#include <utility>

#include "logging/EventSink.hpp"
#include "logging/typedefs.hpp"

namespace spatial_atlas::logging {

class ScopedEventTimer {
 public:
  ScopedEventTimer(EventSink& eventSink, std::string eventIdentifier, std::string scopeIdentifier)
      : eventSink_(&eventSink),
        eventIdentifier_(std::move(eventIdentifier)),
        scopeIdentifier_(std::move(scopeIdentifier)),
        startTime_(MonotonicClock::now()) {
  }

  ScopedEventTimer(const ScopedEventTimer&) = delete;
  ScopedEventTimer& operator=(const ScopedEventTimer&) = delete;
  ScopedEventTimer(ScopedEventTimer&&) = delete;
  ScopedEventTimer& operator=(ScopedEventTimer&&) = delete;

  ~ScopedEventTimer() noexcept {
    stop();
  }

 private:
  void stop() noexcept {
    if (!eventSink_) {
      return;
    }

    const MonotonicTimeDuration elapsed{MonotonicClock::now() - startTime_};
    eventSink_->append(eventIdentifier_, LatencyMeasurement{scopeIdentifier_, elapsed});
  }

  EventSink* eventSink_{nullptr};
  std::string eventIdentifier_;
  std::string scopeIdentifier_;
  // Not created until construction to avoid unnecessary overhead if the timer is default-constructed but never used.
  MonotonicTimePoint startTime_;
};

}  // namespace spatial_atlas::logging
