#pragma once

#include <chrono>
#include <string>

#include <fmt/chrono.h>

namespace spatial_atlas::logging {

// Time
// Monotonic clock for measuring durations, since it's guaranteed not to jump around like system_clock can.
using MonotonicClock = std::chrono::steady_clock;
using MonotonicTimePoint = std::chrono::time_point<MonotonicClock>;
using MonotonicTimeDuration = MonotonicTimePoint::duration;

// System clock for wall time timestamps. Note that this can jump around (e.g. if the system time is adjusted), so it should not be used for
// measuring durations.
using Clock = std::chrono::system_clock;
using TimePoint = std::chrono::time_point<Clock>;
using TimeDuration = TimePoint::duration;

// Uses {fmt} because std::format chrono support is unavailable on Ubuntu 22.04 toolchains.
inline std::string convertToString(const TimePoint& timePoint) {
  using namespace std::chrono;
  const auto secondsSinceEpoch = floor<seconds>(timePoint);
  const auto nanosecondsPart = duration_cast<nanoseconds>(timePoint - secondsSinceEpoch).count();

  return fmt::format("{:%Y-%m-%d %H:%M:%S}.{:09}", secondsSinceEpoch, nanosecondsPart);
}

}  // namespace spatial_atlas::logging
