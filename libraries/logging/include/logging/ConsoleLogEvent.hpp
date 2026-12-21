#pragma once

#include <string>

#include "logging/EventSeverity.hpp"
#include "logging/typedefs.hpp"

namespace spatial_atlas::logging {

struct ConsoleLogEvent {
  EventSeverity severity_{EventSeverity::kInfo};
  TimePoint stamp_{Clock::now()};
  std::string message_;
};

}  // namespace spatial_atlas::logging
