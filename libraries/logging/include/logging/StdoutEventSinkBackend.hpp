#pragma once

#include <string>
#include <vector>

#include "logging/IEventSinkBackend.hpp"

namespace spatial_atlas::logging {

class StdoutEventSinkBackend final : public IEventSinkBackend {
 public:
  void publish(const std::string& identifier, const std::vector<LatencyMeasurement>& events) override;
  void log(const ConsoleLogEvent& event) override;
};

}  // namespace spatial_atlas::logging
