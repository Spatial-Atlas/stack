#pragma once

#include <string>

#include "logging/typedefs.hpp"

namespace spatial_atlas::logging {

struct LatencyMeasurement {
  std::string identifier_;
  MonotonicTimeDuration value_{MonotonicTimeDuration::zero()};
};

}  // namespace spatial_atlas::logging
