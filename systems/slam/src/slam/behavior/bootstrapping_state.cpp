#include "slam/behavior/bootstrapping_state.hpp"

#include <logging/EventSink.hpp>

namespace spatial_atlas::slam::behavior {

bool bootstrapMap(const PointCloudStamped& pointCloud, const Trajectory& trajectory, Map& map) {
  auto initialGuess = trajectory.fetchLatest();
  if (!initialGuess.has_value()) {
    logging::log(EventSeverity::kWarning, "Trajectory is empty; cannot bootstrap map");
    return false;
  }

  return map.addPoints(initialGuess.value(), pointCloud);
}

}  // namespace spatial_atlas::slam::behavior
