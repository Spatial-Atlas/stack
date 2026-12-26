#include "slam/Relocalizer.hpp"

#include <cmath>
#include <utility>

#include <logging/EventSink.hpp>

namespace spatial_atlas::slam {

bool Relocalizer::configure(Parameters parameters) {
  parameters_ = std::move(parameters);
  return true;
}

Relocalizer::Result Relocalizer::relocalize(Trajectory& trajectory, const Map& map, behavior::PointCloudInertialLocalizer& localizer,
                                            const WaitForPointCloudFn& waitForPointCloudFn,
                                            const RetrieveInitialGuessFn& retrieveInitialGuessFn) const {
  Result result;

  // Fetch and clear trajectory
  trajectory.clear();

  // Compute the required success count
  const int requiredSuccesses = static_cast<int>(std::ceil(parameters_.numPointClouds_ * parameters_.requiredSuccessRatio_));

  std::optional<TrajPoint> bestCandidate;
  for (int sampleIndex = 0; sampleIndex < parameters_.numPointClouds_; ++sampleIndex) {
    // Fetch point cloud and the corresponding initial guess.
    const auto pointCloudResult = waitForPointCloudFn();
    if (!pointCloudResult.has_value()) {
      result.statusMessage_ = "Failed to fetch point cloud sample " + std::to_string(sampleIndex + 1) + "/" +
                              std::to_string(parameters_.numPointClouds_) + ": " + pointCloudResult.error();
      return result;
    }
    PointCloudStamped pointCloudInBaseFrame = pointCloudResult.value();

    // Retrieve initial guess from lambda.
    const auto initialGuessResult = retrieveInitialGuessFn(map);
    if (!initialGuessResult.has_value()) {
      result.statusMessage_ = "Failed to fetch initial guess for sample " + std::to_string(sampleIndex + 1) + "/" +
                              std::to_string(parameters_.numPointClouds_) + ": " + initialGuessResult.error();
      return result;
    }
    const auto& initialGuess_T_map_robot = initialGuessResult.value();
    const auto initialGuessTrajPoint = TrajPoint::convertFromTransformSe3(pointCloudInBaseFrame.stamp_, initialGuess_T_map_robot);
    logging::log(EventSeverity::kDebug, "Relocalization sample " + std::to_string(sampleIndex + 1) + "/" +
                                            std::to_string(parameters_.numPointClouds_) + " initialGuess_T_map_robot:");
    logging::log(EventSeverity::kDebug, initialGuess_T_map_robot);

    // Init trajectory of initial guesses.
    if (!result.initialGuessesTrajectory_.add(initialGuessTrajPoint)) {
      logging::log(EventSeverity::kWarning, "Relocalization initial-guesses trajectory is full; dropping candidate initial guess.");
    }

    /* Having reached this point, we are "processing" */
    ++result.processed_;

    // Filter point cloud
    auto pointCloudFilterResult = localizer.filterInPlace(pointCloudInBaseFrame);
    if (!pointCloudFilterResult.has_value() || pointCloudInBaseFrame.points_.getNbPoints() == 0) {
      logging::log(EventSeverity::kWarning, "Failed to relocalize: point cloud filtering produced invalid or empty point cloud.");
      continue;
    }

    // Relocalize, by refining initialGuess_T_map_robot
    const auto relocalizedTrajPoint = localizer.relocalize(pointCloudInBaseFrame, initialGuess_T_map_robot, trajectory, map);
    if (!relocalizedTrajPoint.has_value()) {
      logging::log(EventSeverity::kWarning, "Failed to relocalize: localizer did not return a valid trajectory point.");
      continue;
    }

    // Store best candidate and increment success counter
    bestCandidate = relocalizedTrajPoint;
    ++result.successes_;
    if (!result.registeredTrajectory_.add(relocalizedTrajPoint.value())) {
      logging::log(EventSeverity::kWarning, "Relocalization local trajectory is full; dropping candidate point.");
    }
  }

  // Gate on the number of successes
  if (result.successes_ < requiredSuccesses) {
    result.statusMessage_ = "Relocalization quality gate failed: " + std::to_string(result.successes_) + "/" +
                            std::to_string(result.processed_) +
                            " successful registrations, required >= " + std::to_string(requiredSuccesses) + "/" +
                            std::to_string(parameters_.numPointClouds_) + ".";
    return result;
  }

  // If there's no best candidate leave early.
  if (!bestCandidate.has_value()) {
    result.statusMessage_ = "Failed to relocalize: no successful relocalization candidates.";
    return result;
  }
  result.acceptedInitialGuess_TrajP_map_robot_ = bestCandidate;

  if (!trajectory.add(bestCandidate.value())) {
    logging::log(EventSeverity::kError, "Failed to relocalize: could not seed trajectory with relocalized trajectory point.");
    result.statusMessage_ = "Failed to relocalize: could not seed trajectory with relocalized trajectory point.";
    return result;
  }

  result.quality_ = behavior::LocalizationQuality::kOk;
  result.statusMessage_ = "SLAM relocalized successfully with " + std::to_string(result.successes_) + "/" +
                          std::to_string(result.processed_) + " successful registrations.";
  return result;
}

}  // namespace spatial_atlas::slam
