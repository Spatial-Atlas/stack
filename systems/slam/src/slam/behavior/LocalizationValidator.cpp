#include "slam/behavior/LocalizationValidator.hpp"

#include <string>
#include <utility>

#include <logging/EventSink.hpp>

namespace spatial_atlas::slam::behavior {

void LocalizationValidator::configure(Parameters parameters) {
  parameters_ = std::move(parameters);
}

LocalizationQuality LocalizationValidator::assessQuality(const TrajPoint& prev_TrajP_map_robot, const TrajPoint& propagated_TrajP_map_robot,
                                                         const TrajPoint& registered_TrajP_map_robot) const {
  // Check difference against previous state [t=tk-1]
  const FloatingPointType translationDeltaFromPrev{(registered_TrajP_map_robot.translation_ - prev_TrajP_map_robot.translation_).norm()};
  if (translationDeltaFromPrev > parameters_.maxTranslationDeltaToPreviousMeters_) {
    logging::log(EventSeverity::kWarning,
                 "Localization estimate invalid: translation jump is too large. Delta [m]: " + std::to_string(translationDeltaFromPrev) +
                     ", threshold [m]: " + std::to_string(parameters_.maxTranslationDeltaToPreviousMeters_));
    return LocalizationQuality::kDegradedSmallJump;
  }

  const Quaternion orientationDeltaFromPrev{(prev_TrajP_map_robot.rotation_.inverse() * registered_TrajP_map_robot.rotation_).normalized()};
  const FloatingPointType orientationDeltaFromPrevRad{AngleAxis(orientationDeltaFromPrev).angle()};
  if (orientationDeltaFromPrevRad > parameters_.maxRotationDeltaToPreviousRad_) {
    logging::log(EventSeverity::kWarning, "Localization estimate invalid: orientation jump is too large. Delta [rad]: " +
                                              std::to_string(orientationDeltaFromPrevRad) +
                                              ", threshold [rad]: " + std::to_string(parameters_.maxRotationDeltaToPreviousRad_));
    return LocalizationQuality::kDegradedSmallJump;
  }

  // Check difference against predicted state [t=tk]
  const FloatingPointType translationResidualToPredicted{
      (registered_TrajP_map_robot.translation_ - propagated_TrajP_map_robot.translation_).norm()};
  if (translationResidualToPredicted > parameters_.maxTranslationResidualToPriorMeters_) {
    logging::log(EventSeverity::kWarning, "Localization estimate invalid: translation residual to prediction is too large. Residual [m]: " +
                                              std::to_string(translationResidualToPredicted) +
                                              ", threshold [m]: " + std::to_string(parameters_.maxTranslationResidualToPriorMeters_));
    return LocalizationQuality::kRejectedLargeJump;
  }

  const Quaternion orientationResidualToPredicted{
      (propagated_TrajP_map_robot.rotation_.inverse() * registered_TrajP_map_robot.rotation_).normalized()};
  const FloatingPointType orientationResidualToPredictedRad{AngleAxis(orientationResidualToPredicted).angle()};
  if (orientationResidualToPredictedRad > parameters_.maxOrientationResidualToPriorRad_) {
    logging::log(EventSeverity::kWarning,
                 "Localization estimate invalid: orientation residual to prediction is too large. Residual [rad]: " +
                     std::to_string(orientationResidualToPredictedRad) +
                     ", threshold [rad]: " + std::to_string(parameters_.maxOrientationResidualToPriorRad_));
    return LocalizationQuality::kRejectedLargeJump;
  }

  const FloatingPointType velocityResidualToPredicted{
      (registered_TrajP_map_robot.linearVelocity_ - propagated_TrajP_map_robot.linearVelocity_).norm()};
  if (velocityResidualToPredicted > parameters_.maxVelocityResidualToPriorMetersPerSecond_) {
    logging::log(EventSeverity::kWarning, "Localization estimate invalid: velocity residual to predicted is too large. Residual [m/s]: " +
                                              std::to_string(velocityResidualToPredicted) + ", threshold [m/s]: " +
                                              std::to_string(parameters_.maxVelocityResidualToPriorMetersPerSecond_));
    return LocalizationQuality::kRejectedLargeVelocity;
  }

  return LocalizationQuality::kOk;
}

}  // namespace spatial_atlas::slam::behavior
