#pragma once

#include <optional>
#include <string>

namespace spatial_atlas::slam {

enum class InitialGuessMethod {
  kNone = 0,  // NOLINT

  // Identity-based methods
  kIdentityTransform = 1,              // NOLINT
  kIdentityTransformWithAhrsTilt = 2,  // NOLINT
  kIdentityTransformWithImuTilt = 3,   // NOLINT

  // Known trajectory
  kLastState = 10,  // NOLINT

  // Manual inputs
  kManualPose = 20,  // NOLINT

  // Absolute references
  kGnss = 30,  // NOLINT

  // Place recognition methods
  kVisualPlaceRecognition = 40,      // NOLINT
  kPointCloudPlaceRecognition = 45,  // NOLINT
};

std::string convertToString(InitialGuessMethod method);

std::optional<InitialGuessMethod> parseInitialGuessMethodFromString(const std::string& initialGuessMethodString);

}  // namespace spatial_atlas::slam
