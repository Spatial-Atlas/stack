#include "slam/enumerations/InitialGuessMethod.hpp"

#include <logging/EventSink.hpp>

namespace spatial_atlas::slam {

std::string convertToString(const InitialGuessMethod method) {
  switch (method) {
    case InitialGuessMethod::kNone:
      return "None";
    case InitialGuessMethod::kIdentityTransform:
      return "IdentityTransform";
    case InitialGuessMethod::kIdentityTransformWithAhrsTilt:
      return "IdentityTransformWithAhrsTilt";
    case InitialGuessMethod::kIdentityTransformWithImuTilt:
      return "IdentityTransformWithImuTilt";
    case InitialGuessMethod::kLastState:
      return "LastState";
    case InitialGuessMethod::kManualPose:
      return "ManualPose";
    case InitialGuessMethod::kGnss:
      return "Gnss";
    case InitialGuessMethod::kVisualPlaceRecognition:
      return "VisualPlaceRecognition";
    case InitialGuessMethod::kPointCloudPlaceRecognition:
      return "PointCloudPlaceRecognition";
    default:
      return "Unknown";
  }
}

std::optional<InitialGuessMethod> parseInitialGuessMethodFromString(const std::string& initialGuessMethodString) {
  if (initialGuessMethodString == "None") {
    return InitialGuessMethod::kNone;
  }
  if (initialGuessMethodString == "IdentityTransform") {
    return InitialGuessMethod::kIdentityTransform;
  }
  if (initialGuessMethodString == "IdentityTransformWithAhrsTilt") {
    return InitialGuessMethod::kIdentityTransformWithAhrsTilt;
  }
  if (initialGuessMethodString == "IdentityTransformWithImuTilt" || initialGuessMethodString == "IdentityTransformWithTiltFromImu") {
    return InitialGuessMethod::kIdentityTransformWithImuTilt;
  }
  if (initialGuessMethodString == "LastState") {
    return InitialGuessMethod::kLastState;
  }
  if (initialGuessMethodString == "ManualPose") {
    return InitialGuessMethod::kManualPose;
  }
  if (initialGuessMethodString == "Gnss") {
    return InitialGuessMethod::kGnss;
  }
  if (initialGuessMethodString == "VisualPlaceRecognition") {
    return InitialGuessMethod::kVisualPlaceRecognition;
  }
  if (initialGuessMethodString == "PointCloudPlaceRecognition") {
    return InitialGuessMethod::kPointCloudPlaceRecognition;
  }

  logging::log(logging::EventSeverity::kError, "Invalid initial guess method: '" + initialGuessMethodString +
                                                   "'. Supported values are: None, IdentityTransform, "
                                                   "IdentityTransformWithAhrsTilt, IdentityTransformWithImuTilt, LastState, "
                                                   "ManualPose, Gnss, VisualPlaceRecognition, PointCloudPlaceRecognition.");
  return std::nullopt;
}

}  // namespace spatial_atlas::slam
