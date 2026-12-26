#include "slam/sensors/SensorConfig.hpp"

#include <type_traits>

namespace spatial_atlas::slam::sensors {

SensorMask operator|(const SensorMask lhs, const SensorMask rhs) {
  return static_cast<SensorMask>(static_cast<std::underlying_type_t<SensorMask>>(lhs) |
                                 static_cast<std::underlying_type_t<SensorMask>>(rhs));
}

SensorMask operator&(const SensorMask lhs, const SensorMask rhs) {
  return static_cast<SensorMask>(static_cast<std::underlying_type_t<SensorMask>>(lhs) &
                                 static_cast<std::underlying_type_t<SensorMask>>(rhs));
}

bool hasRequiredSensor(const SensorMask requiredSensorsMask, const SensorMask sensorMask) {
  return (requiredSensorsMask & sensorMask) != SensorMask::kNone;
}

std::string convertToString(const GnssConfig::Mode mode) {
  switch (mode) {
    case GnssConfig::Mode::kSingle:
      return "single";
    case GnssConfig::Mode::kDual:
      return "dual";
  }
  return "unknown";
}

std::string convertToString(const GnssConfig::DualBaselineAxis baselineAxis) {
  switch (baselineAxis) {
    case GnssConfig::DualBaselineAxis::kForward:
      return "forward";
    case GnssConfig::DualBaselineAxis::kLateral:
      return "lateral";
  }
  return "unknown";
}

std::string convertToString(const ImuConfig::GravityDirection gravityDirection) {
  switch (gravityDirection) {
    case ImuConfig::GravityDirection::kUp:
      return "up";
    case ImuConfig::GravityDirection::kDown:
      return "down";
  }
  return "unknown";
}

std::string convertToString(const ImuConfig::FrameConvention frameConvention) {
  switch (frameConvention) {
    case ImuConfig::FrameConvention::kFlu:
      return "flu";
    case ImuConfig::FrameConvention::kFrd:
      return "frd";
  }
  return "unknown";
}

std::optional<ImuConfig::GravityDirection> parseGravityDirectionFromString(const std::string& gravityDirection) {
  if (gravityDirection == convertToString(ImuConfig::GravityDirection::kUp)) {
    return ImuConfig::GravityDirection::kUp;
  }
  if (gravityDirection == convertToString(ImuConfig::GravityDirection::kDown)) {
    return ImuConfig::GravityDirection::kDown;
  }
  return std::nullopt;
}

std::optional<ImuConfig::FrameConvention> parseFrameConventionFromString(const std::string& frameConvention) {
  if (frameConvention == convertToString(ImuConfig::FrameConvention::kFlu)) {
    return ImuConfig::FrameConvention::kFlu;
  }
  if (frameConvention == convertToString(ImuConfig::FrameConvention::kFrd)) {
    return ImuConfig::FrameConvention::kFrd;
  }
  return std::nullopt;
}

}  // namespace spatial_atlas::slam::sensors
