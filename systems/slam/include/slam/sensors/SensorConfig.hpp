#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <type_traits>

namespace spatial_atlas::slam::sensors {

/* Sensor mask definitions */

enum class SensorMask : std::uint8_t {
  kNone = 0U,
  kLidar = 1U << 0U,
  kImu = 1U << 1U,
  kGnss = 1U << 2U,
  kAll = (1U << 0U) | (1U << 1U) | (1U << 2U),
};

SensorMask operator|(SensorMask lhs, SensorMask rhs);
SensorMask operator&(SensorMask lhs, SensorMask rhs);
bool hasRequiredSensor(SensorMask requiredSensorsMask, SensorMask sensorMask);

struct TransportConfigInterface {
  virtual ~TransportConfigInterface() = default;
};

/* Core configurations for each sensor type */

struct LidarConfig {
  enum class CumulativeTimestampType {
    kStartScan,   // NOLINT
    kMiddleScan,  // NOLINT
    kEndScan      // NOLINT
  };

  enum class PointTimestampType {
    kRelativeSeconds,       // NOLINT
    kRelativeMilliseconds,  // NOLINT
    kRelativeMicroseconds   // NOLINT
  };

  enum class DeskewAnchor {
    kStartScan,  // NOLINT
    kEndScan     // NOLINT
  };

  CumulativeTimestampType cummulativeTimestampType_;
  PointTimestampType pointTimestampType_;
  DeskewAnchor deskewAnchor_{DeskewAnchor::kEndScan};
  double frequency_{0.0};
  std::unique_ptr<TransportConfigInterface> transport_;
};

struct ImuConfig {
  enum class GravityDirection {
    kUp,
    kDown,
  };

  enum class FrameConvention {
    kFlu,
    kFrd,
  };

  GravityDirection gravityDirection_{GravityDirection::kUp};
  FrameConvention frameConvention_{FrameConvention::kFlu};
  double gravityMagnitude_{9.80665};
  double frequency_{0.0};
  std::unique_ptr<TransportConfigInterface> transport_;
};

struct GnssConfig {
  enum class Mode {
    kSingle,
    kDual,
  };

  enum class DualBaselineAxis {
    kForward,
    kLateral,
  };

  Mode mode_{Mode::kSingle};
  std::optional<DualBaselineAxis> dualBaselineAxis_;
  double frequency_{0.0};
  std::map<std::string, std::unique_ptr<TransportConfigInterface>> transport_;
};

std::string convertToString(GnssConfig::Mode mode);
std::string convertToString(GnssConfig::DualBaselineAxis baselineAxis);
std::string convertToString(ImuConfig::GravityDirection gravityDirection);
std::string convertToString(ImuConfig::FrameConvention frameConvention);
std::optional<ImuConfig::GravityDirection> parseGravityDirectionFromString(const std::string& gravityDirection);
std::optional<ImuConfig::FrameConvention> parseFrameConventionFromString(const std::string& frameConvention);

struct SensorSuiteConfig {
  std::optional<LidarConfig> lidar_;
  std::optional<ImuConfig> imu_;
  std::optional<GnssConfig> gnss_;
};

}  // namespace spatial_atlas::slam::sensors
