#pragma once

#include <cstdint>
#include <string>

namespace spatial_atlas::sensors {

enum class GnssFixType : uint8_t {
  kUnknown = 0U,
  kNoFix,
  kFix,
  kSbasFix,
  kGbasFix,
  kDgpsFix,
  kRtkFloat,
  kRtkFix,
};

constexpr bool isSupportedFixTypeForFusion(const GnssFixType fixType) {
  return fixType == GnssFixType::kGbasFix || fixType == GnssFixType::kRtkFloat || fixType == GnssFixType::kRtkFix;
}

inline std::string convertToString(const GnssFixType fixType) {
  switch (fixType) {
    case GnssFixType::kUnknown:
      return "unknown";
    case GnssFixType::kNoFix:
      return "No Fix";
    case GnssFixType::kFix:
      return "Normal fix";
    case GnssFixType::kSbasFix:
      return "Satellite-based augmentation Fix";
    case GnssFixType::kGbasFix:
      return "Ground-base augmentation fix";
    case GnssFixType::kDgpsFix:
      return "Differential GPS fix";
    case GnssFixType::kRtkFloat:
      return "RTK Float";
    case GnssFixType::kRtkFix:
      return "RTK Fix";
    default:
      return "invalid";
  }
}

}  // namespace spatial_atlas::sensors
