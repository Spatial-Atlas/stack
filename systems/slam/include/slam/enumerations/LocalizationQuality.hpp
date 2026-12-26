#pragma once

namespace spatial_atlas::slam::behavior {

enum class LocalizationQuality {
  kOk,                              // NOLINT
  kDegradedScarceFeatures,          // NOLINT
  kDegradedSmallJump,               // NOLINT
  kRejectedRegistrationDivergence,  // NOLINT
  kRejectedLargeJump,               // NOLINT
  kRejectedLargeVelocity,           // NOLINT
  kRejectedUninitialized            // NOLINT
};

}