#pragma once

#include <utility>
#include <variant>

#include <slam/data_structures/typedefs.hpp>
#include <slam/enumerations/OperationMode.hpp>

namespace spatial_atlas::wayfinder_api {

/** @brief Selects GNSS as the source of the relocalization initial guess. */
struct GnssInitialGuess {};

/** @brief Supplies the robot pose in the map frame as the relocalization initial guess. */
struct ManualInitialGuess {
  slam::TransformSe3 T_map_robot_;
};

/** @brief Initial-guess alternatives supported by the relocalization workflow. */
using RelocalizationInitialGuess = std::variant<GnssInitialGuess, ManualInitialGuess>;

/** @brief Configuration for relocalizing in a previously loaded map. */
struct RelocalizationOptions {
  /**
   * @param initialGuess Required source or value of the relocalization initial guess.
   * @param operationMode SLAM operation mode to enter after relocalization.
   */
  explicit RelocalizationOptions(RelocalizationInitialGuess initialGuess,
                                 slam::OperationMode operationMode = slam::OperationMode::kLocalization)
      : operationMode_(operationMode), initialGuess_(std::move(initialGuess)) {
  }

  /** @brief SLAM operation mode to enter after relocalization. */
  slam::OperationMode operationMode_;
  /** @brief Initial-guess source or manually supplied transform. */
  RelocalizationInitialGuess initialGuess_;
};

}  // namespace spatial_atlas::wayfinder_api
