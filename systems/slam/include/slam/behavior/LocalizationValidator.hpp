#pragma once

#include <kinematics_cpp/TrajPoint.hpp>
#include <kinematics_cpp/Trajectory.hpp>

#include "slam/data_structures/typedefs.hpp"
#include "slam/enumerations/LocalizationQuality.hpp"

namespace spatial_atlas::slam::behavior {

class LocalizationValidator {
 public:
  struct Parameters {
    FloatingPointType maxTranslationDeltaToPreviousMeters_{3.0F};
    FloatingPointType maxRotationDeltaToPreviousRad_{1.05F};
    FloatingPointType maxTranslationResidualToPriorMeters_{1.5F};
    FloatingPointType maxOrientationResidualToPriorRad_{0.52F};
    FloatingPointType maxVelocityResidualToPriorMetersPerSecond_{2.0F};
  };

  LocalizationValidator() = default;

  void configure(Parameters parameters);

  LocalizationQuality assessQuality(const TrajPoint& prev_TrajP_map_robot, const TrajPoint& propagated_TrajP_map_robot,
                                    const TrajPoint& registered_TrajP_map_robot) const;

 private:
  Parameters parameters_;
};

}  // namespace spatial_atlas::slam::behavior
