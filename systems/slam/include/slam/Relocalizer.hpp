#pragma once

#include <functional>
#include <optional>
#include <string>

#include <tl/expected.hpp>

#include "slam/behavior/PointCloudInertialLocalizer.hpp"
#include "slam/data_structures/Map.hpp"
#include "slam/data_structures/typedefs.hpp"
#include "slam/enumerations/LocalizationQuality.hpp"

namespace spatial_atlas::slam {

class Relocalizer {
 public:
  struct Parameters {
    int numPointClouds_{5};
    double requiredSuccessRatio_{0.8};
  };

  using WaitForPointCloudFn = std::function<tl::expected<PointCloudStamped, std::string>()>;
  using RetrieveInitialGuessFn = std::function<tl::expected<TransformSe3, std::string>(const Map&)>;

  struct Result {
    int processed_{0};
    int successes_{0};
    Trajectory initialGuessesTrajectory_;
    Trajectory registeredTrajectory_;
    std::optional<TrajPoint> acceptedInitialGuess_TrajP_map_robot_;
    behavior::LocalizationQuality quality_{behavior::LocalizationQuality::kRejectedUninitialized};
    std::string statusMessage_;
  };

  bool configure(Parameters parameters);

  Result relocalize(Trajectory& trajectory, const Map& map, behavior::PointCloudInertialLocalizer& localizer,
                    const WaitForPointCloudFn& waitForPointCloudFn, const RetrieveInitialGuessFn& retrieveInitialGuessFn) const;

 private:
  Parameters parameters_;
};

}  // namespace spatial_atlas::slam
