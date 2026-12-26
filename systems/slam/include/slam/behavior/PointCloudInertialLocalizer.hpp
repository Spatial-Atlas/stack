#pragma once

#include <optional>
#include <string>

#include <kinematics_cpp/TrajPoint.hpp>
#include <kinematics_cpp/Trajectory.hpp>

#include <sensors/ImuStamped.hpp>
#include <sensors/PointCloudStamped.hpp>

#include "slam/algorithms/ImuForwardIntegrator.hpp"
#include "slam/algorithms/PointCloudDeskewer.hpp"
#include "slam/algorithms/PointToPlaneIcp.hpp"
#include "slam/behavior/LocalizationValidator.hpp"
#include "slam/data_structures/Map.hpp"
#include "slam/data_structures/typedefs.hpp"
#include "slam/enumerations/OperationMode.hpp"

namespace spatial_atlas::slam::behavior {

struct LocalizationResult {
  std::optional<TrajPoint> prev_TrajP_map_robot_;
  std::optional<TrajPoint> propagated_TrajP_map_robot_;
  std::optional<TrajPoint> registered_TrajP_map_robot_;
  LocalizationQuality quality_{LocalizationQuality::kOk};
  // Pm::Matches dataAssociations_;
  // Metrics metrics_;
};

bool isMapUsableForLocalization(const Map& map);

// Merge this class with SlamManager, we're building too many layers for no reason.
class PointCloudInertialLocalizer {
 public:
  struct PointCloudFilterResult {
    std::optional<PointCloudStamped> deskewedPointCloud_;
    std::optional<Trajectory> pointCloudDeskewingTrajectory_;
    std::optional<PointCloudStamped> filteredPointCloud_;
  };

  struct Parameters {
    // Point cloud filters
    std::string filtersConfigFilePath_;
    bool pointCloudDeskewingIsEnabled_{true};
  };

  bool configure(Parameters parameters, algorithms::PointCloudDeskewer::Parameters deskewerParameters,
                 algorithms::ImuForwardIntegrator::Parameters imuForwardIntegratorParameters,
                 algorithms::PointToPlaneIcp::Parameters icpParameters, LocalizationValidator::Parameters localizationValidatorParameters);

  std::optional<PointCloudFilterResult> filterInPlace(PointCloudStamped& pointCloud);
  std::optional<PointCloudFilterResult> deskewAndFilterInPlace(PointCloudStamped& pointCloud, const ImuBuffer& imuBuffer);

  LocalizationResult localize(const PointCloudStamped& pointCloud, const ImuBuffer& imuBuffer, const Trajectory& trajectory,
                              const Map& map);
  std::optional<TrajPoint> relocalize(const PointCloudStamped& pointCloud, const TransformSe3& initialGuess_T_map_robot,
                                      const Trajectory& trajectory, const Map& map);

  static bool integratePointsInMap(const PointCloudStamped& pointCloud, const TrajPoint& TrajP_map_robot, Map& map);

  std::optional<LocalizationResult> estimateInLocalizationMode(const PointCloudStamped& pointCloud, const ImuBuffer& imuBuffer,
                                                               const Map& map, Trajectory& trajectory);

  std::optional<LocalizationResult> estimateInLocalizationAndMappingMode(const PointCloudStamped& pointCloud, const ImuBuffer& imuBuffer,
                                                                         Map& map, Trajectory& trajectory);

 private:
  Parameters parameters_;
  LocalizationValidator localizationValidator_;

  algorithms::PointCloudDeskewer deskewer_;
  Pm::DataPointsFilters filters_;
  algorithms::PointToPlaneIcp icp_;
  algorithms::ImuForwardIntegrator imuForwardIntegrator_;
};

}  // namespace spatial_atlas::slam::behavior
