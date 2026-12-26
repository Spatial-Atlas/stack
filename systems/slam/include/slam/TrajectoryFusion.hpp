#pragma once

#include <cstddef>
#include <optional>

#include <kinematics_cpp/TrajPoint.hpp>
#include <kinematics_cpp/Trajectory.hpp>

#include <sensors/GnssEnuStamped.hpp>
#include <sensors/GnssLlaStamped.hpp>
#include <sensors/ImuStamped.hpp>

#include "slam/algorithms/TrajectoryEstimatorFactorGraphs.hpp"
#include "slam/data_structures/GeodeticAnchor.hpp"
#include "slam/enumerations/FusionAnchoringMode.hpp"
#include "slam/enumerations/FusionMaster.hpp"
#include "slam/enumerations/GenericOperationMode.hpp"
#include "slam/gnss/DualGnssAligner.hpp"
#include "slam/gnss/gnss_utilities.hpp"
#include "slam/sensors/SensorConfig.hpp"

namespace spatial_atlas::slam {

class TrajectoryFusion {
 public:
  struct Parameters {
    TimeDuration maxAgeImuMeasurements_{std::chrono::seconds(2)};
    TimeDuration fusionMasterMinDwellTime_{std::chrono::seconds(2)};
    TimeDuration fusionMasterGnssFreshnessThreshold_{std::chrono::seconds(2)};
    TimeDuration fusionMasterSlamFreshnessThreshold_{std::chrono::seconds(2)};
    GenericOperationMode initOperationMode_{GenericOperationMode::kActive};
    FusionAnchoringMode initFusionAnchoringMode_{FusionAnchoringMode::kAutoAnchor};
  };

  struct EstimateResult {
    bool success_{false};
    std::optional<TransformSe3> T_enu_map_;
    std::optional<TrajPoint> TrajPoint_enu_base_;
    std::optional<GnssEnuStamped> rawMeasurement_T_enu_gnss1_;
    std::optional<GnssEnuStamped> rawMeasurement_T_enu_gnss2_;
  };

  std::optional<GeodeticAnchor> geodeticAnchor() const;
  bool setGeodeticAnchor(const GeodeticAnchor& geodeticAnchor);

  GenericOperationMode operationMode() const;
  bool setOperationMode(GenericOperationMode operationMode);

  FusionAnchoringMode fusionAnchoringMode() const;
  bool setFusionAnchoringMode(FusionAnchoringMode fusionAnchoringMode);

  FusionMaster fusionMaster() const;
  const sensors::SensorSuiteConfig& sensorsConfiguration() const;
  const Trajectory& trajectory() const;

  bool configure(Parameters parameters, sensors::SensorSuiteConfig sensorsConfiguration,
                 algorithms::TrajectoryEstimatorFactorGraphs::Parameters trajectoryEstimatorParameters,
                 gnss::DualGnssAligner::Parameters dualGnssAlignerParameters, std::size_t trajectoryMaxSize);

  bool processImuMeasurement(ImuStamped imuMeasurement);
  EstimateResult processDualGnssMeasurement(GnssLlaStamped gnss1Measurement, GnssLlaStamped gnss2Measurement);
  EstimateResult processSlamTrajPoint_map_robot(const TrajPoint& slamTrajPoint_map_robot);
  std::optional<TransformSe3> estimate_T_enu_mapTransform(const TrajPoint& latestSlamTrajPoint_map_robot);

  void reset();

 private:
  static bool isMeasurementFresh(const TimePoint& measurementStamp, const TimePoint& decisionStamp, const TimeDuration& freshnessThreshold);
  FusionMaster determineFusionMaster(FusionMaster currentFusionMaster, const std::optional<TimePoint>& lastValidDualGnssStamp,
                                     const std::optional<TimePoint>& lastValidSlamStamp,
                                     const std::optional<TimePoint>& lastFusionMasterSwitchStamp, const TimePoint& decisionStamp) const;
  std::optional<TransformSe3> compute_error_T_Map(const TrajPoint& gnssTrajPoint_enu_robot) const;

  Parameters parameters_;
  sensors::SensorSuiteConfig sensorsConfiguration_;

  GenericOperationMode operationMode_{GenericOperationMode::kActive};
  FusionAnchoringMode fusionAnchoringMode_{FusionAnchoringMode::kAutoAnchor};

  // Estimation engine.
  algorithms::TrajectoryEstimatorFactorGraphs trajectoryEstimator_;
  FusionMaster fusionMaster_{FusionMaster::kGnss};

  // Trajectories
  Trajectory fusedTrajectory_;
  Trajectory slamTrajectory_map_robot_;

  // Measurement buffers
  ImuBuffer imuBuffer_;
  std::optional<TimePoint> lastValidDualGnssStamp_;
  std::optional<TimePoint> lastValidSlamStamp_;
  std::optional<TimePoint> lastFusionMasterSwitchStamp_;
  TransformSe3 error_T_map_{"map", "map"};

  // One-time transform anchoring map frame in ENU plus geodetic metadata.
  std::optional<GeodeticAnchor> geodeticAnchor_;

  // GNSS baseline-to-heading estimator.
  gnss::DualGnssAligner dualGnssAligner_;
};

}  // namespace spatial_atlas::slam
