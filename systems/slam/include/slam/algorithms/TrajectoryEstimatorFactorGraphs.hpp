#pragma once

#include <logging/EventSink.hpp>

#include <boost/shared_ptr.hpp>

#include <gtsam/linear/NoiseModel.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/navigation/NavState.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

#include <kinematics_cpp/TrajPoint.hpp>
#include <kinematics_cpp/Trajectory.hpp>

#include <sensors/GnssEnuStamped.hpp>
#include <sensors/ImuStamped.hpp>

#include "slam/data_structures/typedefs.hpp"
#include "slam/sensors/SensorConfig.hpp"

namespace spatial_atlas::slam::algorithms {

struct TrajectoryEstimatorFactorGraphs {
  struct Parameters {
    // Common
    // TODO(imu): Remove duplicated IMU sensor traits from this algorithm parameter struct and depend on
    // sensors::ImuConfig directly for gravity direction, gravity magnitude, and frame convention.
    sensors::ImuConfig::GravityDirection gravityDirection_{sensors::ImuConfig::GravityDirection::kDown};
    double gravityMagnitude_{9.80665};
    double huberThreshold_{1.345};
    size_t marginalizationWindowSize_{100U};
    // Optimization
    double optimizerRelinearizeThreshold_{0.1};
    int optimizerRelinearizeSkip_{1};
    // Initialization
    double initialRollPitchSigmaRad_{0.10};
    double initialYawSigmaRad_{0.10};
    double initialPositionSigmaMeters_{0.01};
    double initialVelocitySigmaMetersPerSecond_{0.50};
    double initialAccelerometerBiasSigma_{0.10};
    double initialGyroscopeBiasSigma_{0.01};
    // GNSS
    double gnssGbasHorizontalSigmaMeters_{0.50};
    double gnssGbasVerticalSigmaMeters_{1.00};
    double gnssRtkFloatHorizontalSigmaMeters_{0.20};
    double gnssRtkFloatVerticalSigmaMeters_{0.40};
    double gnssRtkFixHorizontalSigmaMeters_{0.03};
    double gnssRtkFixVerticalSigmaMeters_{0.06};
    double gnssSigmaLowerBound_{0.01};
    double gnssDualAntennaYawSigmaRadians_{0.05};
    // IMU
    double imuAccelerometerNoiseDensity_{0.02};
    double imuGyroscopeNoiseDensity_{0.01};
    double imuAccelerometerBiasRandomWalkSigma_{0.0002};
    double imuGyroscopeBiasRandomWalkSigma_{0.0002};
    double imuIntegrationSigma_{0.001};
    double imuTiltFactoryFilterSigmaRadians_{0.15};
    size_t minNumberOfImuReadingsForPropagation_{3};
    // SLAM
    double slamPoseTranslationSigmaMeters_{0.2};
    double slamPoseRotationSigmaRadians_{0.15};
    /// Failure detection
    double maxReasonableSpeedMetersPerSecond_{20.0};
    double maxReasonableAccelerometerBias_{0.5};
    double maxReasonableGyroscopeBias_{0.1};
  };

  bool configure(Parameters parameters);

  bool marginalizeAndResetGraph(const gtsam::Pose3& optimizedPose, const gtsam::Vector3& optimizedVelocity,
                                const gtsam::imuBias::ConstantBias& optimizedBias);

  void clearStagingFactors();
  void resetOptimizer();
  std::optional<TrajPoint> resetUsingState(const TimePoint& stamp, const gtsam::NavState& navState,
                                           const gtsam::imuBias::ConstantBias& imuBias);

  // TODO this function should be callable from the outside, with non-GTSAM types.
  std::optional<TrajPoint> initialize(const TimePoint& stamp, const gtsam::Pose3& initialPose, const gtsam::Vector3& initialVelocity);

  // std::optional<TrajPoint> initialize(const TrajPoint& prevTrajPoint);

  // TODO implement a method to configure lever-arm effects, e.g. bodyPsensor for IMU preintegration.

  /* Optimization */
  bool hasDiverged(const gtsam::NavState& navState, const gtsam::imuBias::ConstantBias& imuBias) const;
  std::optional<TrajPoint> optimize(const TimePoint& stamp);

  /* Values */
  bool addValue(const gtsam::NavState& state, const gtsam::imuBias::ConstantBias& bias);

  /* Factors */
  bool addImuFactor(const ImuBuffer& imuBuffer, const Trajectory& trajectory, const TimePoint& targetStamp);
  bool addGnssFactor(const GnssEnuStamped& gnssData);
  bool addSlamPoseFactor(const TrajPoint& slamTrajPoint_enu_base);

  /* Update methods */
  std::optional<TrajPoint> updateFollowingSlamPose(const Trajectory& trajectory, const TrajPoint& slamTrajPoint_enu_base,
                                                   const ImuBuffer& imuBuffer);
  std::optional<TrajPoint> updateFollowingDualGnssMeasurement(const TimePoint& stamp, const Trajectory& trajectory,
                                                              const TransformSe3& gnss1_T_enu_base, const TransformSe3& gnss2_T_enu_base,
                                                              const ImuBuffer& imuBuffer);

  Parameters parameters_;

  // Counters
  size_t numValues_{0u};

  // Noise models
  gtsam::noiseModel::Diagonal::shared_ptr priorPoseNoise_;
  gtsam::noiseModel::Base::shared_ptr priorVelocityNoise_;
  gtsam::noiseModel::Diagonal::shared_ptr priorImuBiasNoise_;
  gtsam::noiseModel::Base::shared_ptr gnssGbasNoiseModel_;
  gtsam::noiseModel::Base::shared_ptr gnssRtkFixNoiseModel_;
  gtsam::noiseModel::Base::shared_ptr gnssRtkFloatNoiseModel_;
  boost::shared_ptr<gtsam::PreintegratedCombinedMeasurements::Params> imuPreintegrationParams_;
  gtsam::noiseModel::Diagonal::shared_ptr geoRotationNoise_;
  gtsam::noiseModel::Diagonal::shared_ptr slamPoseNoise_;

  // Graph
  gtsam::NonlinearFactorGraph graphFactors_;
  gtsam::Values graphValues_;
  gtsam::ISAM2 graphOptimizer_;

  // Cached values
  std::optional<gtsam::Values> lastOptimizedValues_;
};

}  // namespace spatial_atlas::slam::algorithms
