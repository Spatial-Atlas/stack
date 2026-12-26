#include "slam/algorithms/TrajectoryEstimatorFactorGraphs.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <optional>
#include <sstream>

#include <gtsam/geometry/Point3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/LossFunctions.h>
#include <gtsam/linear/linearExceptions.h>
#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/slam/PoseRotationPrior.h>

#include <slam/kinematics/CoordinateFramesManager.hpp>

namespace spatial_atlas::slam::algorithms {

// TODO
// 1. Remove all type casts
// 2. Improve frame handling
// 3. Estimate initial attitude and IMU biases
// 4. Encapsulate result extraction
// 5. Compute latency
// 6. Output interpolated gyroscope readings as angular velocity

gtsam::NavState convertTrajPointToGtsamNavState(const TrajPoint& trajPoint) {
  gtsam::Pose3 pose(gtsam::Quaternion(trajPoint.rotation_.cast<double>()), gtsam::Point3(trajPoint.translation_.cast<double>()));
  gtsam::Velocity3 velocity(trajPoint.linearVelocity_.cast<double>());

  return gtsam::NavState(pose, velocity);
}

TrajPoint convertEstimatesToTrajPoint(const gtsam::NavState& navState, const gtsam::imuBias::ConstantBias& imuBias, const TimePoint stamp,
                                      const std::string& inertialFrameId, const std::string& robotFrameId) {
  const auto& pose = navState.pose();
  const auto& linearVelocity = navState.v();
  const gtsam::Quaternion rotation{pose.rotation().toQuaternion()};
  const auto& translation = pose.translation();
  const auto& accelerometerBias = imuBias.accelerometer();
  const auto& gyroscopeBias = imuBias.gyroscope();
  // TODO use actual gyroscope readings
  const gtsam::Vector3 angularVelocity = gtsam::Vector3::Zero();

  return TrajPoint(stamp, inertialFrameId, robotFrameId, translation.cast<float>(), rotation.normalized().cast<float>(),
                   linearVelocity.cast<float>(), angularVelocity.cast<float>(), accelerometerBias.cast<float>(),
                   gyroscopeBias.cast<float>());
}

gtsam::Point3 convertEnuGnssToGtsamPoint3(const GnssEnuStamped& gnssData) {
  return gtsam::Point3(gnssData.t_enu_gnss_.cast<double>());
}

bool TrajectoryEstimatorFactorGraphs::configure(Parameters parameters) {
  // Own copy of parameters to avoid dangling references and allow for move semantics.
  parameters_ = std::move(parameters);
  resetOptimizer();

  /* Noise models */
  // Prior.
  const gtsam::Vector6 priorPoseSigmas =
      (gtsam::Vector(6) << parameters_.initialRollPitchSigmaRad_, parameters_.initialRollPitchSigmaRad_, parameters_.initialYawSigmaRad_,
       parameters_.initialPositionSigmaMeters_, parameters_.initialPositionSigmaMeters_, parameters_.initialPositionSigmaMeters_)
          .finished();
  priorPoseNoise_ = gtsam::noiseModel::Diagonal::Sigmas(priorPoseSigmas);
  priorVelocityNoise_ = gtsam::noiseModel::Isotropic::Sigma(3, parameters_.initialVelocitySigmaMetersPerSecond_);
  const gtsam::Vector6 priorBiasSigmas =
      (gtsam::Vector(6) << parameters_.initialAccelerometerBiasSigma_, parameters_.initialAccelerometerBiasSigma_,
       parameters_.initialAccelerometerBiasSigma_, parameters_.initialGyroscopeBiasSigma_, parameters_.initialGyroscopeBiasSigma_,
       parameters_.initialGyroscopeBiasSigma_)
          .finished();
  priorImuBiasNoise_ = gtsam::noiseModel::Diagonal::Sigmas(priorBiasSigmas);

  // GNSS by fix quality.
  const gtsam::Vector3 gbasSigmas(parameters_.gnssGbasHorizontalSigmaMeters_, parameters_.gnssGbasHorizontalSigmaMeters_,
                                  parameters_.gnssGbasVerticalSigmaMeters_);
  const auto baseGbasNoiseModel = gtsam::noiseModel::Diagonal::Sigmas(gbasSigmas);
  gnssGbasNoiseModel_ =
      gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(parameters_.huberThreshold_), baseGbasNoiseModel);

  const gtsam::Vector3 rtkFloatSigmas(parameters_.gnssRtkFloatHorizontalSigmaMeters_, parameters_.gnssRtkFloatHorizontalSigmaMeters_,
                                      parameters_.gnssRtkFloatVerticalSigmaMeters_);
  const auto baseRtkFloatNoiseModel = gtsam::noiseModel::Diagonal::Sigmas(rtkFloatSigmas);
  gnssRtkFloatNoiseModel_ =
      gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(parameters_.huberThreshold_), baseRtkFloatNoiseModel);

  const gtsam::Vector3 rtkFixSigmas(parameters_.gnssRtkFixHorizontalSigmaMeters_, parameters_.gnssRtkFixHorizontalSigmaMeters_,
                                    parameters_.gnssRtkFixVerticalSigmaMeters_);
  const auto baseRtkFixNoiseModel = gtsam::noiseModel::Diagonal::Sigmas(rtkFixSigmas);
  gnssRtkFixNoiseModel_ =
      gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(parameters_.huberThreshold_), baseRtkFixNoiseModel);

  // IMU
  if (parameters_.gravityDirection_ == sensors::ImuConfig::GravityDirection::kDown) {
    imuPreintegrationParams_ = gtsam::PreintegratedCombinedMeasurements::Params::MakeSharedD(parameters_.gravityMagnitude_);
    logging::log(EventSeverity::kDebug, "TrajectoryEstimatorFactorGraphs configured with gravity direction 'down'.");
  } else {
    imuPreintegrationParams_ = gtsam::PreintegratedCombinedMeasurements::Params::MakeSharedU(parameters_.gravityMagnitude_);
    logging::log(EventSeverity::kDebug, "TrajectoryEstimatorFactorGraphs configured with gravity direction 'up'.");
  }
  imuPreintegrationParams_->accelerometerCovariance = gtsam::I_3x3 * std::pow(parameters_.imuAccelerometerNoiseDensity_, 2);
  imuPreintegrationParams_->gyroscopeCovariance = gtsam::I_3x3 * std::pow(parameters_.imuGyroscopeNoiseDensity_, 2);
  imuPreintegrationParams_->integrationCovariance = gtsam::I_3x3 * std::pow(parameters_.imuIntegrationSigma_, 2);
  imuPreintegrationParams_->biasAccCovariance = gtsam::I_3x3 * std::pow(parameters_.imuAccelerometerBiasRandomWalkSigma_, 2);
  imuPreintegrationParams_->biasOmegaCovariance = gtsam::I_3x3 * std::pow(parameters_.imuGyroscopeBiasRandomWalkSigma_, 2);
  imuPreintegrationParams_->omegaCoriolis = gtsam::Vector3::Zero();

  // Geo-referenced rotation (IMU + Dual GNSS)
  const gtsam::Vector3 geoRotationSigmas = (gtsam::Vector(3) << parameters_.imuTiltFactoryFilterSigmaRadians_,
                                            parameters_.imuTiltFactoryFilterSigmaRadians_, parameters_.gnssDualAntennaYawSigmaRadians_)
                                               .finished();
  geoRotationNoise_ = gtsam::noiseModel::Diagonal::Sigmas(geoRotationSigmas);

  // SLAM
  const gtsam::Vector6 slamPoseSigmas =
      (gtsam::Vector(6) << parameters_.slamPoseRotationSigmaRadians_, parameters_.slamPoseRotationSigmaRadians_,
       parameters_.slamPoseRotationSigmaRadians_, parameters_.slamPoseTranslationSigmaMeters_, parameters_.slamPoseTranslationSigmaMeters_,
       parameters_.slamPoseTranslationSigmaMeters_)
          .finished();
  slamPoseNoise_ = gtsam::noiseModel::Diagonal::Sigmas(slamPoseSigmas);

  logging::log(EventSeverity::kDebug, "TrajectoryEstimatorFactorGraphs configured.");

  return true;
}

bool TrajectoryEstimatorFactorGraphs::marginalizeAndResetGraph(const gtsam::Pose3& optimizedPose, const gtsam::Vector3& optimizedVelocity,
                                                               const gtsam::imuBias::ConstantBias& optimizedBias) {
  if (numValues_ == 0U) {
    return true;
  }

  const size_t latestIndex = numValues_ - 1U;
  try {
    const gtsam::SharedNoiseModel updatedPoseNoise{
        gtsam::noiseModel::Gaussian::Covariance(graphOptimizer_.marginalCovariance(gtsam::symbol_shorthand::X(latestIndex)))};
    const gtsam::SharedNoiseModel updatedVelocityNoise{
        gtsam::noiseModel::Gaussian::Covariance(graphOptimizer_.marginalCovariance(gtsam::symbol_shorthand::V(latestIndex)))};
    const gtsam::SharedNoiseModel updatedBiasNoise{
        gtsam::noiseModel::Gaussian::Covariance(graphOptimizer_.marginalCovariance(gtsam::symbol_shorthand::B(latestIndex)))};

    gtsam::ISAM2Params optParameters;
    optParameters.relinearizeThreshold = parameters_.optimizerRelinearizeThreshold_;
    optParameters.relinearizeSkip = parameters_.optimizerRelinearizeSkip_;
    graphOptimizer_ = gtsam::ISAM2(optParameters);
    clearStagingFactors();

    graphFactors_.add(gtsam::PriorFactor<gtsam::Pose3>(gtsam::symbol_shorthand::X(0), optimizedPose, updatedPoseNoise));
    graphFactors_.add(gtsam::PriorFactor<gtsam::Vector3>(gtsam::symbol_shorthand::V(0), optimizedVelocity, updatedVelocityNoise));
    graphFactors_.add(gtsam::PriorFactor<gtsam::imuBias::ConstantBias>(gtsam::symbol_shorthand::B(0), optimizedBias, updatedBiasNoise));
    graphValues_.insert(gtsam::symbol_shorthand::X(0), optimizedPose);
    graphValues_.insert(gtsam::symbol_shorthand::V(0), optimizedVelocity);
    graphValues_.insert(gtsam::symbol_shorthand::B(0), optimizedBias);

    graphOptimizer_.update(graphFactors_, graphValues_);
    clearStagingFactors();
    numValues_ = 1U;
    lastOptimizedValues_ = graphOptimizer_.calculateEstimate();

    logging::log(EventSeverity::kDebug, "TrajectoryEstimatorFactorGraphs marginalized and reset optimizer graph.");
    return true;
  } catch (const std::exception& exception) {
    logging::log(EventSeverity::kWarning,
                 "TrajectoryEstimatorFactorGraphs failed during marginalization reset: " + std::string(exception.what()));
    return false;
  }
}

void TrajectoryEstimatorFactorGraphs::clearStagingFactors() {
  graphFactors_.resize(0);
  graphValues_.clear();
}

void TrajectoryEstimatorFactorGraphs::resetOptimizer() {
  gtsam::ISAM2Params optParameters;
  optParameters.relinearizeThreshold = parameters_.optimizerRelinearizeThreshold_;
  optParameters.relinearizeSkip = parameters_.optimizerRelinearizeSkip_;
  graphOptimizer_ = gtsam::ISAM2(optParameters);

  numValues_ = 0u;
  clearStagingFactors();
  lastOptimizedValues_.reset();
}

std::optional<TrajPoint> TrajectoryEstimatorFactorGraphs::resetUsingState(const TimePoint& stamp, const gtsam::NavState& navState,
                                                                          const gtsam::imuBias::ConstantBias& imuBias) {
  std::ostringstream oss;
  oss << "TrajectoryEstimatorFactorGraphs reset triggered due to diverged optimization state." << " speed_norm=" << navState.v().norm()
      << " m/s" << " accel_bias_norm=" << imuBias.accelerometer().norm() << " gyro_bias_norm=" << imuBias.gyroscope().norm();
  logging::log(EventSeverity::kWarning, oss.str());

  resetOptimizer();

  gtsam::PriorFactor<gtsam::Pose3> priorPoseFactor(gtsam::symbol_shorthand::X(0), navState.pose(), priorPoseNoise_);
  gtsam::PriorFactor<gtsam::Vector3> priorVelocityFactor(gtsam::symbol_shorthand::V(0), navState.v(), priorVelocityNoise_);
  gtsam::PriorFactor<gtsam::imuBias::ConstantBias> priorBiasFactor(gtsam::symbol_shorthand::B(0), imuBias, priorImuBiasNoise_);
  graphFactors_.add(priorPoseFactor);
  graphFactors_.add(priorVelocityFactor);
  graphFactors_.add(priorBiasFactor);

  if (!addValue(navState, imuBias)) {
    logging::log(EventSeverity::kWarning, "Failed to seed optimizer after reset.");
    clearStagingFactors();
    return std::nullopt;
  }

  try {
    graphOptimizer_.update(graphFactors_, graphValues_);
    const gtsam::Values result{graphOptimizer_.calculateEstimate()};
    const gtsam::Pose3 resetPose{result.at<gtsam::Pose3>(gtsam::symbol_shorthand::X(0))};
    const gtsam::Vector3 resetVelocity{result.at<gtsam::Vector3>(gtsam::symbol_shorthand::V(0))};
    const gtsam::imuBias::ConstantBias resetBias{result.at<gtsam::imuBias::ConstantBias>(gtsam::symbol_shorthand::B(0))};

    const auto coordinateFrames = slam::CoordinateFramesManager::instance().coordinateFrames();
    const TrajPoint resetTrajPoint{convertEstimatesToTrajPoint(gtsam::NavState(resetPose, resetVelocity), resetBias, stamp,
                                                               coordinateFrames.enuFrameId_, coordinateFrames.baseFrameId_)};

    numValues_ = 1u;
    clearStagingFactors();
    lastOptimizedValues_ = std::move(result);
    return resetTrajPoint;
  } catch (const std::exception& exception) {
    logging::log(EventSeverity::kWarning, "Optimizer reset failed: " + std::string(exception.what()));
    clearStagingFactors();
    return std::nullopt;
  }
}

bool TrajectoryEstimatorFactorGraphs::hasDiverged(const gtsam::NavState& navState, const gtsam::imuBias::ConstantBias& imuBias) const {
  const double speedNorm{navState.v().norm()};
  const double accelerometerBiasNorm{imuBias.accelerometer().norm()};
  const double gyroscopeBiasNorm{imuBias.gyroscope().norm()};

  if (!std::isfinite(speedNorm) || !std::isfinite(accelerometerBiasNorm) || !std::isfinite(gyroscopeBiasNorm)) {
    logging::log(EventSeverity::kWarning, "Detected non-finite optimization state: " + std::to_string(speedNorm) + " m/s, " +
                                              std::to_string(accelerometerBiasNorm) + " m/s^2, " + std::to_string(gyroscopeBiasNorm) +
                                              " rad/s");
    return true;
  }
  const bool speedDiverged{speedNorm > parameters_.maxReasonableSpeedMetersPerSecond_};
  if (speedDiverged) {
    logging::log(EventSeverity::kWarning, "Detected excessive speed norm: " + std::to_string(speedNorm) + " > " +
                                              std::to_string(parameters_.maxReasonableSpeedMetersPerSecond_));
  }
  const bool accelerometerBiasDiverged{accelerometerBiasNorm > parameters_.maxReasonableAccelerometerBias_};
  if (accelerometerBiasDiverged) {
    logging::log(EventSeverity::kWarning, "Detected excessive accelerometer bias norm: " + std::to_string(accelerometerBiasNorm) + " > " +
                                              std::to_string(parameters_.maxReasonableAccelerometerBias_));
  }
  const bool gyroscopeBiasDiverged{gyroscopeBiasNorm > parameters_.maxReasonableGyroscopeBias_};
  if (gyroscopeBiasDiverged) {
    logging::log(EventSeverity::kWarning, "Detected excessive gyroscope bias norm: " + std::to_string(gyroscopeBiasNorm) + " > " +
                                              std::to_string(parameters_.maxReasonableGyroscopeBias_));
  }
  return speedDiverged || accelerometerBiasDiverged || gyroscopeBiasDiverged;
}

std::optional<TrajPoint> TrajectoryEstimatorFactorGraphs::optimize(const TimePoint& stamp) {
  try {
    // Optimize the graph
    graphOptimizer_.update(graphFactors_, graphValues_);

    // Extract estimate
    const gtsam::Values result{graphOptimizer_.calculateEstimate()};
    const gtsam::Pose3 estimatedPose{result.at<gtsam::Pose3>(gtsam::symbol_shorthand::X(numValues_))};
    const gtsam::Vector3 estimatedVelocity{result.at<gtsam::Vector3>(gtsam::symbol_shorthand::V(numValues_))};
    const gtsam::NavState estimatedNavState{estimatedPose, estimatedVelocity};
    const gtsam::imuBias::ConstantBias estimatedImuBias{result.at<gtsam::imuBias::ConstantBias>(gtsam::symbol_shorthand::B(numValues_))};

    if (hasDiverged(estimatedNavState, estimatedImuBias)) {
      logging::log(EventSeverity::kWarning, "Optimization result failed sanity check.");
      return std::nullopt;
    }

    const auto coordinateFrames = slam::CoordinateFramesManager::instance().coordinateFrames();
    TrajPoint estimatedTrajPoint{convertEstimatesToTrajPoint(estimatedNavState, estimatedImuBias, stamp, coordinateFrames.enuFrameId_,
                                                             coordinateFrames.baseFrameId_)};

    // Update counters
    ++numValues_;
    clearStagingFactors();
    lastOptimizedValues_ = std::move(result);

    if (numValues_ >= parameters_.marginalizationWindowSize_ &&
        !marginalizeAndResetGraph(estimatedPose, estimatedVelocity, estimatedImuBias)) {
      logging::log(EventSeverity::kWarning, "TrajectoryEstimatorFactorGraphs failed to marginalize/reset graph after optimization.");
      return std::nullopt;
    }

    return estimatedTrajPoint;
  } catch (const gtsam::ValuesKeyAlreadyExists& exception) {
    logging::log(EventSeverity::kWarning,
                 "TrajectoryEstimatorFactorGraphs update failed: duplicate key in Values. " + std::string(exception.what()));
    clearStagingFactors();
    return std::nullopt;
  } catch (const gtsam::IndeterminantLinearSystemException& exception) {
    logging::log(EventSeverity::kWarning, "TrajectoryEstimatorFactorGraphs SLAM-pose-only update failed: " + std::string(exception.what()));
    clearStagingFactors();
    return std::nullopt;
  }
}

std::optional<TrajPoint> TrajectoryEstimatorFactorGraphs::initialize(const TimePoint& stamp, const gtsam::Pose3& initialPose,
                                                                     const gtsam::Vector3& initialVelocity) {
  // Add trajectory factors
  gtsam::PriorFactor<gtsam::Pose3> priorPoseFactor(gtsam::symbol_shorthand::X(0), initialPose, priorPoseNoise_);
  gtsam::PriorFactor<gtsam::Vector3> priorVelocityFactor(gtsam::symbol_shorthand::V(0), initialVelocity, priorVelocityNoise_);
  graphFactors_.add(priorPoseFactor);
  graphFactors_.add(priorVelocityFactor);

  // Add IMU bias factors
  gtsam::imuBias::ConstantBias imuBias;
  gtsam::PriorFactor<gtsam::imuBias::ConstantBias> priorBias(gtsam::symbol_shorthand::B(0), imuBias, priorImuBiasNoise_);
  graphFactors_.add(priorBias);

  // Add values to graph
  if (!addValue(gtsam::NavState(initialPose, initialVelocity), imuBias)) {
    logging::log(EventSeverity::kWarning, "Failed to add values for the new state after IMU propagation.");
    return std::nullopt;
  }

  // Optimize graph
  auto optimizedTrajPoint = optimize(stamp);
  if (!optimizedTrajPoint.has_value()) {
    logging::log(EventSeverity::kWarning, "TrajectoryEstimatorFactorGraphs dual-GNSS update failed.");
    return std::nullopt;
  }

  std::ostringstream oss;
  oss << "TrajectoryEstimatorFactorGraphs initialized with the first trajectory point:\n" << optimizedTrajPoint.value();
  logging::log(EventSeverity::kDebug, oss.str());

  return optimizedTrajPoint.value();
}

bool TrajectoryEstimatorFactorGraphs::addValue(const gtsam::NavState& state, const gtsam::imuBias::ConstantBias& bias) {
  // Compute keys
  const auto xKey = gtsam::symbol_shorthand::X(numValues_);
  const auto vKey = gtsam::symbol_shorthand::V(numValues_);
  const auto bKey = gtsam::symbol_shorthand::B(numValues_);

  // Check that the value does not exist yet.
  if (lastOptimizedValues_.has_value()) {
    if (lastOptimizedValues_->exists(xKey) || lastOptimizedValues_->exists(vKey) || lastOptimizedValues_->exists(bKey)) {
      logging::log(EventSeverity::kWarning,
                   "Graph already contains keys for index " + std::to_string(numValues_) + ". Skipping the insertion of duplicate values.");
      return false;
    }
  }
  if (graphValues_.exists(xKey) || graphValues_.exists(vKey) || graphValues_.exists(bKey)) {
    logging::log(EventSeverity::kWarning, "Staged graph values already contain keys for index " + std::to_string(numValues_) +
                                              ". Skipping the insertion of duplicate values.");
    return false;
  }

  // Add value
  graphValues_.insert(xKey, state.pose());
  graphValues_.insert(vKey, state.v());
  graphValues_.insert(bKey, bias);

  return true;
}

bool TrajectoryEstimatorFactorGraphs::addImuFactor(const ImuBuffer& imuBuffer, const Trajectory& trajectory, const TimePoint& targetStamp) {
  // Extract priors
  const auto latestTrajPoint = trajectory.fetchLatest();
  if (!latestTrajPoint.has_value()) {
    logging::log(EventSeverity::kWarning, "Trajectory is empty, can't extract previous IMU biases.");
    return false;
  }

  // Select IMU data in [t_prev_state, t_gnss].
  auto imuMeasurementsUpToTargetStamp = imuBuffer.findMeasurementsInRange(latestTrajPoint->stamp_, targetStamp);
  if (imuMeasurementsUpToTargetStamp.empty()) {
    logging::log(EventSeverity::kWarning, "No IMU data within target range.");
    return false;
  }

  const gtsam::NavState prevState{convertTrajPointToGtsamNavState(latestTrajPoint.value())};
  const gtsam::imuBias::ConstantBias prevBias{latestTrajPoint->accelerometerBias_.cast<double>(),
                                              latestTrajPoint->gyroscopeBias_.cast<double>()};

  // Integrate
  gtsam::PreintegratedCombinedMeasurements preintegrator(imuPreintegrationParams_, prevBias);
  TimePoint prevStamp{latestTrajPoint->stamp_};
  const size_t numReadings{imuMeasurementsUpToTargetStamp.size()};
  size_t numIntegratedReadings{0};
  for (size_t i = 0; i < numReadings; ++i) {
    const auto& imuReading{imuMeasurementsUpToTargetStamp[i]};
    const TimePoint& currStamp{imuReading.stamp_};
    const double dt{std::chrono::duration<double>(currStamp - prevStamp).count()};
    if (dt <= 0.0) {
      logging::log(EventSeverity::kWarning, "IMU integration dt is <= 0. Skipping measurement.");
      continue;
    }

    preintegrator.integrateMeasurement(imuReading.acceleration_.cast<double>(), imuReading.angularVelocity_.cast<double>(), dt);
    prevStamp = currStamp;
    ++numIntegratedReadings;
  }

  // The preintegration loop only integrates up to the last IMU measurement in the range.
  // If the stamp of the last IMU measurement is before the target stamp, we need to do one final propagation to the target stamp.
  if (prevStamp < targetStamp) {
    const auto& imuReading{imuMeasurementsUpToTargetStamp.back()};
    const double dt{std::chrono::duration<double>(targetStamp - prevStamp).count()};
    preintegrator.integrateMeasurement(imuReading.acceleration_.cast<double>(), imuReading.angularVelocity_.cast<double>(), dt);
    ++numIntegratedReadings;
  }

  if (numIntegratedReadings < parameters_.minNumberOfImuReadingsForPropagation_) {
    logging::log(EventSeverity::kWarning,
                 "Not enough IMU measurements integrated for preintegration: " + std::to_string(numIntegratedReadings) +
                     " (including the final integration step if applicable).");
    return false;
  }

  // Add factor
  gtsam::CombinedImuFactor factor(gtsam::symbol_shorthand::X(numValues_ - 1), gtsam::symbol_shorthand::V(numValues_ - 1),
                                  gtsam::symbol_shorthand::X(numValues_), gtsam::symbol_shorthand::V(numValues_),
                                  gtsam::symbol_shorthand::B(numValues_ - 1), gtsam::symbol_shorthand::B(numValues_), preintegrator);
  graphFactors_.add(factor);

  // Propagate state
  const gtsam::NavState propagatedState{preintegrator.predict(prevState, prevBias)};

  // Add values to graph
  if (!addValue(propagatedState, prevBias)) {
    logging::log(EventSeverity::kWarning, "Failed to add values for the new state after IMU propagation.");
    return false;
  }

  return true;
}

bool TrajectoryEstimatorFactorGraphs::addGnssFactor(const GnssEnuStamped& gnssData) {
  // Convert data to GTSAM format
  gtsam::Point3 gnssPoint{convertEnuGnssToGtsamPoint3(gnssData)};

  gtsam::Vector3 baseSigmas;
  gtsam::SharedNoiseModel measurementNoiseModel;
  switch (gnssData.fixType_) {
    case GnssFixType::kGbasFix:
      baseSigmas = gtsam::Vector3(parameters_.gnssGbasHorizontalSigmaMeters_, parameters_.gnssGbasHorizontalSigmaMeters_,
                                  parameters_.gnssGbasVerticalSigmaMeters_);
      measurementNoiseModel = gnssGbasNoiseModel_;
      break;
    case GnssFixType::kRtkFix:
      baseSigmas = gtsam::Vector3(parameters_.gnssRtkFixHorizontalSigmaMeters_, parameters_.gnssRtkFixHorizontalSigmaMeters_,
                                  parameters_.gnssRtkFixVerticalSigmaMeters_);
      measurementNoiseModel = gnssRtkFixNoiseModel_;
      break;
    case GnssFixType::kRtkFloat:
      baseSigmas = gtsam::Vector3(parameters_.gnssRtkFloatHorizontalSigmaMeters_, parameters_.gnssRtkFloatHorizontalSigmaMeters_,
                                  parameters_.gnssRtkFloatVerticalSigmaMeters_);
      measurementNoiseModel = gnssRtkFloatNoiseModel_;
      break;
    default:
      logging::log(EventSeverity::kWarning,
                   "Rejecting GNSS factor with unsupported fix type '" + std::string(convertToString(gnssData.fixType_)) + "'.");
      return false;
  }

  const auto& C_enu = gnssData.positionCovariance_;
  if (C_enu.allFinite() && C_enu(0, 0) > 0.0F && C_enu(1, 1) > 0.0F && C_enu(2, 2) > 0.0F) {
    gtsam::Vector3 gnssSigmas(
        std::max(baseSigmas(0),
                 std::max(static_cast<double>(parameters_.gnssSigmaLowerBound_), std::sqrt(static_cast<double>(C_enu(0, 0))))),
        std::max(baseSigmas(1),
                 std::max(static_cast<double>(parameters_.gnssSigmaLowerBound_), std::sqrt(static_cast<double>(C_enu(1, 1))))),
        std::max(baseSigmas(2),
                 std::max(static_cast<double>(parameters_.gnssSigmaLowerBound_), std::sqrt(static_cast<double>(C_enu(2, 2))))));
    const auto baseNoiseModel = gtsam::noiseModel::Diagonal::Sigmas(gnssSigmas);
    measurementNoiseModel =
        gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(parameters_.huberThreshold_), baseNoiseModel);
  }

  // Add factor
  gtsam::GPSFactor factor(gtsam::symbol_shorthand::X(numValues_), gnssPoint, measurementNoiseModel);
  graphFactors_.add(factor);

  return true;
}

bool TrajectoryEstimatorFactorGraphs::addSlamPoseFactor(const TrajPoint& slamTrajPoint_enu_base) {
  const gtsam::Pose3 slamPose(gtsam::Quaternion(slamTrajPoint_enu_base.rotation_.cast<double>()),
                              gtsam::Point3(slamTrajPoint_enu_base.translation_.cast<double>()));
  gtsam::PriorFactor<gtsam::Pose3> factor(gtsam::symbol_shorthand::X(numValues_), slamPose, slamPoseNoise_);
  graphFactors_.add(factor);
  return true;
}

std::optional<TrajPoint> TrajectoryEstimatorFactorGraphs::updateFollowingSlamPose(const Trajectory& trajectory,
                                                                                  const TrajPoint& slamTrajPoint_enu_base,
                                                                                  const ImuBuffer& imuBuffer) {
  logging::log(EventSeverity::kDebug, "TrajectoryEstimatorFactorGraphs received new SLAM estimate.");

  if (numValues_ == 0U || trajectory.empty()) {
    logging::log(EventSeverity::kDebug, "Skipping SLAM pose update: no trajectory state is available yet.");
    return std::nullopt;
  }

  const TimePoint& stamp{slamTrajPoint_enu_base.stamp_};

  if (!addImuFactor(imuBuffer, trajectory, stamp)) {
    logging::log(EventSeverity::kWarning, "SLAM pose update couldn't add IMU factor.");
    clearStagingFactors();
    return std::nullopt;
  }
  if (!addSlamPoseFactor(slamTrajPoint_enu_base)) {
    logging::log(EventSeverity::kWarning, "SLAM pose update couldn't add SLAM factor.");
    clearStagingFactors();
    return std::nullopt;
  }

  auto optimizedTrajPoint = optimize(stamp);
  if (!optimizedTrajPoint.has_value()) {
    logging::log(EventSeverity::kWarning, "SLAM pose update optimization failed.");
    const gtsam::NavState currState{convertTrajPointToGtsamNavState(slamTrajPoint_enu_base)};
    const gtsam::imuBias::ConstantBias currBias{slamTrajPoint_enu_base.accelerometerBias_.cast<double>(),
                                                slamTrajPoint_enu_base.gyroscopeBias_.cast<double>()};
    return resetUsingState(stamp, currState, currBias);
  }
  return optimizedTrajPoint.value();
}

std::optional<TrajPoint> TrajectoryEstimatorFactorGraphs::updateFollowingDualGnssMeasurement(const TimePoint& stamp,
                                                                                             const Trajectory& trajectory,
                                                                                             const TransformSe3& gnss1_T_enu_base,
                                                                                             const TransformSe3& gnss2_T_enu_base,
                                                                                             const ImuBuffer& imuBuffer) {
  logging::log(EventSeverity::kDebug, "TrajectoryEstimatorFactorGraphs received new dual-GNSS measurement.");

  /* Init estimation if it hasn't been already */
  if (numValues_ == 0u) {
    logging::log(EventSeverity::kWarning,
                 "TrajectoryEstimatorFactorGraphs is not initialized. Initializing with the first trajectory point.");
    gtsam::Pose3 initialPose(gtsam::Quaternion(gnss1_T_enu_base.rotation_.cast<double>()),
                             gtsam::Point3(gnss1_T_enu_base.translation_.cast<double>()));
    const gtsam::Vector3 initialVelocity(0, 0, 0);
    return initialize(stamp, initialPose, initialVelocity);
  }

  /* Estimate for K=1..N */
  if (!addImuFactor(imuBuffer, trajectory, stamp)) {
    logging::log(EventSeverity::kWarning, "Dual GNSS update couldn't integrate IMU.");
    clearStagingFactors();
    return std::nullopt;
  }
  // GNSS1
  {
    gtsam::Vector3 t_enu_base(gnss1_T_enu_base.translation_.cast<double>());
    gtsam::GPSFactor factor(gtsam::symbol_shorthand::X(numValues_), t_enu_base, gnssRtkFloatNoiseModel_);
    graphFactors_.add(factor);
  }
  // GNSS2
  {
    gtsam::Vector3 t_enu_base(gnss2_T_enu_base.translation_.cast<double>());
    gtsam::GPSFactor factor(gtsam::symbol_shorthand::X(numValues_), t_enu_base, gnssRtkFloatNoiseModel_);
    graphFactors_.add(factor);
  }
  // Orientation prior
  {
    gtsam::Rot3 R_enu_base{gnss1_T_enu_base.rotation_.normalized().cast<double>()};
    gtsam::PoseRotationPrior<gtsam::Pose3> priorRotationFactor(gtsam::symbol_shorthand::X(numValues_), R_enu_base, geoRotationNoise_);
    graphFactors_.add(priorRotationFactor);
  }

  // Optimize the graph.
  auto optimizedTrajPoint = optimize(stamp);
  if (!optimizedTrajPoint.has_value()) {
    logging::log(EventSeverity::kWarning, "TrajectoryEstimatorFactorGraphs SLAM update failed.");
    return std::nullopt;
  }
  return optimizedTrajPoint.value();
}

}  // namespace spatial_atlas::slam::algorithms
