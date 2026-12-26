#include "slam/TrajectoryFusion.hpp"

#include <cmath>
#include <sstream>
#include <utility>

#include <logging/EventSink.hpp>
#include <logging/ScopedEventTimer.hpp>

#include "slam/kinematics/CoordinateFramesManager.hpp"

namespace spatial_atlas::slam {

TransformSe3 composeEnuMeasurementIntoTransform(const GnssEnuStamped& enuGnssMeasurement, const std::string& gnssFrameId,
                                                const Quaternion& R_enu_gnss) {
  TransformSe3 T_enu_gnss(CoordinateFramesManager::instance().coordinateFrames().enuFrameId_, gnssFrameId);
  T_enu_gnss.translation_ = enuGnssMeasurement.t_enu_gnss_.cast<float>();
  T_enu_gnss.rotation_ = R_enu_gnss.normalized();
  return T_enu_gnss;
}

bool TrajectoryFusion::isMeasurementFresh(const TimePoint& measurementStamp, const TimePoint& decisionStamp,
                                          const TimeDuration& freshnessThreshold) {
  if (measurementStamp > decisionStamp) {
    return true;
  }
  return (decisionStamp - measurementStamp) <= freshnessThreshold;
}

FusionMaster TrajectoryFusion::determineFusionMaster(const FusionMaster currentFusionMaster,
                                                     const std::optional<TimePoint>& lastValidDualGnssStamp,
                                                     const std::optional<TimePoint>& lastValidSlamStamp,
                                                     const std::optional<TimePoint>& lastFusionMasterSwitchStamp,
                                                     const TimePoint& decisionStamp) const {
  if (!lastValidDualGnssStamp.has_value() && !lastValidSlamStamp.has_value()) {
    // No measurement has been received yet, fusion master remains none.
    return FusionMaster::kNone;
  }

  const bool gnssIsFresh{lastValidDualGnssStamp.has_value() && isMeasurementFresh(lastValidDualGnssStamp.value(), decisionStamp,
                                                                                  parameters_.fusionMasterGnssFreshnessThreshold_)};
  const bool slamIsFresh{lastValidSlamStamp.has_value() &&
                         isMeasurementFresh(lastValidSlamStamp.value(), decisionStamp, parameters_.fusionMasterSlamFreshnessThreshold_)};
  const bool masterIsStale{(currentFusionMaster == FusionMaster::kGnss && !gnssIsFresh) ||
                           (currentFusionMaster == FusionMaster::kSlam && !slamIsFresh)};
  const bool allModalitiesAreFresh{gnssIsFresh && slamIsFresh};

  // Determine candidate fusion master based on freshness of measurements.
  FusionMaster candidateMaster{currentFusionMaster};
  if (gnssIsFresh) {
    // If GNSS is fresh, it takes priority as fusion master over SLAM.
    candidateMaster = FusionMaster::kGnss;
  } else {
    if (slamIsFresh) {
      candidateMaster = FusionMaster::kSlam;
    } else {
      candidateMaster = FusionMaster::kNone;
    }
  }

  if (candidateMaster == currentFusionMaster) {
    // If the candidate hasn't changed, just return the same value.
    return currentFusionMaster;
  }

  // Write log if fusion master is switching.
  const std::string fromMaster{convertToString(currentFusionMaster)};
  const std::string toMaster{convertToString(candidateMaster)};

  // Skip switching if minimum dwell time has not been respected since last switch.
  const bool minimumDwellTimeRespected{!lastFusionMasterSwitchStamp.has_value() ||
                                       (decisionStamp - lastFusionMasterSwitchStamp.value()) >= parameters_.fusionMasterMinDwellTime_};
  if (!minimumDwellTimeRespected && !masterIsStale && allModalitiesAreFresh) {
    return currentFusionMaster;
  }

  logging::log(EventSeverity::kInfo, "Switched fusion master from " + fromMaster + " to " + toMaster +
                                         ". Freshness status: gnss=" + std::string(gnssIsFresh ? "true" : "false") +
                                         ", slam=" + std::string(slamIsFresh ? "true" : "false") + ".");

  return candidateMaster;
}

std::optional<GeodeticAnchor> TrajectoryFusion::geodeticAnchor() const {
  return geodeticAnchor_;
}

bool TrajectoryFusion::setGeodeticAnchor(const GeodeticAnchor& geodeticAnchor) {
  geodeticAnchor_ = geodeticAnchor;
  // TODO We have an optional owning another optional, this needs to be fixed
  if (geodeticAnchor.T_enu_map_.has_value()) {
    error_T_map_ = TransformSe3(geodeticAnchor.T_enu_map_->childFrameId_, geodeticAnchor.T_enu_map_->childFrameId_);
    error_T_map_.setIdentity();
  }
  return true;
}

GenericOperationMode TrajectoryFusion::operationMode() const {
  return operationMode_;
}

bool TrajectoryFusion::setOperationMode(const GenericOperationMode operationMode) {
  operationMode_ = operationMode;

  return true;
}

FusionAnchoringMode TrajectoryFusion::fusionAnchoringMode() const {
  return fusionAnchoringMode_;
}

bool TrajectoryFusion::setFusionAnchoringMode(const FusionAnchoringMode fusionAnchoringMode) {
  fusionAnchoringMode_ = fusionAnchoringMode;

  return true;
}

FusionMaster TrajectoryFusion::fusionMaster() const {
  return fusionMaster_;
}

const sensors::SensorSuiteConfig& TrajectoryFusion::sensorsConfiguration() const {
  return sensorsConfiguration_;
}

const Trajectory& TrajectoryFusion::trajectory() const {
  return fusedTrajectory_;
}

std::optional<TransformSe3> TrajectoryFusion::compute_error_T_Map(const TrajPoint& gnssTrajPoint_enu_robot) const {
  if (!geodeticAnchor_.has_value() || !geodeticAnchor_->T_enu_map_.has_value()) {
    logging::log(EventSeverity::kDebug, "Cannot compute error_T_map because static geodetic T_enu_map is not initialized yet.");
    return std::nullopt;
  }

  const auto slamTrajPoint_map_robot = slamTrajectory_map_robot_.fetchByStampOrInterpolate(gnssTrajPoint_enu_robot.stamp_);
  if (!slamTrajPoint_map_robot.has_value()) {
    logging::log(EventSeverity::kDebug,
                 "Cannot compute error_T_map because no buffered SLAM trajectory point exists at the GNSS timestamp.");
    return std::nullopt;
  }

  const auto coordinateFrames = CoordinateFramesManager::instance().coordinateFrames();
  TransformSe3 T_map_base = TrajPoint::convertToTransformSe3(slamTrajPoint_map_robot.value());
  if (T_map_base.childFrameId_ != coordinateFrames.baseFrameId_) {
    const auto T_slamRobot_base =
        CoordinateFramesManager::instance().lookupStaticTransform(T_map_base.childFrameId_, coordinateFrames.baseFrameId_);
    if (!T_slamRobot_base.has_value()) {
      logging::log(EventSeverity::kWarning, "Cannot compute error_T_map because no static transform exists from SLAM robot frame '" +
                                                T_map_base.childFrameId_ + "' to base frame '" + coordinateFrames.baseFrameId_ + "'.");
      return std::nullopt;
    }
    T_map_base = T_map_base * T_slamRobot_base.value();
  }

  const TransformSe3 T_enu_base = TrajPoint::convertToTransformSe3(gnssTrajPoint_enu_robot);
  const TransformSe3& static_T_enu_map = geodeticAnchor_->T_enu_map_.value();
  return static_T_enu_map.inverse() * T_enu_base * T_map_base.inverse();
}

bool TrajectoryFusion::configure(Parameters parameters, sensors::SensorSuiteConfig sensorsConfiguration,
                                 algorithms::TrajectoryEstimatorFactorGraphs::Parameters trajectoryEstimatorParameters,
                                 gnss::DualGnssAligner::Parameters dualGnssAlignerParameters, const std::size_t trajectoryMaxSize) {
  parameters_ = std::move(parameters);
  sensorsConfiguration_ = std::move(sensorsConfiguration);
  operationMode_ = parameters_.initOperationMode_;
  fusionAnchoringMode_ = parameters_.initFusionAnchoringMode_;
  fusionMaster_ = FusionMaster::kGnss;
  fusedTrajectory_.setMaxSize(trajectoryMaxSize);
  slamTrajectory_map_robot_.setMaxSize(trajectoryMaxSize);
  if (!sensorsConfiguration_.gnss_.has_value()) {
    logging::log(EventSeverity::kWarning, "TrajectoryFusion configuration failed: GNSS configuration is required.");
    return false;
  }
  if (sensorsConfiguration_.gnss_->mode_ != sensors::GnssConfig::Mode::kDual) {
    logging::log(EventSeverity::kWarning, "TrajectoryFusion configuration failed: only dual GNSS mode is supported.");
    return false;
  }
  if (!sensorsConfiguration_.gnss_->dualBaselineAxis_.has_value()) {
    logging::log(EventSeverity::kWarning, "TrajectoryFusion configuration failed: dual GNSS mode requires a dual baseline axis.");
    return false;
  }

  if (!trajectoryEstimator_.configure(std::move(trajectoryEstimatorParameters))) {
    logging::log(EventSeverity::kWarning, "TrajectoryFusion configuration failed: Fusor can't be configured.");
    return false;
  }
  if (!dualGnssAligner_.configure(std::move(dualGnssAlignerParameters))) {
    logging::log(EventSeverity::kWarning, "TrajectoryFusion configuration failed: DualGnssAligner can't be configured.");
    return false;
  }

  logging::log(EventSeverity::kDebug, "TrajectoryFusion configured.");
  return true;
}

bool TrajectoryFusion::processImuMeasurement(ImuStamped imuMeasurement) {
  const std::string latencyEventId{"active_estimation"};
  ScopedEventTimer processTimer(EventSink::instance(), latencyEventId, "process_imu");

  if (operationMode_ == GenericOperationMode::kInactive) {
    logging::log(EventSeverity::kDebug, "Skipping IMU measurement because TrajectoryFusion is inactive.");
    return true;
  }

  // Transform IMU measurement to base frame.
  const auto coordinateFrames = CoordinateFramesManager::instance().coordinateFrames();
  if (imuMeasurement.frameId_ != coordinateFrames.baseFrameId_) {
    const auto T_estimation_imu =
        CoordinateFramesManager::instance().lookupStaticTransform(coordinateFrames.baseFrameId_, imuMeasurement.frameId_);
    if (!T_estimation_imu.has_value()) {
      logging::log(EventSeverity::kWarning, "No static transform found from IMU frame '" + imuMeasurement.frameId_ +
                                                "' to estimation frame '" + coordinateFrames.baseFrameId_ + "'.");
      return false;
    }
    if (!imuMeasurement.multiplyOnTheLeft(T_estimation_imu.value())) {
      logging::log(EventSeverity::kWarning, "Failed to transform IMU measurement to estimation frame.");
      return false;
    }
  }

  // Add measurement to buffer.
  if (!imuBuffer_.addMeasurement(std::move(imuMeasurement))) {
    logging::log(EventSeverity::kWarning, "Failed to add IMU measurement to buffer.");
    return false;
  }

  return true;
}

TrajectoryFusion::EstimateResult TrajectoryFusion::processDualGnssMeasurement(GnssLlaStamped gnss1MeasurementInLla,
                                                                              GnssLlaStamped gnss2MeasurementInLla) {
  const std::string latencyEventId{"active_estimation"};
  ScopedEventTimer processTimer(EventSink::instance(), latencyEventId, "process_dual_gnss");

  EstimateResult result;

  if (operationMode_ == GenericOperationMode::kInactive) {
    logging::log(EventSeverity::kDebug, "Skipping dual-GNSS measurement because TrajectoryFusion is inactive.");
    return result;
  }

  if (!isSupportedFixTypeForFusion(gnss1MeasurementInLla.fixType_) || !isSupportedFixTypeForFusion(gnss2MeasurementInLla.fixType_)) {
    logging::log(EventSeverity::kDebug, "Rejecting dual-GNSS measurement because fix quality is unsupported. gnss1_fix_type='" +
                                            std::string(convertToString(gnss1MeasurementInLla.fixType_)) + "', gnss2_fix_type='" +
                                            std::string(convertToString(gnss2MeasurementInLla.fixType_)) +
                                            "'. Supported fix types are gbas_fix, rtk_float and rtk_fix.");
    return result;
  }

  if (!geodeticAnchor_.has_value()) {
    if (fusionAnchoringMode_ == FusionAnchoringMode::kAutoAnchor) {
      geodeticAnchor_ = GeodeticAnchor{
          .geodeticFrameMetadata_ = gnss::initializeGeodeticFrameMetadata(gnss1MeasurementInLla),
          .T_enu_map_ = std::nullopt,
      };
      std::ostringstream oss;
      oss << "Initialized ENU origin from first valid GNSS fix at LLA [" << geodeticAnchor_->geodeticFrameMetadata_.T_lla_enu_.latitudeDeg_
          << ", " << geodeticAnchor_->geodeticFrameMetadata_.T_lla_enu_.longitudeDeg_ << ", "
          << geodeticAnchor_->geodeticFrameMetadata_.T_lla_enu_.altitudeMeters_ << "].";
      logging::log(EventSeverity::kDebug, oss.str());
    } else {
      logging::log(EventSeverity::kDebug,
                   "Dual-GNSS measurement received but geodetic frame metadata is unavailable. Waiting for external anchor to be set.");
      return result;
    }
  }

  const auto coordinateFrames = CoordinateFramesManager::instance().coordinateFrames();
  auto gnss1MeasurementInEnu =
      gnss::convertLlaToEnuGnssMeasurement(gnss1MeasurementInLla, geodeticAnchor_->geodeticFrameMetadata_, coordinateFrames.enuFrameId_);
  auto gnss2MeasurementInEnu =
      gnss::convertLlaToEnuGnssMeasurement(gnss2MeasurementInLla, geodeticAnchor_->geodeticFrameMetadata_, coordinateFrames.enuFrameId_);
  if (!gnss1MeasurementInEnu.has_value() || !gnss2MeasurementInEnu.has_value()) {
    logging::log(EventSeverity::kWarning, "Failed to convert LLA GNSS measurement to ENU.");
    return result;
  }
  result.rawMeasurement_T_enu_gnss1_ = gnss1MeasurementInEnu;
  result.rawMeasurement_T_enu_gnss2_ = gnss2MeasurementInEnu;

  const auto R_enu_base = dualGnssAligner_.estimateOrientationBasedOnDualAntennaPositionsAndIMuAttitude(
      gnss1MeasurementInEnu.value(), gnss2MeasurementInEnu.value(), sensorsConfiguration_.gnss_->dualBaselineAxis_.value(), imuBuffer_);
  if (!R_enu_base.has_value()) {
    logging::log(EventSeverity::kWarning, "Failed to estimate ENU-to-base rotation. Rejecting dual-GNSS measurement.");
    return result;
  }

  const auto T_gnss1_base =
      CoordinateFramesManager::instance().lookupStaticTransform(coordinateFrames.gnss1FrameId_, coordinateFrames.baseFrameId_);
  const auto T_gnss2_base =
      CoordinateFramesManager::instance().lookupStaticTransform(coordinateFrames.gnss2FrameId_, coordinateFrames.baseFrameId_);
  if (!T_gnss1_base.has_value() || !T_gnss2_base.has_value()) {
    return result;
  }

  const Quaternion R_enu_gnss1{R_enu_base.value() * T_gnss1_base->rotation_.inverse()};
  const Quaternion R_enu_gnss2{R_enu_base.value() * T_gnss2_base->rotation_.inverse()};
  TransformSe3 gnss1T_enu_gnss1{
      composeEnuMeasurementIntoTransform(gnss1MeasurementInEnu.value(), coordinateFrames.gnss1FrameId_, R_enu_gnss1.normalized())};
  TransformSe3 gnss2T_enu_gnss2{
      composeEnuMeasurementIntoTransform(gnss2MeasurementInEnu.value(), coordinateFrames.gnss2FrameId_, R_enu_gnss2.normalized())};

  const TransformSe3 gnss1T_enu_base{gnss1T_enu_gnss1 * T_gnss1_base.value()};
  const TransformSe3 gnss2T_enu_base{gnss2T_enu_gnss2 * T_gnss2_base.value()};

  // Determine fusion master
  const TimePoint& stamp{gnss1MeasurementInEnu.value().stamp_};
  lastValidDualGnssStamp_ = stamp;
  const auto previousFusionMaster = fusionMaster_;
  fusionMaster_ = determineFusionMaster(fusionMaster_, lastValidDualGnssStamp_, lastValidSlamStamp_, lastFusionMasterSwitchStamp_, stamp);
  if (fusionMaster_ != previousFusionMaster) {
    lastFusionMasterSwitchStamp_ = stamp;
  }

  switch (fusionMaster_) {
    case FusionMaster::kGnss: {
      logging::log(EventSeverity::kDebug, "Processing dual-GNSS measurement as fusion master to update the factor graph.");

      const auto estimate =
          trajectoryEstimator_.updateFollowingDualGnssMeasurement(stamp, fusedTrajectory_, gnss1T_enu_base, gnss2T_enu_base, imuBuffer_);
      if (!estimate.has_value()) {
        logging::log(EventSeverity::kWarning, "Fusor failed to produce an estimate from the given IMU and dual-GNSS data.");
        return result;
      }

      const auto error_T_map = compute_error_T_Map(estimate.value());
      if (!error_T_map.has_value()) {
        logging::log(EventSeverity::kWarning, "Failed to estimate alignment transform between SLAM and GNSS trajectories.");
        // TODO we need to be able to return false if this computation fails, but it is expected to fail for the first N measurements, hence we might need an actual behavior.
        // return result;
      } else {
        error_T_map_ = error_T_map.value();
      }

      if (!fusedTrajectory_.add(estimate.value())) {
        logging::log(EventSeverity::kWarning, "Failed to add new trajectory point to trajectory. Rejecting estimate.");
        return result;
      }

      // TODO only prune IMU buffer every once in a while
      // Prune IMU buffer
      imuBuffer_.removeOlderThan(stamp - parameters_.maxAgeImuMeasurements_);

      result.TrajPoint_enu_base_ = estimate.value();
      result.success_ = true;

      break;
    }
    case FusionMaster::kSlam: {
      logging::log(EventSeverity::kDebug,
                   "Skipping dual-GNSS measurement as secondary modality measurement to update the factor graph. SLAM is currently the "
                   "fusion master.");
      // Some GNSS receivers have internal convergence/transient behavior, hence we skip them until they are considered good enough to be
      // the fusion master.
      break;
    }
    default: {
      logging::log(EventSeverity::kWarning, "Invalid fusion master. Rejecting dual-GNSS measurement.");
      break;
    }
  }

  return result;
}

TrajectoryFusion::EstimateResult TrajectoryFusion::processSlamTrajPoint_map_robot(const TrajPoint& slamTrajPoint_map_robot) {
  const std::string latencyEventId{"active_estimation"};
  ScopedEventTimer processTimer(EventSink::instance(), latencyEventId, "process_slam_estimate");

  EstimateResult result;
  if (slamTrajectory_map_robot_.empty() || slamTrajPoint_map_robot.stamp_ >= slamTrajectory_map_robot_.fetchLatest()->stamp_) {
    if (!slamTrajectory_map_robot_.add(slamTrajPoint_map_robot)) {
      logging::log(EventSeverity::kWarning, "Failed to add SLAM trajectory point to runtime correction buffer.");
    }
  }

  if (!fusedTrajectory_.empty() && (slamTrajPoint_map_robot.stamp_ < fusedTrajectory_.fetchLatest()->stamp_)) {
    logging::log(EventSeverity::kDebug, "Skipping SLAM factor update: Received pose is too old.");
    return result;
  }

  // Validate geodetic anchor
  if (!geodeticAnchor_.has_value()) {
    logging::log(EventSeverity::kDebug, "Skipping SLAM factor update: geodetic anchor is not initialized yet.");
    return result;
  }
  if (!geodeticAnchor_->T_enu_map_.has_value()) {
    logging::log(EventSeverity::kDebug, "Skipping SLAM factor update: static geodetic T_enu_map is not initialized yet.");
    return result;
  }

  // Compute runtime T_enu_map
  const TransformSe3 runtime_T_enu_map{geodeticAnchor_->T_enu_map_.value() * error_T_map_};
  result.T_enu_map_ = runtime_T_enu_map;

  // Compute slam_T_enu_robot from T_map_robot
  TrajPoint slamTrajPoint_enu_base{slamTrajPoint_map_robot};
  if (!slamTrajPoint_enu_base.multiplyOnTheLeft(runtime_T_enu_map)) {
    logging::log(EventSeverity::kWarning,
                 "Failed to transform SLAM trajectory point from map frame to ENU frame. Rejecting SLAM trajectory point.");
    return result;
  }
  lastValidSlamStamp_ = slamTrajPoint_enu_base.stamp_;

  // Determine fusion master
  const auto previousFusionMaster = fusionMaster_;
  fusionMaster_ = determineFusionMaster(fusionMaster_, lastValidDualGnssStamp_, lastValidSlamStamp_, lastFusionMasterSwitchStamp_,
                                        slamTrajPoint_enu_base.stamp_);
  if (fusionMaster_ != previousFusionMaster) {
    lastFusionMasterSwitchStamp_ = slamTrajPoint_enu_base.stamp_;
  }

  // Process data
  switch (fusionMaster_) {
    case FusionMaster::kGnss: {
      logging::log(EventSeverity::kDebug, "Skipping SLAM update as secondary modality measurement. GNSS is currently the fusion master.");
      break;
    }
    case FusionMaster::kSlam: {
      logging::log(EventSeverity::kDebug, "Processing SLAM trajectory point as fusion master to update the factor graph.");
      const auto estimate = trajectoryEstimator_.updateFollowingSlamPose(fusedTrajectory_, slamTrajPoint_enu_base, imuBuffer_);
      if (!estimate.has_value()) {
        logging::log(EventSeverity::kDebug, "Skipped SLAM pose update in factor graph.");
        return result;
      }

      if (!fusedTrajectory_.add(estimate.value())) {
        logging::log(EventSeverity::kWarning, "Failed to add latest trajectory point with SLAM-updated estimate.");
        return result;
      }

      // Prune IMU buffer
      imuBuffer_.removeOlderThan(slamTrajPoint_map_robot.stamp_ - parameters_.maxAgeImuMeasurements_);
      result.TrajPoint_enu_base_ = estimate;
      result.success_ = true;
      break;
    }
    default: {
      logging::log(EventSeverity::kWarning, "Invalid fusion master. Rejecting SLAM trajectory point.");
      break;
    }
  }

  return result;
}

std::optional<TransformSe3> TrajectoryFusion::estimate_T_enu_mapTransform(const TrajPoint& latestSlamTrajPoint_map_robot) {
  const std::string latencyEventId{"active_estimation"};
  ScopedEventTimer processTimer(EventSink::instance(), latencyEventId, "estimate_T_enu_map");

  if (geodeticAnchor_.has_value() && geodeticAnchor_->T_enu_map_.has_value()) {
    return geodeticAnchor_->T_enu_map_.value();
  }

  const auto TrajPoint_enu_base = fusedTrajectory_.fetchByStampOrInterpolate(latestSlamTrajPoint_map_robot.stamp_);
  if (!TrajPoint_enu_base.has_value()) {
    logging::log(
        EventSeverity::kWarning,
        "Cannot estimate T_enu_map because no ENU trajectory point exists at the SLAM timestamp and interpolation is not possible.");
    return std::nullopt;
  }

  const auto coordinateFrames = CoordinateFramesManager::instance().coordinateFrames();
  TransformSe3 T_map_base = TrajPoint::convertToTransformSe3(latestSlamTrajPoint_map_robot);
  if (T_map_base.childFrameId_ != coordinateFrames.baseFrameId_) {
    const auto T_slamRobot_base =
        CoordinateFramesManager::instance().lookupStaticTransform(T_map_base.childFrameId_, coordinateFrames.baseFrameId_);
    if (!T_slamRobot_base.has_value()) {
      logging::log(EventSeverity::kWarning, "Cannot estimate T_enu_map because no static transform exists from SLAM robot frame '" +
                                                T_map_base.childFrameId_ + "' to base frame '" + coordinateFrames.baseFrameId_ + "'.");
      return std::nullopt;
    }
    T_map_base = T_map_base * T_slamRobot_base.value();
  }

  const TransformSe3 T_enu_base = TrajPoint::convertToTransformSe3(TrajPoint_enu_base.value());
  const TransformSe3 T_enu_map = T_enu_base * T_map_base.inverse();
  if (geodeticAnchor_.has_value()) {
    geodeticAnchor_->T_enu_map_ = T_enu_map;
    error_T_map_ = TransformSe3(T_enu_map.childFrameId_, T_enu_map.childFrameId_);
    error_T_map_.setIdentity();
  }
  logging::log(EventSeverity::kInfo, "Initialized T_enu_map from the first synchronized ENU and SLAM trajectory pair.");
  return T_enu_map;
}

void TrajectoryFusion::reset() {
  trajectoryEstimator_.resetOptimizer();
  fusedTrajectory_.clear();
  slamTrajectory_map_robot_.clear();
  imuBuffer_.clear();
  lastValidDualGnssStamp_.reset();
  lastValidSlamStamp_.reset();
  lastFusionMasterSwitchStamp_.reset();
  error_T_map_.setIdentity();
  geodeticAnchor_.reset();
  fusionMaster_ = FusionMaster::kNone;
}

}  // namespace spatial_atlas::slam
