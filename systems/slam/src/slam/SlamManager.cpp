#include "slam/SlamManager.hpp"

#include <chrono>

#include <logging/EventSink.hpp>
#include <logging/ScopedEventTimer.hpp>

#include "slam/behavior/PointCloudInertialLocalizer.hpp"
#include "slam/behavior/bootstrapping_state.hpp"
#include "slam/behavior/initial_guess_search.hpp"
#include "slam/kinematics/CoordinateFramesManager.hpp"

namespace spatial_atlas::slam {

OperationMode SlamManager::operationMode() const {
  return operationMode_;
}

bool SlamManager::setOperationMode(const OperationMode operationMode) {
  std::lock_guard<std::mutex> lock(stateMutex_);
  operationMode_ = operationMode;

  return true;
}

MapIoStatus SlamManager::mapIoStatus() const {
  return mapIoStatus_;
}

bool SlamManager::configure(Parameters parameters, algorithms::PointCloudDeskewer::Parameters deskewerParameters,
                            algorithms::ImuForwardIntegrator::Parameters imuIntegratorParameters,
                            algorithms::PointToPlaneIcp::Parameters icpParameters,
                            voxel_hashing::VoxelHashMapCpu::Parameters voxelHashMapParameters,
                            voxel_hashing::SurfaceNormalEstimator::Parameters mapNormalEstimatorParameters,
                            behavior::PointCloudInertialLocalizer::Parameters localizerParameters,
                            behavior::LocalizationValidator::Parameters localizationValidatorParameters,
                            Relocalizer::Parameters relocalizerParameters, const std::size_t trajectoryMaxSize) {
  parameters_ = std::move(parameters);
  if (!setOperationMode(parameters_.initOperationMode_)) {
    logging::log(EventSeverity::kError, "Failed to set initial operation mode.");
    return false;
  }

  state_.accessTrajectory().setMaxSize(trajectoryMaxSize);
  if (!state_.accessMap().configure(std::move(voxelHashMapParameters), std::move(mapNormalEstimatorParameters))) {
    logging::log(EventSeverity::kError, "Failed to configure map.");
    return false;
  }

  if (!localizer_.configure(std::move(localizerParameters), std::move(deskewerParameters), std::move(imuIntegratorParameters),
                            std::move(icpParameters), std::move(localizationValidatorParameters))) {
    logging::log(EventSeverity::kError, "Failed to configure PointCloudInertialLocalizer.");
    return false;
  }
  if (!relocalizer_.configure(std::move(relocalizerParameters))) {
    logging::log(EventSeverity::kError, "Failed to configure Relocalizer.");
    return false;
  }

  return true;
}

ExecutionStage SlamManager::determineExecutionStage(const Trajectory& trajectory, const Map& map) {
  if (trajectory.empty()) {
    logging::log(EventSeverity::kDebug, "No initial guess available");
    return ExecutionStage::kSearchingInitialGuess;
  }
  if (!behavior::isMapUsableForLocalization(map)) {
    logging::log(EventSeverity::kDebug, "Map has not been bootstrapped");
    return ExecutionStage::kBootstrapMap;
  }

  return ExecutionStage::kActiveEstimation;
}

SlamManager::ProcessPointCloudResult SlamManager::processPointCloud(PointCloudStamped pointCloudInSensorFrame) {
  const std::string latencyEventId{"active_estimation"};
  ScopedEventTimer processTimer(EventSink::instance(), latencyEventId, "process_point_cloud");

  ProcessPointCloudResult result;
  result.stamp_ = pointCloudInSensorFrame.stamp_;

  if (operationMode_ == OperationMode::kInactive) {
    logging::log(EventSeverity::kDebug, "SlamManager is idle. Skipping point cloud processing.");
    return result;
  }

  /* 1) Validate incoming points */
  // TODO

  /* 2) Process sensor data */
  // Convert incoming point cloud to base frame using configured static transforms.
  const auto coordinateFrames = CoordinateFramesManager::instance().coordinateFrames();
  const std::string baseFrameId = coordinateFrames.baseFrameId_;
  if (pointCloudInSensorFrame.frameId_ != baseFrameId) {
    auto T_base_sensor = CoordinateFramesManager::instance().lookupStaticTransform(baseFrameId, pointCloudInSensorFrame.frameId_);
    if (!T_base_sensor.has_value()) {
      logging::log(EventSeverity::kWarning, "No static transform found to base frame. Skipping point cloud.");
      return result;
    }

    if (!pointCloudInSensorFrame.multiplyOnTheLeft(T_base_sensor.value())) {
      logging::log(EventSeverity::kError, "Failed to apply frame transform to point cloud");
      return result;
    }
  }

  /* 3) Access state and sensor buffers */
  std::lock_guard<std::mutex> lock(stateMutex_);
  auto& trajectory = state_.accessTrajectory();
  auto& map = state_.accessMap();
  ImuBuffer imuBufferCopy;
  {
    std::lock_guard<std::mutex> lock(imuBufferMutex_);
    imuBufferCopy = imuBuffer_;
  }

  // 4) De-skew and filter point cloud
  auto pointCloudFilterResult = localizer_.deskewAndFilterInPlace(pointCloudInSensorFrame, imuBufferCopy);
  if (!pointCloudFilterResult.has_value()) {
    logging::log(EventSeverity::kError, "Failed to filter point cloud");
    return result;
  }
  result.pointCloudFilteringResult_ = std::move(pointCloudFilterResult.value());

  if (pointCloudInSensorFrame.points_.getNbPoints() == 0) {
    logging::log(EventSeverity::kDebug, "Filtering led to empty point cloud. Skipping processing.");
    return result;
  }

  /* 5) Determine execution stage */
  auto stage = determineExecutionStage(trajectory, map);
  result.executionStage_ = stage;

  /* 6) Run appropriate stage */
  if (stage == ExecutionStage::kSearchingInitialGuess) {
    logging::log(EventSeverity::kInfo, "Searching initial guess...");
    ScopedEventTimer stageTimer(EventSink::instance(), latencyEventId, "find_initial_guess");
    auto initialGuessResult = behavior::findInitialGuess(pointCloudInSensorFrame, map, imuBufferCopy, parameters_.initialGuessSearchMethod_,
                                                         parameters_.initialGuessImuTiltEstimatorParameters_);
    if (!initialGuessResult.has_value()) {
      logging::log(EventSeverity::kError, "Failed to find initial guess");
      return result;
    }
    std::ostringstream oss;
    oss << "Initial guess: " << initialGuessResult->initialGuess_;
    logging::log(EventSeverity::kInfo, oss.str());
    if (!trajectory.add(initialGuessResult->initialGuess_)) {
      logging::log(EventSeverity::kError, "Failed to init trajectory");
      return result;
    }
    if (behavior::isMapUsableForLocalization(map)) {
      stage = ExecutionStage::kActiveEstimation;
    } else {
      stage = ExecutionStage::kBootstrapMap;
    }
    result.executionStage_ = stage;
  }

  // TODO move map bootstrapping to active estimation stage if we are in localization-and-mapping mode?
  if (stage == ExecutionStage::kBootstrapMap) {
    logging::log(EventSeverity::kInfo, "Bootstrapping map...");
    ScopedEventTimer stageTimer(EventSink::instance(), latencyEventId, "bootstrap_map");
    const bool success{behavior::bootstrapMap(pointCloudInSensorFrame, trajectory, map)};
    if (!success) {
      logging::log(EventSeverity::kError, "Failed to bootstrap map");
      return result;
    }
    logging::log(EventSeverity::kInfo, "Map bootstrapped");
    stage = ExecutionStage::kActiveEstimation;
    result.executionStage_ = stage;
  }

  if (stage == ExecutionStage::kActiveEstimation) {
    ScopedEventTimer stageTimer(EventSink::instance(), latencyEventId, "active_estimation");
    switch (operationMode_) {
      case OperationMode::kLocalization: {
        result.localizationResult_ = localizer_.estimateInLocalizationMode(pointCloudInSensorFrame, imuBufferCopy, map, trajectory);
        break;
      }
      case OperationMode::kLocalizationAndMapping: {
        result.localizationResult_ =
            localizer_.estimateInLocalizationAndMappingMode(pointCloudInSensorFrame, imuBufferCopy, map, trajectory);
        break;
      }
      default:
        logging::log(EventSeverity::kWarning, "Unsupported operation mode. No estimation will be performed.");
        return result;
    }
  }

  /* 7) Manage buffers */
  {
    std::lock_guard<std::mutex> lock(imuBufferMutex_);
    imuBuffer_.removeOlderThan(pointCloudInSensorFrame.stamp_);
  }

  return result;
}

bool SlamManager::processImu(ImuStamped imuMeasurement) {
  const std::string latencyEventId{"active_estimation"};
  ScopedEventTimer processTimer(EventSink::instance(), latencyEventId, "process_imu");

  // Transform IMU measurement to base frame.
  const auto coordinateFrames = CoordinateFramesManager::instance().coordinateFrames();
  if (imuMeasurement.frameId_ != coordinateFrames.baseFrameId_) {
    const auto T_base_imu =
        CoordinateFramesManager::instance().lookupStaticTransform(coordinateFrames.baseFrameId_, imuMeasurement.frameId_);
    if (!T_base_imu.has_value()) {
      logging::log(EventSeverity::kWarning, "No static transform found from IMU frame '" + imuMeasurement.frameId_ + "' to base frame '" +
                                                coordinateFrames.baseFrameId_ + "'.");
      return false;
    }

    if (!imuMeasurement.multiplyOnTheLeft(T_base_imu.value())) {
      logging::log(EventSeverity::kWarning, "Failed to transform IMU measurement to base frame.");
      return false;
    }
  }

  // Add measurement to buffer.
  std::lock_guard<std::mutex> lock(imuBufferMutex_);
  if (!imuBuffer_.addMeasurement(std::move(imuMeasurement))) {
    logging::log(EventSeverity::kWarning, "Failed to add IMU measurement to buffer.");
    return false;
  }

  return true;
}

Relocalizer::Result SlamManager::relocalize(const Relocalizer::WaitForPointCloudFn& waitForPointCloudFn,
                                            const Relocalizer::RetrieveInitialGuessFn& retrieveInitialGuessFn) {
  std::lock_guard<std::mutex> lock(stateMutex_);

  const auto& map = state_.accessMap();
  return relocalizer_.relocalize(state_.accessTrajectory(), map, localizer_, waitForPointCloudFn, retrieveInitialGuessFn);
}

tl::expected<void, ::file_handling::FileErrorDescriptor> SlamManager::loadMapFromFile(const std::string& filePath) {
  std::lock_guard<std::mutex> lock(stateMutex_);
  operationMode_ = OperationMode::kInactive;
  mapIoStatus_ = MapIoStatus::kLoadingFromFile;

  auto result = mapFileManager_.loadMapFromFile(filePath, state_.accessMap());

  mapIoStatus_ = MapIoStatus::kIdle;
  return result;
}

tl::expected<void, ::file_handling::FileErrorDescriptor> SlamManager::saveMapToFile(const std::string& filePath) {
  std::lock_guard<std::mutex> lock(stateMutex_);
  mapIoStatus_ = MapIoStatus::kSavingToFile;

  auto result = mapFileManager_.saveMapToFile(filePath, state_.accessMap());

  mapIoStatus_ = MapIoStatus::kIdle;
  return result;
}

void SlamManager::reset() {
  std::lock_guard<std::mutex> lock(stateMutex_);
  state_.clear();
  {
    std::lock_guard<std::mutex> lock(imuBufferMutex_);
    imuBuffer_.clear();
  }
}

}  // namespace spatial_atlas::slam
