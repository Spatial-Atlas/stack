#pragma once

#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <tl/expected.hpp>

#include <file_handling/FileErrorDescriptor.hpp>

#include <sensors/ImuStamped.hpp>
#include <sensors/PointCloudStamped.hpp>

#include "slam/Relocalizer.hpp"
#include "slam/algorithms/PointCloudDeskewer.hpp"
#include "slam/behavior/initial_guess_search.hpp"
#include "slam/data_structures/State.hpp"
#include "slam/data_structures/typedefs.hpp"
#include "slam/data_structures/voxel_hashing/SurfaceNormalEstimator.hpp"
#include "slam/data_structures/voxel_hashing/VoxelHashMapCpu.hpp"
#include "slam/enumerations/ExecutionStage.hpp"
#include "slam/enumerations/InitialGuessMethod.hpp"
#include "slam/enumerations/LocalizationQuality.hpp"
#include "slam/enumerations/MapIoStatus.hpp"
#include "slam/enumerations/OperationMode.hpp"
#include "slam/file_handling/MapFileManager.hpp"

#include "slam/behavior/PointCloudInertialLocalizer.hpp"

namespace spatial_atlas::slam {

class SlamManager {
 public:
  struct Parameters {
    OperationMode initOperationMode_{OperationMode::kLocalizationAndMapping};
    InitialGuessMethod initialGuessSearchMethod_{InitialGuessMethod::kIdentityTransform};
    behavior::ImuTiltEstimatorParameters initialGuessImuTiltEstimatorParameters_{};
  };

  struct ProcessPointCloudResult {
    TimePoint stamp_{};
    ExecutionStage executionStage_{ExecutionStage::kSearchingInitialGuess};
    std::optional<behavior::LocalizationResult> localizationResult_;
    std::optional<behavior::PointCloudInertialLocalizer::PointCloudFilterResult> pointCloudFilteringResult_;
  };

  MapIoStatus mapIoStatus() const;

  OperationMode operationMode() const;
  bool setOperationMode(OperationMode operationMode);

  bool configure(Parameters parameters, algorithms::PointCloudDeskewer::Parameters deskewerParameters,
                 algorithms::ImuForwardIntegrator::Parameters imuIntegratorParameters,
                 algorithms::PointToPlaneIcp::Parameters icpParameters, voxel_hashing::VoxelHashMapCpu::Parameters voxelHashMapParameters,
                 voxel_hashing::SurfaceNormalEstimator::Parameters mapNormalEstimatorParameters,
                 behavior::PointCloudInertialLocalizer::Parameters localizerParameters,
                 behavior::LocalizationValidator::Parameters localizationValidatorParameters, Relocalizer::Parameters relocalizerParameters,
                 std::size_t trajectoryMaxSize);

  static ExecutionStage determineExecutionStage(const Trajectory& trajectory, const Map& map);

  ProcessPointCloudResult processPointCloud(PointCloudStamped pointCloudInSensorFrame);
  bool processImu(ImuStamped imu);

  Relocalizer::Result relocalize(const Relocalizer::WaitForPointCloudFn& waitForPointCloudFn,
                                 const Relocalizer::RetrieveInitialGuessFn& retrieveInitialGuessFn);

  tl::expected<void, ::file_handling::FileErrorDescriptor> loadMapFromFile(const std::string& filePath);
  tl::expected<void, ::file_handling::FileErrorDescriptor> saveMapToFile(const std::string& filePath);

  // TODO remove this once we have a better way to access state (e.g., through a callback or a getter that returns a copy).
  State& state() {
    return state_;
  }

  void reset();

 private:
  Parameters parameters_;

  mutable std::mutex stateMutex_;
  State state_;
  MapFileManager mapFileManager_;
  OperationMode operationMode_{OperationMode::kInactive};
  MapIoStatus mapIoStatus_{MapIoStatus::kIdle};

  mutable std::mutex imuBufferMutex_;
  ImuBuffer imuBuffer_;

  behavior::PointCloudInertialLocalizer localizer_;
  Relocalizer relocalizer_;
};

}  // namespace spatial_atlas::slam
