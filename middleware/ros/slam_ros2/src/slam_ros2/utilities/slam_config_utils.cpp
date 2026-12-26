#include "slam_ros2/utilities/slam_config_utils.hpp"

#include <chrono>
#include <cstddef>
#include <optional>
#include <string>

#include <logging/EventSink.hpp>

namespace spatial_atlas::slam::ros2 {

std::optional<slam::SlamManager::Parameters> readSlamManagerParameters(rclcpp::Node& node) {
  slam::SlamManager::Parameters parameters;
  node.declare_parameter<std::string>("init_operation_mode", "LocalizationAndMapping");
  node.declare_parameter<std::string>("initial_guess_search.search_method", "IdentityTransform");
  node.declare_parameter<double>("initial_guess_search.imu_tilt_estimator.time_window_seconds",
                                 parameters.initialGuessImuTiltEstimatorParameters_.timeWindowSeconds_);
  node.declare_parameter<double>("initial_guess_search.imu_tilt_estimator.max_mean_angular_velocity_rad_per_sec",
                                 parameters.initialGuessImuTiltEstimatorParameters_.maxMeanAngularVelocityRadPerSec_);
  node.declare_parameter<double>("initial_guess_search.imu_tilt_estimator.max_mean_acceleration_norm_error_meters_per_second2",
                                 parameters.initialGuessImuTiltEstimatorParameters_.maxMeanAccelerationNormErrorMetersPerSecond2_);

  const std::string initOperationModeString = node.get_parameter("init_operation_mode").as_string();
  const auto parsedOperationMode = slam::parseOperationModeFromString(initOperationModeString);
  if (!parsedOperationMode.has_value()) {
    return std::nullopt;
  }
  parameters.initOperationMode_ = parsedOperationMode.value();

  const std::string initialGuessSearchMethod = node.get_parameter("initial_guess_search.search_method").as_string();
  const auto parsedInitialGuessMethod = slam::parseInitialGuessMethodFromString(initialGuessSearchMethod);
  if (!parsedInitialGuessMethod.has_value()) {
    return std::nullopt;
  }
  parameters.initialGuessSearchMethod_ = parsedInitialGuessMethod.value();

  parameters.initialGuessImuTiltEstimatorParameters_.timeWindowSeconds_ =
      node.get_parameter("initial_guess_search.imu_tilt_estimator.time_window_seconds").as_double();
  parameters.initialGuessImuTiltEstimatorParameters_.maxMeanAngularVelocityRadPerSec_ =
      node.get_parameter("initial_guess_search.imu_tilt_estimator.max_mean_angular_velocity_rad_per_sec").as_double();
  parameters.initialGuessImuTiltEstimatorParameters_.maxMeanAccelerationNormErrorMetersPerSecond2_ =
      node.get_parameter("initial_guess_search.imu_tilt_estimator.max_mean_acceleration_norm_error_meters_per_second2").as_double();

  if (parameters.initialGuessImuTiltEstimatorParameters_.timeWindowSeconds_ <= 0.0 ||
      parameters.initialGuessImuTiltEstimatorParameters_.maxMeanAngularVelocityRadPerSec_ <= 0.0 ||
      parameters.initialGuessImuTiltEstimatorParameters_.maxMeanAccelerationNormErrorMetersPerSecond2_ <= 0.0) {
    logging::log(logging::EventSeverity::kError, "Invalid parameter 'initial_guess_search.imu_tilt_estimator': all values must be > 0.");
    return std::nullopt;
  }

  return parameters;
}

std::optional<slam::Relocalizer::Parameters> readRelocalizerParameters(rclcpp::Node& node) {
  slam::Relocalizer::Parameters parameters;
  node.declare_parameter<int>("relocalization.num_point_clouds", parameters.numPointClouds_);
  node.declare_parameter<double>("relocalization.required_success_ratio", parameters.requiredSuccessRatio_);

  parameters.numPointClouds_ = node.get_parameter("relocalization.num_point_clouds").as_int();
  parameters.requiredSuccessRatio_ = node.get_parameter("relocalization.required_success_ratio").as_double();

  if (parameters.numPointClouds_ <= 0) {
    logging::log(logging::EventSeverity::kError, "Invalid parameter 'relocalization.num_point_clouds': value must be > 0.");
    return std::nullopt;
  }
  if (parameters.requiredSuccessRatio_ <= 0.0 || parameters.requiredSuccessRatio_ > 1.0) {
    logging::log(logging::EventSeverity::kError, "Invalid parameter 'relocalization.required_success_ratio': value must be in (0, 1].");
    return std::nullopt;
  }

  return parameters;
}

std::optional<slam::algorithms::PointCloudDeskewer::Parameters> readPointCloudDeskewerParameters(rclcpp::Node& node) {
  // Declare parameters with default values
  slam::algorithms::PointCloudDeskewer::Parameters deskewerParameters;
  node.declare_parameter<std::string>("point_cloud_deskewing.anchor_time", "start_scan");
  node.declare_parameter<std::string>("point_cloud_deskewing.time_descriptor_name", "time");
  node.declare_parameter<bool>("point_cloud_deskewing.use_acceleration_for_deskewing", deskewerParameters.useAccelerationForDeskewing_);
  node.declare_parameter<int>("point_cloud_deskewing.min_number_of_imu_samples",
                              static_cast<int>(deskewerParameters.minNumberOfImuSamples_));

  // Fetch parameter values.
  const std::string deskewerAnchorTime = node.get_parameter("point_cloud_deskewing.anchor_time").as_string();
  if (deskewerAnchorTime == "start_scan") {
    deskewerParameters.anchorTime_ = slam::algorithms::PointCloudDeskewer::AnchorTime::kStartScan;
  } else if (deskewerAnchorTime == "end_scan") {
    deskewerParameters.anchorTime_ = slam::algorithms::PointCloudDeskewer::AnchorTime::kEndScan;
  } else {
    logging::log(logging::EventSeverity::kError, "Invalid parameter 'point_cloud_deskewing.anchor_time': '" + deskewerAnchorTime +
                                                     "'. Supported values are: start_scan, end_scan.");
    return std::nullopt;
  }

  deskewerParameters.timeDescriptorName_ = node.get_parameter("point_cloud_deskewing.time_descriptor_name").as_string();
  deskewerParameters.useAccelerationForDeskewing_ = node.get_parameter("point_cloud_deskewing.use_acceleration_for_deskewing").as_bool();
  if (deskewerParameters.timeDescriptorName_.empty()) {
    logging::log(logging::EventSeverity::kError, "Invalid parameter 'point_cloud_deskewing.time_descriptor_name': value cannot be empty.");
    return std::nullopt;
  }

  const int minNumberOfImuSamples = node.get_parameter("point_cloud_deskewing.min_number_of_imu_samples").as_int();
  if (minNumberOfImuSamples <= 0) {
    logging::log(logging::EventSeverity::kError, "Invalid parameter 'point_cloud_deskewing.min_number_of_imu_samples': value must be > 0.");
    return std::nullopt;
  }
  deskewerParameters.minNumberOfImuSamples_ = static_cast<std::size_t>(minNumberOfImuSamples);

  return deskewerParameters;
}

std::optional<slam::algorithms::ImuForwardIntegrator::Parameters> readImuIntegratorParameters(rclcpp::Node& node) {
  slam::algorithms::ImuForwardIntegrator::Parameters imuIntegratorParameters;

  node.declare_parameter<int>("imu_forward_integrator.min_number_of_integrated_measurements",
                              static_cast<int>(imuIntegratorParameters.minNumberOfIntegratedMeasurements_));

  const int minNumberOfIntegratedMeasurements =
      static_cast<int>(node.get_parameter("imu_forward_integrator.min_number_of_integrated_measurements").as_int());
  if (minNumberOfIntegratedMeasurements <= 0) {
    logging::log(logging::EventSeverity::kError,
                 "Invalid parameter 'imu_forward_integrator.min_number_of_integrated_measurements': value must be > 0.");
    return std::nullopt;
  }
  imuIntegratorParameters.minNumberOfIntegratedMeasurements_ = static_cast<std::size_t>(minNumberOfIntegratedMeasurements);

  return imuIntegratorParameters;
}

std::optional<slam::algorithms::PointToPlaneIcp::Parameters> readPointToPlaneIcpParameters(rclcpp::Node& node) {
  slam::algorithms::PointToPlaneIcp::Parameters parameters;

  node.declare_parameter<double>("point_cloud_inertial_localization.icp.knn.max_matching_distance_meters", parameters.maxMatchingDistance_);
  node.declare_parameter<int>("point_cloud_inertial_localization.icp.knn.max_num_neighbors", parameters.maxNumNeighbors_);
  node.declare_parameter<int>("point_cloud_inertial_localization.icp.knn.max_number_threads", parameters.maxNumberThreads_);
  node.declare_parameter<int>("point_cloud_inertial_localization.icp.knn.number_of_points_per_thread", parameters.numberOfPointsPerThread_);
  node.declare_parameter<int>("point_cloud_inertial_localization.icp.stopping_criteria.max_iterations", parameters.maxIterations_);
  node.declare_parameter<double>("point_cloud_inertial_localization.icp.stopping_criteria.translation_stagnation_threshold_meters",
                                 parameters.translationStagnationThreshold_);
  node.declare_parameter<double>("point_cloud_inertial_localization.icp.stopping_criteria.rotation_stagnation_threshold_radians",
                                 parameters.rotationStagnationThreshold_);
  node.declare_parameter<int>("point_cloud_inertial_localization.icp.stopping_criteria.smooth_length", parameters.smoothLength_);
  node.declare_parameter<double>("point_cloud_inertial_localization.icp.stopping_criteria.linear_solver_tolerance",
                                 parameters.linearSolverTolerance_);

  const double maxMatchingDistance =
      node.get_parameter("point_cloud_inertial_localization.icp.knn.max_matching_distance_meters").as_double();
  const int maxNumNeighbors = node.get_parameter("point_cloud_inertial_localization.icp.knn.max_num_neighbors").as_int();
  const int maxIterations = node.get_parameter("point_cloud_inertial_localization.icp.stopping_criteria.max_iterations").as_int();
  const double translationStagnationThreshold =
      node.get_parameter("point_cloud_inertial_localization.icp.stopping_criteria.translation_stagnation_threshold_meters").as_double();
  const double rotationStagnationThreshold =
      node.get_parameter("point_cloud_inertial_localization.icp.stopping_criteria.rotation_stagnation_threshold_radians").as_double();
  const int smoothLength = node.get_parameter("point_cloud_inertial_localization.icp.stopping_criteria.smooth_length").as_int();
  const int maxNumberThreads = node.get_parameter("point_cloud_inertial_localization.icp.knn.max_number_threads").as_int();
  const int numberOfPointsPerThread = node.get_parameter("point_cloud_inertial_localization.icp.knn.number_of_points_per_thread").as_int();
  const double linearSolverTolerance =
      node.get_parameter("point_cloud_inertial_localization.icp.stopping_criteria.linear_solver_tolerance").as_double();

  if (maxMatchingDistance <= 0.0 || maxNumNeighbors <= 0 || maxNumberThreads < 0 || numberOfPointsPerThread <= 0 || maxIterations <= 0 ||
      translationStagnationThreshold <= 0.0 || rotationStagnationThreshold <= 0.0 || smoothLength <= 0 || linearSolverTolerance <= 0.0) {
    logging::log(logging::EventSeverity::kError,
                 "Invalid point_cloud_inertial_localization.icp parameters: all values must be > 0, except max_number_threads which can be "
                 "0 for auto.");
    return std::nullopt;
  }

  parameters.maxMatchingDistance_ = static_cast<float>(maxMatchingDistance);
  parameters.maxNumNeighbors_ = maxNumNeighbors;
  parameters.maxIterations_ = maxIterations;
  parameters.translationStagnationThreshold_ = static_cast<float>(translationStagnationThreshold);
  parameters.rotationStagnationThreshold_ = static_cast<float>(rotationStagnationThreshold);
  parameters.smoothLength_ = smoothLength;
  parameters.maxNumberThreads_ = maxNumberThreads;
  parameters.numberOfPointsPerThread_ = numberOfPointsPerThread;
  parameters.linearSolverTolerance_ = static_cast<float>(linearSolverTolerance);

  return parameters;
}

std::optional<slam::voxel_hashing::VoxelHashMapCpu::Parameters> readVoxelHashMapParameters(rclcpp::Node& node) {
  slam::voxel_hashing::VoxelHashMapCpu::Parameters parameters;
  node.declare_parameter<double>("map.voxel_hash_map.voxel_size_m", parameters.voxelSize_);
  node.declare_parameter<double>("map.voxel_hash_map.max_precomputed_shell_radius_m", parameters.maxPrecomputedShellRadius_);

  parameters.voxelSize_ = static_cast<slam::FloatingPointType>(node.get_parameter("map.voxel_hash_map.voxel_size_m").as_double());
  parameters.maxPrecomputedShellRadius_ =
      static_cast<slam::FloatingPointType>(node.get_parameter("map.voxel_hash_map.max_precomputed_shell_radius_m").as_double());
  if (parameters.voxelSize_ <= 0.0F || parameters.maxPrecomputedShellRadius_ <= 0.0F) {
    logging::log(logging::EventSeverity::kError,
                 "Invalid map.voxel_hash_map parameters: voxel_size_m and max_precomputed_shell_radius_m must be > 0.");
    return std::nullopt;
  }

  return parameters;
}

std::optional<slam::voxel_hashing::SurfaceNormalEstimator::Parameters> readVoxelHashMapNormalEstimatorParameters(rclcpp::Node& node) {
  slam::voxel_hashing::SurfaceNormalEstimator::Parameters parameters;
  node.declare_parameter<int>("map.voxel_hash_map.normal_estimation.min_number_points", parameters.minNumberOfPoints_);
  node.declare_parameter<double>("map.voxel_hash_map.normal_estimation.max_radius_m", parameters.maxRadiusMeters_);

  parameters.minNumberOfPoints_ = node.get_parameter("map.voxel_hash_map.normal_estimation.min_number_points").as_int();
  parameters.maxRadiusMeters_ = node.get_parameter("map.voxel_hash_map.normal_estimation.max_radius_m").as_double();

  if (parameters.minNumberOfPoints_ < 4) {
    logging::log(logging::EventSeverity::kError, "Invalid parameter min_number_points: must be >= 4.");
    return std::nullopt;
  }
  if (parameters.maxRadiusMeters_ <= 0.0) {
    logging::log(logging::EventSeverity::kError, "Invalid parameter max_radius_m: must be > 0.");
    return std::nullopt;
  }

  return parameters;
}

std::optional<slam::behavior::PointCloudInertialLocalizer::Parameters> readPointCloudInertialLocalizerParameters(rclcpp::Node& node) {
  slam::behavior::PointCloudInertialLocalizer::Parameters parameters;

  // Declare parameters with default values
  node.declare_parameter<std::string>("point_cloud_inertial_localization.filters_config_file_path", parameters.filtersConfigFilePath_);
  node.declare_parameter<bool>("point_cloud_deskewing.enabled", parameters.pointCloudDeskewingIsEnabled_);

  // Fetch parameter values.
  parameters.filtersConfigFilePath_ = node.get_parameter("point_cloud_inertial_localization.filters_config_file_path").as_string();
  parameters.pointCloudDeskewingIsEnabled_ = node.get_parameter("point_cloud_deskewing.enabled").as_bool();

  if (parameters.filtersConfigFilePath_.empty()) {
    logging::log(logging::EventSeverity::kError,
                 "Invalid point_cloud_inertial_localization parameters: filters_config_file_path must be non-empty.");
    return std::nullopt;
  }

  return parameters;
}

std::optional<slam::behavior::LocalizationValidator::Parameters> readLocalizationValidatorParameters(rclcpp::Node& node) {
  slam::behavior::LocalizationValidator::Parameters parameters;

  node.declare_parameter<double>("point_cloud_inertial_localization.max_translation_delta_to_previous_meters",
                                 parameters.maxTranslationDeltaToPreviousMeters_);
  node.declare_parameter<double>("point_cloud_inertial_localization.max_rotation_delta_to_previous_rad",
                                 parameters.maxRotationDeltaToPreviousRad_);
  node.declare_parameter<double>("point_cloud_inertial_localization.max_translation_residual_to_prior_meters",
                                 parameters.maxTranslationResidualToPriorMeters_);
  node.declare_parameter<double>("point_cloud_inertial_localization.max_orientation_residual_to_prior_rad",
                                 parameters.maxOrientationResidualToPriorRad_);
  node.declare_parameter<double>("point_cloud_inertial_localization.max_velocity_residual_to_prior_meters_per_second",
                                 parameters.maxVelocityResidualToPriorMetersPerSecond_);

  parameters.maxTranslationDeltaToPreviousMeters_ = static_cast<slam::FloatingPointType>(
      node.get_parameter("point_cloud_inertial_localization.max_translation_delta_to_previous_meters").as_double());
  parameters.maxRotationDeltaToPreviousRad_ = static_cast<slam::FloatingPointType>(
      node.get_parameter("point_cloud_inertial_localization.max_rotation_delta_to_previous_rad").as_double());
  parameters.maxTranslationResidualToPriorMeters_ = static_cast<slam::FloatingPointType>(
      node.get_parameter("point_cloud_inertial_localization.max_translation_residual_to_prior_meters").as_double());
  parameters.maxOrientationResidualToPriorRad_ = static_cast<slam::FloatingPointType>(
      node.get_parameter("point_cloud_inertial_localization.max_orientation_residual_to_prior_rad").as_double());
  parameters.maxVelocityResidualToPriorMetersPerSecond_ = static_cast<slam::FloatingPointType>(
      node.get_parameter("point_cloud_inertial_localization.max_velocity_residual_to_prior_meters_per_second").as_double());

  if (parameters.maxTranslationDeltaToPreviousMeters_ <= 0.0F || parameters.maxRotationDeltaToPreviousRad_ <= 0.0F ||
      parameters.maxTranslationResidualToPriorMeters_ <= 0.0F || parameters.maxOrientationResidualToPriorRad_ <= 0.0F ||
      parameters.maxVelocityResidualToPriorMetersPerSecond_ <= 0.0F) {
    logging::log(logging::EventSeverity::kError,
                 "Invalid localization validator parameters: all configured thresholds in point_cloud_inertial_localization must be > 0.");
    return std::nullopt;
  }

  return parameters;
}

std::optional<slam::algorithms::TrajectoryEstimatorFactorGraphs::Parameters> readTrajectoryEstimatorFactorGraphsParameters(
    rclcpp::Node& node) {
  slam::algorithms::TrajectoryEstimatorFactorGraphs::Parameters parameters;

  // Common
  node.declare_parameter<double>("factor_graph.huber_threshold", parameters.huberThreshold_);
  node.declare_parameter<int>("factor_graph.marginalization_window_size", static_cast<int>(parameters.marginalizationWindowSize_));
  // Optimizer
  node.declare_parameter<double>("factor_graph.optimizer.relinearize_threshold", parameters.optimizerRelinearizeThreshold_);
  node.declare_parameter<int>("factor_graph.optimizer.relinearize_skip", parameters.optimizerRelinearizeSkip_);
  // Init
  node.declare_parameter<double>("factor_graph.initial_roll_pitch_sigma_rad", parameters.initialRollPitchSigmaRad_);
  node.declare_parameter<double>("factor_graph.initial_yaw_sigma_rad", parameters.initialYawSigmaRad_);
  node.declare_parameter<double>("factor_graph.initial_position_sigma_meters", parameters.initialPositionSigmaMeters_);
  node.declare_parameter<double>("factor_graph.initial_velocity_sigma_meters_per_second", parameters.initialVelocitySigmaMetersPerSecond_);
  node.declare_parameter<double>("factor_graph.initial_accelerometer_bias_sigma", parameters.initialAccelerometerBiasSigma_);
  node.declare_parameter<double>("factor_graph.initial_gyroscope_bias_sigma", parameters.initialGyroscopeBiasSigma_);
  // GNSS
  node.declare_parameter<double>("factor_graph.gnss_gbas_horizontal_sigma_meters", parameters.gnssGbasHorizontalSigmaMeters_);
  node.declare_parameter<double>("factor_graph.gnss_gbas_vertical_sigma_meters", parameters.gnssGbasVerticalSigmaMeters_);
  node.declare_parameter<double>("factor_graph.gnss_rtk_float_horizontal_sigma_meters", parameters.gnssRtkFloatHorizontalSigmaMeters_);
  node.declare_parameter<double>("factor_graph.gnss_rtk_float_vertical_sigma_meters", parameters.gnssRtkFloatVerticalSigmaMeters_);
  node.declare_parameter<double>("factor_graph.gnss_rtk_fix_horizontal_sigma_meters", parameters.gnssRtkFixHorizontalSigmaMeters_);
  node.declare_parameter<double>("factor_graph.gnss_rtk_fix_vertical_sigma_meters", parameters.gnssRtkFixVerticalSigmaMeters_);
  node.declare_parameter<double>("factor_graph.gnss_sigma_lower_bound", parameters.gnssSigmaLowerBound_);
  node.declare_parameter<double>("factor_graph.gnss_dual_antenna_yaw_sigma_radians", parameters.gnssDualAntennaYawSigmaRadians_);
  // IMU
  node.declare_parameter<double>("factor_graph.imu_accelerometer_noise_density", parameters.imuAccelerometerNoiseDensity_);
  node.declare_parameter<double>("factor_graph.imu_gyroscope_noise_density", parameters.imuGyroscopeNoiseDensity_);
  node.declare_parameter<double>("factor_graph.imu_accelerometer_bias_random_walk_sigma", parameters.imuAccelerometerBiasRandomWalkSigma_);
  node.declare_parameter<double>("factor_graph.imu_gyroscope_bias_random_walk_sigma", parameters.imuGyroscopeBiasRandomWalkSigma_);
  node.declare_parameter<double>("factor_graph.imu_integration_sigma", parameters.imuIntegrationSigma_);
  node.declare_parameter<int>("factor_graph.min_number_of_imu_readings_for_propagation",
                              static_cast<int>(parameters.minNumberOfImuReadingsForPropagation_));
  node.declare_parameter<double>("factor_graph.imu_tilt_factory_filter_sigma_radians", parameters.imuTiltFactoryFilterSigmaRadians_);
  // SLAM
  node.declare_parameter<double>("factor_graph.slam_pose_translation_sigma_meters", parameters.slamPoseTranslationSigmaMeters_);
  node.declare_parameter<double>("factor_graph.slam_pose_rotation_sigma_radians", parameters.slamPoseRotationSigmaRadians_);
  // Failure detection
  node.declare_parameter<double>("factor_graph.max_reasonable_speed_meters_per_second", parameters.maxReasonableSpeedMetersPerSecond_);
  node.declare_parameter<double>("factor_graph.max_reasonable_accelerometer_bias", parameters.maxReasonableAccelerometerBias_);
  node.declare_parameter<double>("factor_graph.max_reasonable_gyroscope_bias", parameters.maxReasonableGyroscopeBias_);

  const int marginalizationWindowSize = node.get_parameter("factor_graph.marginalization_window_size").as_int();
  if (marginalizationWindowSize <= 0) {
    logging::log(logging::EventSeverity::kError, "Invalid factor_graph.marginalization_window_size: value must be > 0.");
    return std::nullopt;
  }

  // Common
  parameters.marginalizationWindowSize_ = static_cast<size_t>(marginalizationWindowSize);
  parameters.huberThreshold_ = node.get_parameter("factor_graph.huber_threshold").as_double();
  // Optimizer
  parameters.optimizerRelinearizeThreshold_ = node.get_parameter("factor_graph.optimizer.relinearize_threshold").as_double();
  parameters.optimizerRelinearizeSkip_ = node.get_parameter("factor_graph.optimizer.relinearize_skip").as_int();
  // Init
  parameters.initialRollPitchSigmaRad_ = node.get_parameter("factor_graph.initial_roll_pitch_sigma_rad").as_double();
  parameters.initialYawSigmaRad_ = node.get_parameter("factor_graph.initial_yaw_sigma_rad").as_double();
  parameters.initialPositionSigmaMeters_ = node.get_parameter("factor_graph.initial_position_sigma_meters").as_double();
  parameters.initialVelocitySigmaMetersPerSecond_ = node.get_parameter("factor_graph.initial_velocity_sigma_meters_per_second").as_double();
  parameters.initialAccelerometerBiasSigma_ = node.get_parameter("factor_graph.initial_accelerometer_bias_sigma").as_double();
  parameters.initialGyroscopeBiasSigma_ = node.get_parameter("factor_graph.initial_gyroscope_bias_sigma").as_double();
  // GNSS
  parameters.gnssGbasHorizontalSigmaMeters_ = node.get_parameter("factor_graph.gnss_gbas_horizontal_sigma_meters").as_double();
  parameters.gnssGbasVerticalSigmaMeters_ = node.get_parameter("factor_graph.gnss_gbas_vertical_sigma_meters").as_double();
  parameters.gnssRtkFixHorizontalSigmaMeters_ = node.get_parameter("factor_graph.gnss_rtk_fix_horizontal_sigma_meters").as_double();
  parameters.gnssRtkFixVerticalSigmaMeters_ = node.get_parameter("factor_graph.gnss_rtk_fix_vertical_sigma_meters").as_double();
  parameters.gnssRtkFloatHorizontalSigmaMeters_ = node.get_parameter("factor_graph.gnss_rtk_float_horizontal_sigma_meters").as_double();
  parameters.gnssRtkFloatVerticalSigmaMeters_ = node.get_parameter("factor_graph.gnss_rtk_float_vertical_sigma_meters").as_double();
  parameters.gnssSigmaLowerBound_ = node.get_parameter("factor_graph.gnss_sigma_lower_bound").as_double();
  parameters.gnssDualAntennaYawSigmaRadians_ = node.get_parameter("factor_graph.gnss_dual_antenna_yaw_sigma_radians").as_double();
  // IMU
  parameters.imuAccelerometerNoiseDensity_ = node.get_parameter("factor_graph.imu_accelerometer_noise_density").as_double();
  parameters.imuGyroscopeNoiseDensity_ = node.get_parameter("factor_graph.imu_gyroscope_noise_density").as_double();
  parameters.imuAccelerometerBiasRandomWalkSigma_ = node.get_parameter("factor_graph.imu_accelerometer_bias_random_walk_sigma").as_double();
  parameters.imuGyroscopeBiasRandomWalkSigma_ = node.get_parameter("factor_graph.imu_gyroscope_bias_random_walk_sigma").as_double();
  parameters.imuIntegrationSigma_ = node.get_parameter("factor_graph.imu_integration_sigma").as_double();
  const int minNumberOfImuReadingsForPropagation = node.get_parameter("factor_graph.min_number_of_imu_readings_for_propagation").as_int();
  parameters.minNumberOfImuReadingsForPropagation_ = static_cast<std::size_t>(minNumberOfImuReadingsForPropagation);
  parameters.imuTiltFactoryFilterSigmaRadians_ = node.get_parameter("factor_graph.imu_tilt_factory_filter_sigma_radians").as_double();
  // SLAM
  parameters.slamPoseTranslationSigmaMeters_ = node.get_parameter("factor_graph.slam_pose_translation_sigma_meters").as_double();
  parameters.slamPoseRotationSigmaRadians_ = node.get_parameter("factor_graph.slam_pose_rotation_sigma_radians").as_double();
  // Failure detection
  parameters.maxReasonableSpeedMetersPerSecond_ = node.get_parameter("factor_graph.max_reasonable_speed_meters_per_second").as_double();
  parameters.maxReasonableAccelerometerBias_ = node.get_parameter("factor_graph.max_reasonable_accelerometer_bias").as_double();
  parameters.maxReasonableGyroscopeBias_ = node.get_parameter("factor_graph.max_reasonable_gyroscope_bias").as_double();

  if (parameters.optimizerRelinearizeThreshold_ <= 0.0 || parameters.optimizerRelinearizeSkip_ <= 0 || parameters.huberThreshold_ <= 0.0 ||
      parameters.initialRollPitchSigmaRad_ <= 0.0 || parameters.initialYawSigmaRad_ <= 0.0 ||
      parameters.initialPositionSigmaMeters_ <= 0.0 || parameters.initialVelocitySigmaMetersPerSecond_ <= 0.0 ||
      parameters.initialAccelerometerBiasSigma_ <= 0.0 || parameters.initialGyroscopeBiasSigma_ <= 0.0 ||
      parameters.gnssGbasHorizontalSigmaMeters_ <= 0.0 || parameters.gnssGbasVerticalSigmaMeters_ <= 0.0 ||
      parameters.gnssRtkFixHorizontalSigmaMeters_ <= 0.0 || parameters.gnssRtkFixVerticalSigmaMeters_ <= 0.0 ||
      parameters.gnssRtkFloatHorizontalSigmaMeters_ <= 0.0 || parameters.gnssRtkFloatVerticalSigmaMeters_ <= 0.0 ||
      parameters.gnssSigmaLowerBound_ <= 0.0 || parameters.gnssDualAntennaYawSigmaRadians_ <= 0.0 ||
      parameters.imuAccelerometerNoiseDensity_ <= 0.0 || parameters.imuGyroscopeNoiseDensity_ <= 0.0 ||
      parameters.imuAccelerometerBiasRandomWalkSigma_ <= 0.0 || parameters.imuGyroscopeBiasRandomWalkSigma_ <= 0.0 ||
      parameters.imuIntegrationSigma_ <= 0.0 || parameters.gravityMagnitude_ <= 0.0 ||
      parameters.minNumberOfImuReadingsForPropagation_ == 0U || parameters.imuTiltFactoryFilterSigmaRadians_ <= 0.0 ||
      parameters.slamPoseTranslationSigmaMeters_ <= 0.0 || parameters.slamPoseRotationSigmaRadians_ <= 0.0 ||
      parameters.maxReasonableSpeedMetersPerSecond_ <= 0.0 || parameters.maxReasonableAccelerometerBias_ <= 0.0 ||
      parameters.maxReasonableGyroscopeBias_ <= 0.0) {
    logging::log(logging::EventSeverity::kError,
                 "Invalid trajectory_estimator_factor_graphs parameters: all configured values must be greater than zero.");
    return std::nullopt;
  }

  return parameters;
}
std::optional<slam::gnss::DualGnssAligner::Parameters> readDualGnssAlignerParameters(rclcpp::Node& node) {
  slam::gnss::DualGnssAligner::Parameters parameters;
  node.declare_parameter<double>("dual_gnss_aligner.error_tolerance_baseline_length_m", parameters.errorToleranceBaselineLengthMeters_);
  node.declare_parameter<double>("dual_gnss_aligner.minimum_baseline_length_m", parameters.minimumBaselineLengthMeters_);
  node.declare_parameter<double>("dual_gnss_aligner.minimum_horizontal_baseline_length_m",
                                 parameters.minimumHorizontalBaselineLengthMeters_);

  parameters.errorToleranceBaselineLengthMeters_ = node.get_parameter("dual_gnss_aligner.error_tolerance_baseline_length_m").as_double();
  parameters.minimumBaselineLengthMeters_ = node.get_parameter("dual_gnss_aligner.minimum_baseline_length_m").as_double();
  parameters.minimumHorizontalBaselineLengthMeters_ =
      node.get_parameter("dual_gnss_aligner.minimum_horizontal_baseline_length_m").as_double();
  if (parameters.errorToleranceBaselineLengthMeters_ <= 0.0 || parameters.minimumBaselineLengthMeters_ <= 0.0 ||
      parameters.minimumHorizontalBaselineLengthMeters_ <= 0.0) {
    logging::log(logging::EventSeverity::kError, "Invalid dual_gnss_aligner parameters: all values must be > 0.");
    return std::nullopt;
  }

  return parameters;
}

std::optional<TrajectoryFusion::Parameters> readTrajectoryFusionParameters(rclcpp::Node& node) {
  TrajectoryFusion::Parameters parameters;

  const auto defaultMaxAgeImuSeconds = std::chrono::duration<double>(parameters.maxAgeImuMeasurements_).count();
  const auto defaultFusionMasterMinDwellSeconds = std::chrono::duration<double>(parameters.fusionMasterMinDwellTime_).count();
  const auto defaultFusionMasterGnssFreshnessSeconds =
      std::chrono::duration<double>(parameters.fusionMasterGnssFreshnessThreshold_).count();
  const auto defaultFusionMasterSlamFreshnessSeconds =
      std::chrono::duration<double>(parameters.fusionMasterSlamFreshnessThreshold_).count();

  node.declare_parameter<double>("max_age_imu_measurements_seconds", defaultMaxAgeImuSeconds);
  node.declare_parameter<double>("fusion_master_selection.min_dwell_time_seconds", defaultFusionMasterMinDwellSeconds);
  node.declare_parameter<double>("fusion_master_selection.gnss_freshness_threshold_seconds", defaultFusionMasterGnssFreshnessSeconds);
  node.declare_parameter<double>("fusion_master_selection.slam_freshness_threshold_seconds", defaultFusionMasterSlamFreshnessSeconds);
  node.declare_parameter<std::string>("init_fusion_anchoring_mode", "AutoAnchor");
  node.declare_parameter<std::string>("init_operation_mode", "Active");

  const double maxAgeImuSeconds = node.get_parameter("max_age_imu_measurements_seconds").as_double();
  const double fusionMasterMinDwellSeconds = node.get_parameter("fusion_master_selection.min_dwell_time_seconds").as_double();
  const double fusionMasterGnssFreshnessSeconds =
      node.get_parameter("fusion_master_selection.gnss_freshness_threshold_seconds").as_double();
  const double fusionMasterSlamFreshnessSeconds =
      node.get_parameter("fusion_master_selection.slam_freshness_threshold_seconds").as_double();
  const std::string fusionAnchoringModeString = node.get_parameter("init_fusion_anchoring_mode").as_string();
  const std::string operationModeString = node.get_parameter("init_operation_mode").as_string();

  if (maxAgeImuSeconds <= 0.0 || fusionMasterMinDwellSeconds <= 0.0 || fusionMasterGnssFreshnessSeconds <= 0.0 ||
      fusionMasterSlamFreshnessSeconds <= 0.0) {
    logging::log(logging::EventSeverity::kError, "Invalid trajectory_fusion parameters: all configured durations must be > 0.");
    return std::nullopt;
  }

  parameters.maxAgeImuMeasurements_ = std::chrono::duration_cast<slam::TimeDuration>(std::chrono::duration<double>(maxAgeImuSeconds));
  parameters.fusionMasterMinDwellTime_ =
      std::chrono::duration_cast<slam::TimeDuration>(std::chrono::duration<double>(fusionMasterMinDwellSeconds));
  parameters.fusionMasterGnssFreshnessThreshold_ =
      std::chrono::duration_cast<slam::TimeDuration>(std::chrono::duration<double>(fusionMasterGnssFreshnessSeconds));
  parameters.fusionMasterSlamFreshnessThreshold_ =
      std::chrono::duration_cast<slam::TimeDuration>(std::chrono::duration<double>(fusionMasterSlamFreshnessSeconds));

  const auto parsedFusionAnchoringMode = parseFusionAnchoringModeFromString(fusionAnchoringModeString);
  if (!parsedFusionAnchoringMode.has_value()) {
    return std::nullopt;
  }
  const auto parsedOperationMode = parseGenericOperationModeFromString(operationModeString);
  if (!parsedOperationMode.has_value()) {
    return std::nullopt;
  }

  parameters.initFusionAnchoringMode_ = parsedFusionAnchoringMode.value();
  parameters.initOperationMode_ = parsedOperationMode.value();

  return parameters;
}

}  // namespace spatial_atlas::slam::ros2
