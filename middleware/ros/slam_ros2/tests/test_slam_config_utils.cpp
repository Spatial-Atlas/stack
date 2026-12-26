#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "slam_ros2/utilities/slam_config_utils.hpp"

namespace spatial_atlas::slam::ros2 {

class SlamConfigUtilsTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    int argc = 0;
    rclcpp::init(argc, nullptr);
  }

  static void TearDownTestSuite() {
    rclcpp::shutdown();
  }

  static std::shared_ptr<rclcpp::Node> makeNode(const std::string& name, const std::vector<rclcpp::Parameter>& parameterOverrides) {
    rclcpp::NodeOptions options;
    options.parameter_overrides(parameterOverrides);
    return std::make_shared<rclcpp::Node>(name, options);
  }
};

TEST_F(SlamConfigUtilsTest, ReadTrajectoryEstimatorFactorGraphsParametersReturnsDefaults) {
  auto node = makeNode("trajectory_estimator_factor_graphs_defaults_test", {});
  const slam::algorithms::TrajectoryEstimatorFactorGraphs::Parameters expectedDefaults;

  const auto parameters = readTrajectoryEstimatorFactorGraphsParameters(*node);

  ASSERT_TRUE(parameters.has_value());
  EXPECT_EQ(parameters->marginalizationWindowSize_, expectedDefaults.marginalizationWindowSize_);
  EXPECT_DOUBLE_EQ(parameters->optimizerRelinearizeThreshold_, expectedDefaults.optimizerRelinearizeThreshold_);
  EXPECT_EQ(parameters->optimizerRelinearizeSkip_, expectedDefaults.optimizerRelinearizeSkip_);
  EXPECT_DOUBLE_EQ(parameters->huberThreshold_, expectedDefaults.huberThreshold_);
  EXPECT_DOUBLE_EQ(parameters->initialRollPitchSigmaRad_, expectedDefaults.initialRollPitchSigmaRad_);
  EXPECT_DOUBLE_EQ(parameters->initialYawSigmaRad_, expectedDefaults.initialYawSigmaRad_);
  EXPECT_DOUBLE_EQ(parameters->gnssSigmaLowerBound_, expectedDefaults.gnssSigmaLowerBound_);
  EXPECT_DOUBLE_EQ(parameters->gravityMagnitude_, expectedDefaults.gravityMagnitude_);
  EXPECT_EQ(parameters->gravityDirection_, expectedDefaults.gravityDirection_);
  EXPECT_DOUBLE_EQ(parameters->slamPoseTranslationSigmaMeters_, expectedDefaults.slamPoseTranslationSigmaMeters_);
  EXPECT_DOUBLE_EQ(parameters->maxReasonableSpeedMetersPerSecond_, expectedDefaults.maxReasonableSpeedMetersPerSecond_);
  EXPECT_DOUBLE_EQ(parameters->maxReasonableAccelerometerBias_, expectedDefaults.maxReasonableAccelerometerBias_);
  EXPECT_DOUBLE_EQ(parameters->maxReasonableGyroscopeBias_, expectedDefaults.maxReasonableGyroscopeBias_);
  EXPECT_EQ(parameters->minNumberOfImuReadingsForPropagation_, expectedDefaults.minNumberOfImuReadingsForPropagation_);
}

TEST_F(SlamConfigUtilsTest, ReadSlamManagerParametersReturnsDefaults) {
  auto node = makeNode("slam_manager_defaults_test", {});

  const auto parameters = readSlamManagerParameters(*node);

  ASSERT_TRUE(parameters.has_value());
  EXPECT_EQ(parameters->initOperationMode_, slam::OperationMode::kLocalizationAndMapping);
}

TEST_F(SlamConfigUtilsTest, ReadSlamManagerParametersParsesInitOperationMode) {
  auto node = makeNode("slam_manager_operation_mode_override_test", {
                                                                        rclcpp::Parameter("init_operation_mode", "Localization"),
                                                                    });

  const auto parameters = readSlamManagerParameters(*node);

  ASSERT_TRUE(parameters.has_value());
  EXPECT_EQ(parameters->initOperationMode_, slam::OperationMode::kLocalization);
}

TEST_F(SlamConfigUtilsTest, ReadSlamManagerParametersRejectsInvalidInitOperationMode) {
  auto node = makeNode("slam_manager_invalid_operation_mode_test", {
                                                                       rclcpp::Parameter("init_operation_mode", "invalid"),
                                                                   });

  const auto parameters = readSlamManagerParameters(*node);

  EXPECT_FALSE(parameters.has_value());
}

TEST_F(SlamConfigUtilsTest, ReadRelocalizerParametersReturnsOverrides) {
  auto node = makeNode("relocalizer_parameters_overrides_test",
                       {
                           rclcpp::Parameter("relocalization.num_point_clouds", 7),
                           rclcpp::Parameter("relocalization.required_success_ratio", 0.6),
                       });

  const auto parameters = readRelocalizerParameters(*node);

  ASSERT_TRUE(parameters.has_value());
  EXPECT_EQ(parameters->numPointClouds_, 7);
  EXPECT_DOUBLE_EQ(parameters->requiredSuccessRatio_, 0.6);
}

TEST_F(SlamConfigUtilsTest, ReadRelocalizerParametersReturnsDefaults) {
  auto node = makeNode("relocalizer_parameters_defaults_test", {});
  const slam::Relocalizer::Parameters expectedDefaults;

  const auto parameters = readRelocalizerParameters(*node);

  ASSERT_TRUE(parameters.has_value());
  EXPECT_EQ(parameters->numPointClouds_, expectedDefaults.numPointClouds_);
  EXPECT_DOUBLE_EQ(parameters->requiredSuccessRatio_, expectedDefaults.requiredSuccessRatio_);
}

TEST_F(SlamConfigUtilsTest, ReadRelocalizerParametersRejectsInvalidValues) {
  auto node = makeNode("relocalizer_parameters_invalid_test",
                       {
                           rclcpp::Parameter("relocalization.num_point_clouds", 0),
                       });

  const auto parameters = readRelocalizerParameters(*node);

  EXPECT_FALSE(parameters.has_value());
}

TEST_F(SlamConfigUtilsTest, ReadTrajectoryEstimatorFactorGraphsParametersReturnsOverrides) {
  auto node = makeNode("trajectory_estimator_factor_graphs_overrides_test",
                       {
                           rclcpp::Parameter("factor_graph.marginalization_window_size", 250),
                           rclcpp::Parameter("factor_graph.optimizer.relinearize_threshold", 0.2),
                           rclcpp::Parameter("factor_graph.optimizer.relinearize_skip", 3),
                           rclcpp::Parameter("factor_graph.huber_threshold", 2.0),
                           rclcpp::Parameter("factor_graph.gnss_sigma_lower_bound", 0.05),
                           rclcpp::Parameter("factor_graph.min_number_of_imu_readings_for_propagation", 5),
                           rclcpp::Parameter("factor_graph.max_reasonable_speed_meters_per_second", 25.0),
                           rclcpp::Parameter("factor_graph.max_reasonable_accelerometer_bias", 0.5),
                           rclcpp::Parameter("factor_graph.max_reasonable_gyroscope_bias", 0.05),
                       });

  const auto parameters = readTrajectoryEstimatorFactorGraphsParameters(*node);

  ASSERT_TRUE(parameters.has_value());
  EXPECT_EQ(parameters->marginalizationWindowSize_, 250U);
  EXPECT_DOUBLE_EQ(parameters->optimizerRelinearizeThreshold_, 0.2);
  EXPECT_EQ(parameters->optimizerRelinearizeSkip_, 3);
  EXPECT_DOUBLE_EQ(parameters->huberThreshold_, 2.0);
  EXPECT_DOUBLE_EQ(parameters->gnssSigmaLowerBound_, 0.05);
  EXPECT_EQ(parameters->minNumberOfImuReadingsForPropagation_, 5U);
  EXPECT_DOUBLE_EQ(parameters->maxReasonableSpeedMetersPerSecond_, 25.0);
  EXPECT_DOUBLE_EQ(parameters->maxReasonableAccelerometerBias_, 0.5);
  EXPECT_DOUBLE_EQ(parameters->maxReasonableGyroscopeBias_, 0.05);
}

TEST_F(SlamConfigUtilsTest, ReadTrajectoryEstimatorFactorGraphsParametersRejectsNonPositiveValues) {
  auto node = makeNode("trajectory_estimator_factor_graphs_invalid_test", {
                                                                              rclcpp::Parameter("factor_graph.gnss_sigma_lower_bound", 0.0),
                                                                          });

  const auto parameters = readTrajectoryEstimatorFactorGraphsParameters(*node);

  EXPECT_FALSE(parameters.has_value());
}

TEST_F(SlamConfigUtilsTest, ReadTrajectoryEstimatorFactorGraphsParametersRejectsNonPositiveMarginalizationWindowSize) {
  auto node = makeNode("trajectory_estimator_factor_graphs_invalid_marginalization_window_size_test",
                       {
                           rclcpp::Parameter("factor_graph.marginalization_window_size", 0),
                       });

  const auto parameters = readTrajectoryEstimatorFactorGraphsParameters(*node);

  EXPECT_FALSE(parameters.has_value());
}

TEST_F(SlamConfigUtilsTest, ReadTrajectoryEstimatorFactorGraphsParametersRejectsNonPositiveOptimizerRelinearizeSkip) {
  auto node = makeNode("trajectory_estimator_factor_graphs_invalid_optimizer_relinearize_skip_test",
                       {
                           rclcpp::Parameter("factor_graph.optimizer.relinearize_skip", 0),
                       });

  const auto parameters = readTrajectoryEstimatorFactorGraphsParameters(*node);

  EXPECT_FALSE(parameters.has_value());
}

TEST_F(SlamConfigUtilsTest, ReadTrajectoryEstimatorFactorGraphsParametersRejectsNonPositiveReasonableLimits) {
  auto node = makeNode("trajectory_estimator_factor_graphs_invalid_reasonable_limits_test",
                       {
                           rclcpp::Parameter("factor_graph.max_reasonable_speed_meters_per_second", 0.0),
                       });

  const auto parameters = readTrajectoryEstimatorFactorGraphsParameters(*node);

  EXPECT_FALSE(parameters.has_value());
}

TEST_F(SlamConfigUtilsTest, ReadPointCloudDeskewerParametersReturnsDefaults) {
  auto node = makeNode("point_cloud_deskewer_defaults_test", {});

  const auto parameters = readPointCloudDeskewerParameters(*node);

  ASSERT_TRUE(parameters.has_value());
  EXPECT_EQ(parameters->anchorTime_, slam::algorithms::PointCloudDeskewer::AnchorTime::kStartScan);
  EXPECT_EQ(parameters->timeDescriptorName_, "time");
  EXPECT_TRUE(parameters->useAccelerationForDeskewing_);
  EXPECT_EQ(parameters->minNumberOfImuSamples_, 2U);
}

TEST_F(SlamConfigUtilsTest, ReadPointCloudDeskewerParametersReturnsOverrides) {
  auto node =
      makeNode("point_cloud_deskewer_overrides_test", {
                                                          rclcpp::Parameter("point_cloud_deskewing.anchor_time", "end_scan"),
                                                          rclcpp::Parameter("point_cloud_deskewing.time_descriptor_name", "timestamp"),
                                                          rclcpp::Parameter("point_cloud_deskewing.use_acceleration_for_deskewing", false),
                                                          rclcpp::Parameter("point_cloud_deskewing.min_number_of_imu_samples", 4),
                                                      });

  const auto parameters = readPointCloudDeskewerParameters(*node);

  ASSERT_TRUE(parameters.has_value());
  EXPECT_EQ(parameters->anchorTime_, slam::algorithms::PointCloudDeskewer::AnchorTime::kEndScan);
  EXPECT_EQ(parameters->timeDescriptorName_, "timestamp");
  EXPECT_FALSE(parameters->useAccelerationForDeskewing_);
  EXPECT_EQ(parameters->minNumberOfImuSamples_, 4U);
}

TEST_F(SlamConfigUtilsTest, ReadPointToPlaneIcpParametersReturnsOverrides) {
  auto node = makeNode("point_to_plane_icp_overrides_test",
                       {
                           rclcpp::Parameter("point_cloud_inertial_localization.icp.stopping_criteria.max_iterations", 20),
                           rclcpp::Parameter("point_cloud_inertial_localization.icp.knn.max_matching_distance_meters", 0.75),
                           rclcpp::Parameter("point_cloud_inertial_localization.icp.knn.max_num_neighbors", 2),
                           rclcpp::Parameter("point_cloud_inertial_localization.icp.knn.max_number_threads", 4),
                           rclcpp::Parameter("point_cloud_inertial_localization.icp.knn.number_of_points_per_thread", 12),
                       });

  const auto parameters = readPointToPlaneIcpParameters(*node);

  ASSERT_TRUE(parameters.has_value());
  EXPECT_EQ(parameters->maxIterations_, 20U);
  EXPECT_FLOAT_EQ(parameters->maxMatchingDistance_, 0.75F);
  EXPECT_EQ(parameters->maxNumNeighbors_, 2);
  EXPECT_EQ(parameters->maxNumberThreads_, 4);
  EXPECT_EQ(parameters->numberOfPointsPerThread_, 12);
}

TEST_F(SlamConfigUtilsTest, ReadPointToPlaneIcpParametersRejectsInvalidNumberOfPointsPerThread) {
  auto node = makeNode("point_to_plane_icp_invalid_number_of_points_per_thread_test",
                       {
                           rclcpp::Parameter("point_cloud_inertial_localization.icp.knn.number_of_points_per_thread", 0),
                       });

  const auto parameters = readPointToPlaneIcpParameters(*node);

  EXPECT_FALSE(parameters.has_value());
}

TEST_F(SlamConfigUtilsTest, ReadVoxelHashMapParametersRejectsInvalidValues) {
  auto node = makeNode("voxel_hash_map_parameters_invalid_test", {
                                                                   rclcpp::Parameter("map.voxel_hash_map.voxel_size_m", 0.0),
                                                               });

  const auto parameters = readVoxelHashMapParameters(*node);

  EXPECT_FALSE(parameters.has_value());
}

TEST_F(SlamConfigUtilsTest, ReadDualGnssAlignerParametersRejectsInvalidValues) {
  auto node =
      makeNode("dual_gnss_aligner_parameters_invalid_test", {
                                                                rclcpp::Parameter("dual_gnss_aligner.minimum_baseline_length_m", 0.0),
                                                            });

  const auto parameters = readDualGnssAlignerParameters(*node);

  EXPECT_FALSE(parameters.has_value());
}

TEST_F(SlamConfigUtilsTest, ReadTrajectoryEstimatorFactorGraphsParametersReadsTiltSigmaFromNewKey) {
  auto node = makeNode("trajectory_estimator_factor_graphs_new_tilt_sigma_key_test",
                       {
                           rclcpp::Parameter("factor_graph.imu_tilt_factory_filter_sigma_radians", 0.11),
                       });

  const auto parameters = readTrajectoryEstimatorFactorGraphsParameters(*node);

  ASSERT_TRUE(parameters.has_value());
  EXPECT_DOUBLE_EQ(parameters->imuTiltFactoryFilterSigmaRadians_, 0.11);
}

TEST_F(SlamConfigUtilsTest, ReadSlamManagerParametersReturnsDefaultInitialGuessMethod) {
  auto node = makeNode("slam_manager_parameters_defaults_test", {});

  const auto parameters = readSlamManagerParameters(*node);

  ASSERT_TRUE(parameters.has_value());
  EXPECT_EQ(parameters->initialGuessSearchMethod_, slam::InitialGuessMethod::kIdentityTransform);
  EXPECT_DOUBLE_EQ(parameters->initialGuessImuTiltEstimatorParameters_.timeWindowSeconds_, 1.0);
  EXPECT_DOUBLE_EQ(parameters->initialGuessImuTiltEstimatorParameters_.maxMeanAngularVelocityRadPerSec_, 0.15);
  EXPECT_DOUBLE_EQ(parameters->initialGuessImuTiltEstimatorParameters_.maxMeanAccelerationNormErrorMetersPerSecond2_, 0.5);
}

TEST_F(SlamConfigUtilsTest, ReadSlamManagerParametersReadsAhrsTiltInitialGuessMethod) {
  auto node = makeNode("slam_manager_parameters_ahrs_tilt_test",
                       {
                           rclcpp::Parameter("initial_guess_search.search_method", "IdentityTransformWithAhrsTilt"),
                       });

  const auto parameters = readSlamManagerParameters(*node);

  ASSERT_TRUE(parameters.has_value());
  EXPECT_EQ(parameters->initialGuessSearchMethod_, slam::InitialGuessMethod::kIdentityTransformWithAhrsTilt);
}

TEST_F(SlamConfigUtilsTest, ReadSlamManagerParametersRejectsInvalidInitialGuessMethod) {
  auto node = makeNode("slam_manager_parameters_invalid_initial_guess_method_test",
                       {
                           rclcpp::Parameter("initial_guess_search.search_method", "invalid"),
                       });

  const auto parameters = readSlamManagerParameters(*node);

  EXPECT_FALSE(parameters.has_value());
}

TEST_F(SlamConfigUtilsTest, ReadSlamManagerParametersReadsImuTiltEstimatorInitialGuessMethodAndThresholds) {
  auto node =
      makeNode("slam_manager_parameters_imu_tilt_estimator_test",
               {
                   rclcpp::Parameter("initial_guess_search.search_method", "IdentityTransformWithTiltFromImu"),
                   rclcpp::Parameter("initial_guess_search.imu_tilt_estimator.time_window_seconds", 2.5),
                   rclcpp::Parameter("initial_guess_search.imu_tilt_estimator.max_mean_angular_velocity_rad_per_sec", 0.2),
                   rclcpp::Parameter("initial_guess_search.imu_tilt_estimator.max_mean_acceleration_norm_error_meters_per_second2", 0.3),
               });

  const auto parameters = readSlamManagerParameters(*node);

  ASSERT_TRUE(parameters.has_value());
  EXPECT_EQ(parameters->initialGuessSearchMethod_, slam::InitialGuessMethod::kIdentityTransformWithImuTilt);
  EXPECT_DOUBLE_EQ(parameters->initialGuessImuTiltEstimatorParameters_.timeWindowSeconds_, 2.5);
  EXPECT_DOUBLE_EQ(parameters->initialGuessImuTiltEstimatorParameters_.maxMeanAngularVelocityRadPerSec_, 0.2);
  EXPECT_DOUBLE_EQ(parameters->initialGuessImuTiltEstimatorParameters_.maxMeanAccelerationNormErrorMetersPerSecond2_, 0.3);
}

TEST_F(SlamConfigUtilsTest, ReadSlamManagerParametersRejectsInvalidImuTiltEstimatorParameters) {
  auto node = makeNode("slam_manager_parameters_invalid_imu_tilt_estimator_test",
                       {
                           rclcpp::Parameter("initial_guess_search.imu_tilt_estimator.time_window_seconds", 0.0),
                       });

  const auto parameters = readSlamManagerParameters(*node);

  EXPECT_FALSE(parameters.has_value());
}

TEST_F(SlamConfigUtilsTest, ReadPointCloudDeskewerParametersRejectsInvalidMinNumberOfImuSamples) {
  auto node = makeNode("point_cloud_deskewer_invalid_min_imu_samples_test",
                       {
                           rclcpp::Parameter("point_cloud_deskewing.min_number_of_imu_samples", 0),
                       });

  const auto parameters = readPointCloudDeskewerParameters(*node);

  EXPECT_FALSE(parameters.has_value());
}

TEST_F(SlamConfigUtilsTest, ReadPointCloudInertialLocalizerParametersReturnsDefaults) {
  auto node = makeNode("point_cloud_inertial_localizer_defaults_test",
                       {
                           rclcpp::Parameter("point_cloud_inertial_localization.filters_config_file_path", "/tmp/filters.yaml"),
                       });

  const auto parameters = readPointCloudInertialLocalizerParameters(*node);

  ASSERT_TRUE(parameters.has_value());
  EXPECT_TRUE(parameters->pointCloudDeskewingIsEnabled_);
}

TEST_F(SlamConfigUtilsTest, ReadPointCloudInertialLocalizerParametersReadsDeskewingEnabledOverride) {
  auto node = makeNode("point_cloud_inertial_localizer_deskewing_override_test",
                       {
                           rclcpp::Parameter("point_cloud_inertial_localization.filters_config_file_path", "/tmp/filters.yaml"),
                           rclcpp::Parameter("point_cloud_deskewing.enabled", false),
                       });

  const auto parameters = readPointCloudInertialLocalizerParameters(*node);

  ASSERT_TRUE(parameters.has_value());
  EXPECT_FALSE(parameters->pointCloudDeskewingIsEnabled_);
}

TEST_F(SlamConfigUtilsTest, readImuIntegratorParametersReturnsDefaults) {
  auto node = makeNode("point_cloud_deskewer_imu_integrator_defaults_test", {});
  const slam::algorithms::ImuForwardIntegrator::Parameters expectedDefaults;

  const auto parameters = readImuIntegratorParameters(*node);

  ASSERT_TRUE(parameters.has_value());
  EXPECT_EQ(parameters->gravityDirection_, expectedDefaults.gravityDirection_);
  EXPECT_FLOAT_EQ(parameters->gravityMagnitude_, expectedDefaults.gravityMagnitude_);
  EXPECT_EQ(parameters->minNumberOfIntegratedMeasurements_, expectedDefaults.minNumberOfIntegratedMeasurements_);
}

TEST_F(SlamConfigUtilsTest, readImuIntegratorParametersReturnsOverrides) {
  auto node = makeNode("point_cloud_deskewer_imu_integrator_overrides_test",
                       {
                           rclcpp::Parameter("imu_forward_integrator.min_number_of_integrated_measurements", 2),
                       });

  const auto parameters = readImuIntegratorParameters(*node);

  ASSERT_TRUE(parameters.has_value());
  EXPECT_EQ(parameters->minNumberOfIntegratedMeasurements_, 2U);
}

TEST_F(SlamConfigUtilsTest, readImuIntegratorParametersRejectsInvalidMinimumIntegratedMeasurements) {
  auto node = makeNode("point_cloud_deskewer_imu_integrator_invalid_min_measurement_count_test",
                       {
                           rclcpp::Parameter("imu_forward_integrator.min_number_of_integrated_measurements", 0),
                       });

  const auto parameters = readImuIntegratorParameters(*node);

  EXPECT_FALSE(parameters.has_value());
}

}  // namespace spatial_atlas::slam::ros2
