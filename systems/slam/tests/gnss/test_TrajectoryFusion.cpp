#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <utility>

#include "slam/TrajectoryFusion.hpp"
#include "slam/kinematics/CoordinateFramesManager.hpp"

namespace spatial_atlas::slam {

CoordinateFrames setCoordinateFramesForGnssTests(const Vector3& t_gnss1_base = Vector3::Zero(),
                                                 const Vector3& t_gnss2_base = Vector3(-0.2F, 0.0F, 0.0F)) {
  CoordinateFrames coordinateFrames = CoordinateFramesManager::instance().coordinateFrames();
  coordinateFrames.gnss1FrameId_ = "gnss1";
  coordinateFrames.gnss2FrameId_ = "gnss2";
  coordinateFrames.enuFrameId_ = "enu";
  coordinateFrames.mapFrameId_ = "map";
  coordinateFrames.utmFrameId_ = "utm";
  FrameTransformTable staticTransformTable;
  const TransformSe3 T_base_imu(coordinateFrames.baseFrameId_, coordinateFrames.imuFrameId_, Vector3::Zero(), Quaternion::Identity());
  const TransformSe3 T_gnss1_base(coordinateFrames.gnss1FrameId_, coordinateFrames.baseFrameId_, t_gnss1_base, Quaternion::Identity());
  const TransformSe3 T_gnss2_base(coordinateFrames.gnss2FrameId_, coordinateFrames.baseFrameId_, t_gnss2_base, Quaternion::Identity());
  staticTransformTable.insert_or_assign(TransformSe3::buildTransformSymbol(T_base_imu.parentFrameId_, T_base_imu.childFrameId_),
                                        T_base_imu);
  staticTransformTable.insert_or_assign(TransformSe3::buildTransformSymbol(T_gnss1_base.parentFrameId_, T_gnss1_base.childFrameId_),
                                        T_gnss1_base);
  staticTransformTable.insert_or_assign(TransformSe3::buildTransformSymbol(T_gnss2_base.parentFrameId_, T_gnss2_base.childFrameId_),
                                        T_gnss2_base);
  static_cast<void>(CoordinateFramesManager::instance().setStaticTransformTable(coordinateFrames, staticTransformTable));
  return coordinateFrames;
}

slam::sensors::SensorSuiteConfig makeDualGnssSensorConfiguration() {
  slam::sensors::SensorSuiteConfig parameters;
  sensors::GnssConfig gnssConfiguration;
  gnssConfiguration.mode_ = sensors::GnssConfig::Mode::kDual;
  gnssConfiguration.dualBaselineAxis_ = sensors::GnssConfig::DualBaselineAxis::kForward;
  gnssConfiguration.frequency_ = 1.0;
  parameters.gnss_ = std::move(gnssConfiguration);
  return parameters;
}

slam::sensors::SensorSuiteConfig makeImuOnlySensorConfiguration() {
  return {};
}

slam::algorithms::TrajectoryEstimatorFactorGraphs::Parameters makeTrajectoryEstimatorParameters() {
  return {};
}

slam::gnss::DualGnssAligner::Parameters makeDualGnssAlignerParameters() {
  return {};
}

GnssLlaStamped makeGnss1Measurement(const TimePoint& stamp, const GnssFixType fixType = GnssFixType::kRtkFix) {
  return GnssLlaStamped(stamp, "gnss1", 47.0, 8.0, 500.0, fixType, GeoCovarianceMatrix::Identity());
}

GnssLlaStamped makeGnss2MeasurementWithNominalBaseline(const TimePoint& stamp, const GnssFixType fixType = GnssFixType::kRtkFix) {
  // At latitude 47 deg, this longitude offset yields approximately 0.2 m eastward baseline.
  constexpr double kLongitudeOffsetForTwentyCentimeters = 2.636e-6;
  return GnssLlaStamped(stamp, "gnss2", 47.0, 8.0 + kLongitudeOffsetForTwentyCentimeters, 500.0, fixType, GeoCovarianceMatrix::Identity());
}

TEST(GlobalInertialLocalizerTest, FirstDualGnssFixInitializesReferenceAndPublishesEnuEstimate) {
  CoordinateFramesManager::instance().clear();
  const auto coordinateFrames = setCoordinateFramesForGnssTests();

  TrajectoryFusion localizer;
  ASSERT_TRUE(localizer.configure(TrajectoryFusion::Parameters{}, makeDualGnssSensorConfiguration(), makeTrajectoryEstimatorParameters(),
                                  makeDualGnssAlignerParameters(), 50U));
  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(TimePoint{}, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));

  const GnssLlaStamped gnss1Measurement = makeGnss1Measurement(TimePoint{});
  const GnssLlaStamped gnss2Measurement = makeGnss2MeasurementWithNominalBaseline(TimePoint{});
  const auto result = localizer.processDualGnssMeasurement(gnss1Measurement, gnss2Measurement);

  ASSERT_TRUE(result.success_);
  ASSERT_TRUE(result.TrajPoint_enu_base_.has_value());
  ASSERT_TRUE(result.rawMeasurement_T_enu_gnss1_.has_value());
  ASSERT_TRUE(result.rawMeasurement_T_enu_gnss2_.has_value());
  EXPECT_EQ(result.TrajPoint_enu_base_->parentFrameId_, coordinateFrames.enuFrameId_);
  EXPECT_EQ(result.TrajPoint_enu_base_->childFrameId_, coordinateFrames.baseFrameId_);

  const auto geodeticAnchor = localizer.geodeticAnchor();
  ASSERT_TRUE(geodeticAnchor.has_value());
  EXPECT_DOUBLE_EQ(geodeticAnchor->geodeticFrameMetadata_.T_lla_enu_.latitudeDeg_, gnss1Measurement.position_.latitudeDeg_);
  EXPECT_DOUBLE_EQ(geodeticAnchor->geodeticFrameMetadata_.T_lla_enu_.longitudeDeg_, gnss1Measurement.position_.longitudeDeg_);
  EXPECT_DOUBLE_EQ(geodeticAnchor->geodeticFrameMetadata_.T_lla_enu_.altitudeMeters_, gnss1Measurement.position_.altitudeMeters_);
  EXPECT_FALSE(localizer.trajectory().empty());
}

TEST(GlobalInertialLocalizerTest, ConfigureFailsWhenGnssConfigurationIsMissing) {
  CoordinateFramesManager::instance().clear();
  static_cast<void>(setCoordinateFramesForGnssTests());

  TrajectoryFusion localizer;
  EXPECT_FALSE(localizer.configure(TrajectoryFusion::Parameters{}, makeImuOnlySensorConfiguration(), makeTrajectoryEstimatorParameters(),
                                   makeDualGnssAlignerParameters(), 50U));
}

TEST(GlobalInertialLocalizerTest, ConfigureFailsWhenGnssModeIsSingle) {
  CoordinateFramesManager::instance().clear();
  static_cast<void>(setCoordinateFramesForGnssTests());

  auto singleGnssConfiguration = makeDualGnssSensorConfiguration();
  singleGnssConfiguration.gnss_->mode_ = sensors::GnssConfig::Mode::kSingle;

  TrajectoryFusion localizer;
  EXPECT_FALSE(localizer.configure(TrajectoryFusion::Parameters{}, std::move(singleGnssConfiguration), makeTrajectoryEstimatorParameters(),
                                   makeDualGnssAlignerParameters(), 50U));
}

TEST(GlobalInertialLocalizerTest, FirstDualGnssFixAnchorsInitialEnuBaseAtOriginWithStaticGnssOffset) {
  CoordinateFramesManager::instance().clear();
  static_cast<void>(setCoordinateFramesForGnssTests(Vector3(1.0F, -2.0F, 0.5F), Vector3(1.2F, -2.0F, 0.5F)));

  TrajectoryFusion localizer;
  ASSERT_TRUE(localizer.configure(TrajectoryFusion::Parameters{}, makeDualGnssSensorConfiguration(), makeTrajectoryEstimatorParameters(),
                                  makeDualGnssAlignerParameters(), 50U));
  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(TimePoint{}, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));

  const GnssLlaStamped gnss1Measurement = makeGnss1Measurement(TimePoint{});
  const GnssLlaStamped gnss2Measurement = makeGnss2MeasurementWithNominalBaseline(TimePoint{});
  const auto result = localizer.processDualGnssMeasurement(gnss1Measurement, gnss2Measurement);

  ASSERT_TRUE(result.success_);
  ASSERT_TRUE(result.TrajPoint_enu_base_.has_value());
  EXPECT_NEAR(result.TrajPoint_enu_base_->translation_.x(), -1.0F, 1e-2F);
  EXPECT_NEAR(result.TrajPoint_enu_base_->translation_.y(), 2.0F, 1e-2F);
  EXPECT_NEAR(result.TrajPoint_enu_base_->translation_.z(), 0.5F, 1e-2F);
}

TEST(GlobalInertialLocalizerTest, SecondDualGnssFixWithImuProducesFollowUpEstimate) {
  CoordinateFramesManager::instance().clear();
  const auto coordinateFrames = setCoordinateFramesForGnssTests();

  TrajectoryFusion localizer;
  ASSERT_TRUE(localizer.configure(TrajectoryFusion::Parameters{}, makeDualGnssSensorConfiguration(), makeTrajectoryEstimatorParameters(),
                                  makeDualGnssAlignerParameters(), 50U));

  const auto t0 = TimePoint(std::chrono::seconds(0));
  const auto t1 = TimePoint(std::chrono::seconds(1));
  const auto t2 = TimePoint(std::chrono::seconds(2));

  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(t0, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));
  const GnssLlaStamped gnss1AtT0 = makeGnss1Measurement(t0);
  const GnssLlaStamped gnss2AtT0 = makeGnss2MeasurementWithNominalBaseline(t0);
  const auto firstResult = localizer.processDualGnssMeasurement(gnss1AtT0, gnss2AtT0);
  ASSERT_TRUE(firstResult.success_);

  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(t1, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));
  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(t2, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));

  const TimePoint t3(std::chrono::seconds(3));
  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(t3, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));
  const GnssLlaStamped gnss1AtT3(t3, "gnss1", 47.00001, 8.00001, 500.1, GnssFixType::kRtkFix, GeoCovarianceMatrix::Identity());
  const GnssLlaStamped gnss2AtT3(t3, "gnss2", 47.00001, 8.000012636, 500.1, GnssFixType::kRtkFix, GeoCovarianceMatrix::Identity());
  const auto secondResult = localizer.processDualGnssMeasurement(gnss1AtT3, gnss2AtT3);

  ASSERT_TRUE(secondResult.success_);
  ASSERT_TRUE(secondResult.TrajPoint_enu_base_.has_value());
  ASSERT_TRUE(secondResult.rawMeasurement_T_enu_gnss1_.has_value());
  ASSERT_TRUE(secondResult.rawMeasurement_T_enu_gnss2_.has_value());
  EXPECT_EQ(secondResult.TrajPoint_enu_base_->parentFrameId_, coordinateFrames.enuFrameId_);
  EXPECT_EQ(secondResult.TrajPoint_enu_base_->childFrameId_, coordinateFrames.baseFrameId_);
}

TEST(GlobalInertialLocalizerTest, ConfigureSucceedsWhenEstimatorConfigurationSucceeds) {
  CoordinateFramesManager::instance().clear();
  TrajectoryFusion localizer;
  ASSERT_TRUE(localizer.configure(TrajectoryFusion::Parameters{}, makeDualGnssSensorConfiguration(), makeTrajectoryEstimatorParameters(),
                                  makeDualGnssAlignerParameters(), 50U));
}

TEST(GlobalInertialLocalizerTest, GeodeticFrameMetadataIsEmptyBeforeFirstGnssMeasurement) {
  CoordinateFramesManager::instance().clear();
  static_cast<void>(setCoordinateFramesForGnssTests());

  TrajectoryFusion localizer;
  ASSERT_TRUE(localizer.configure(TrajectoryFusion::Parameters{}, makeDualGnssSensorConfiguration(), makeTrajectoryEstimatorParameters(),
                                  makeDualGnssAlignerParameters(), 50U));

  const auto geodeticAnchor = localizer.geodeticAnchor();
  EXPECT_FALSE(geodeticAnchor.has_value());
}

TEST(GlobalInertialLocalizerTest, ProcessImuMeasurementFailsWhenTransformToBaseFrameIsMissing) {
  CoordinateFramesManager::instance().clear();
  static_cast<void>(setCoordinateFramesForGnssTests());

  TrajectoryFusion localizer;
  ASSERT_TRUE(localizer.configure(TrajectoryFusion::Parameters{}, makeDualGnssSensorConfiguration(), makeTrajectoryEstimatorParameters(),
                                  makeDualGnssAlignerParameters(), 50U));
  const ImuStamped imuMeasurement(TimePoint{}, "imu_aux", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity());

  const bool processed = localizer.processImuMeasurement(imuMeasurement);

  EXPECT_FALSE(processed);
}

TEST(GlobalInertialLocalizerTest, DualGnssWithoutImuReturnsFailureAndKeepsTrajectoryEmpty) {
  CoordinateFramesManager::instance().clear();
  static_cast<void>(setCoordinateFramesForGnssTests());

  TrajectoryFusion localizer;
  ASSERT_TRUE(localizer.configure(TrajectoryFusion::Parameters{}, makeDualGnssSensorConfiguration(), makeTrajectoryEstimatorParameters(),
                                  makeDualGnssAlignerParameters(), 50U));
  EXPECT_TRUE(localizer.trajectory().empty());
  const GnssLlaStamped gnss1Measurement = makeGnss1Measurement(TimePoint{});
  const GnssLlaStamped gnss2Measurement = makeGnss2MeasurementWithNominalBaseline(TimePoint{});

  const auto result = localizer.processDualGnssMeasurement(gnss1Measurement, gnss2Measurement);

  EXPECT_FALSE(result.success_);
  EXPECT_FALSE(result.TrajPoint_enu_base_.has_value());
  EXPECT_TRUE(localizer.trajectory().empty());
  EXPECT_TRUE(localizer.geodeticAnchor().has_value());
}

TEST(GlobalInertialLocalizerTest, DualGnssMeasurementsAreRightMultipliedIntoEstimationFrame) {
  CoordinateFramesManager::instance().clear();
  static_cast<void>(setCoordinateFramesForGnssTests(Vector3(1.0F, -2.0F, 0.5F), Vector3(1.2F, -2.0F, 0.5F)));

  TrajectoryFusion localizer;
  ASSERT_TRUE(localizer.configure(TrajectoryFusion::Parameters{}, makeDualGnssSensorConfiguration(), makeTrajectoryEstimatorParameters(),
                                  makeDualGnssAlignerParameters(), 50U));
  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(TimePoint{}, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));

  const GnssLlaStamped gnss1Measurement = makeGnss1Measurement(TimePoint{});
  const GnssLlaStamped gnss2Measurement = makeGnss2MeasurementWithNominalBaseline(TimePoint{});
  const auto result = localizer.processDualGnssMeasurement(gnss1Measurement, gnss2Measurement);

  ASSERT_TRUE(result.success_);
  ASSERT_TRUE(result.rawMeasurement_T_enu_gnss1_.has_value());
  ASSERT_TRUE(result.rawMeasurement_T_enu_gnss2_.has_value());
  ASSERT_TRUE(result.TrajPoint_enu_base_.has_value());
  EXPECT_NEAR(result.TrajPoint_enu_base_->translation_.x(), -1.0F, 1e-2F);
  EXPECT_NEAR(result.TrajPoint_enu_base_->translation_.y(), 2.0F, 1e-2F);
  EXPECT_NEAR(result.TrajPoint_enu_base_->translation_.z(), 0.5F, 1e-2F);
}

TEST(GlobalInertialLocalizerTest, DualGnssMeasurementComputesYawAndPublishesBothEnuMeasurements) {
  CoordinateFramesManager::instance().clear();
  static_cast<void>(setCoordinateFramesForGnssTests(Vector3(1.0F, -2.0F, 0.5F), Vector3(1.2F, -2.0F, 0.5F)));

  TrajectoryFusion localizer;
  ASSERT_TRUE(localizer.configure(TrajectoryFusion::Parameters{}, makeDualGnssSensorConfiguration(), makeTrajectoryEstimatorParameters(),
                                  makeDualGnssAlignerParameters(), 50U));
  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(TimePoint{}, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));

  const GnssLlaStamped gnss1Measurement = makeGnss1Measurement(TimePoint{});
  const GnssLlaStamped gnss2Measurement = makeGnss2MeasurementWithNominalBaseline(TimePoint{});
  const auto result = localizer.processDualGnssMeasurement(gnss1Measurement, gnss2Measurement);

  ASSERT_TRUE(result.success_);
  ASSERT_TRUE(result.rawMeasurement_T_enu_gnss1_.has_value());
  ASSERT_TRUE(result.rawMeasurement_T_enu_gnss2_.has_value());
}

TEST(GlobalInertialLocalizerTest, DualGnssMeasurementAcceptsGbasFixQuality) {
  CoordinateFramesManager::instance().clear();
  static_cast<void>(setCoordinateFramesForGnssTests());

  TrajectoryFusion localizer;
  ASSERT_TRUE(localizer.configure(TrajectoryFusion::Parameters{}, makeDualGnssSensorConfiguration(), makeTrajectoryEstimatorParameters(),
                                  makeDualGnssAlignerParameters(), 50U));
  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(TimePoint{}, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));

  const GnssLlaStamped gnss1Measurement = makeGnss1Measurement(TimePoint{}, GnssFixType::kGbasFix);
  const GnssLlaStamped gnss2Measurement = makeGnss2MeasurementWithNominalBaseline(TimePoint{}, GnssFixType::kGbasFix);

  const auto result = localizer.processDualGnssMeasurement(gnss1Measurement, gnss2Measurement);

  EXPECT_TRUE(result.success_);
  EXPECT_TRUE(result.TrajPoint_enu_base_.has_value());
}

TEST(GlobalInertialLocalizerTest, DualGnssMeasurementRejectsUnsupportedFixQuality) {
  CoordinateFramesManager::instance().clear();
  static_cast<void>(setCoordinateFramesForGnssTests());

  TrajectoryFusion localizer;
  ASSERT_TRUE(localizer.configure(TrajectoryFusion::Parameters{}, makeDualGnssSensorConfiguration(), makeTrajectoryEstimatorParameters(),
                                  makeDualGnssAlignerParameters(), 50U));
  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(TimePoint{}, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));

  const GnssLlaStamped gnss1Measurement(TimePoint{}, "gnss1", 47.0, 8.0, 500.0, GnssFixType::kFix, GeoCovarianceMatrix::Identity());
  const GnssLlaStamped gnss2Measurement(TimePoint{}, "gnss2", 47.0, 8.0, 500.0, GnssFixType::kRtkFix, GeoCovarianceMatrix::Identity());

  const auto result = localizer.processDualGnssMeasurement(gnss1Measurement, gnss2Measurement);

  EXPECT_FALSE(result.success_);
  EXPECT_FALSE(result.TrajPoint_enu_base_.has_value());
  EXPECT_FALSE(result.rawMeasurement_T_enu_gnss1_.has_value());
  EXPECT_FALSE(result.rawMeasurement_T_enu_gnss2_.has_value());
}

TEST(GlobalInertialLocalizerTest, DualGnssMeasurementRejectsBaselineMismatchWithStaticTransforms) {
  CoordinateFramesManager::instance().clear();
  static_cast<void>(setCoordinateFramesForGnssTests(Vector3(1.0F, 0.0F, 0.0F), Vector3(1.2F, 0.0F, 0.0F)));

  TrajectoryFusion localizer;
  ASSERT_TRUE(localizer.configure(TrajectoryFusion::Parameters{}, makeDualGnssSensorConfiguration(), makeTrajectoryEstimatorParameters(),
                                  makeDualGnssAlignerParameters(), 50U));
  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(TimePoint{}, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));

  const GnssLlaStamped gnss1Measurement(TimePoint{}, "gnss1", 47.0, 8.0, 500.0, GnssFixType::kRtkFix, GeoCovarianceMatrix::Identity());
  const GnssLlaStamped gnss2Measurement(TimePoint{}, "gnss2", 47.0, 8.0, 530.0, GnssFixType::kRtkFix, GeoCovarianceMatrix::Identity());

  const auto result = localizer.processDualGnssMeasurement(gnss1Measurement, gnss2Measurement);

  EXPECT_FALSE(result.success_);
  EXPECT_FALSE(result.TrajPoint_enu_base_.has_value());
}

TEST(GlobalInertialLocalizerTest, ProcessSlamMapToRobotTransformEstimatesEnuToMapTransform) {
  CoordinateFramesManager::instance().clear();
  const auto coordinateFrames = setCoordinateFramesForGnssTests();

  TrajectoryFusion localizer;
  ASSERT_TRUE(localizer.configure(TrajectoryFusion::Parameters{}, makeDualGnssSensorConfiguration(), makeTrajectoryEstimatorParameters(),
                                  makeDualGnssAlignerParameters(), 50U));
  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(TimePoint{}, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));

  const GnssLlaStamped gnss1Measurement = makeGnss1Measurement(TimePoint{});
  const GnssLlaStamped gnss2Measurement = makeGnss2MeasurementWithNominalBaseline(TimePoint{});
  const auto estimateResult = localizer.processDualGnssMeasurement(gnss1Measurement, gnss2Measurement);
  ASSERT_TRUE(estimateResult.success_);
  ASSERT_TRUE(estimateResult.TrajPoint_enu_base_.has_value());

  const TrajPoint TrajPoint_map_robot(estimateResult.TrajPoint_enu_base_->stamp_, coordinateFrames.mapFrameId_,
                                      coordinateFrames.baseFrameId_, Vector3(5.0F, 0.0F, 0.0F), Quaternion::Identity());
  const auto T_enu_map = localizer.estimate_T_enu_mapTransform(TrajPoint_map_robot);

  ASSERT_TRUE(T_enu_map.has_value());
  EXPECT_EQ(T_enu_map->parentFrameId_, coordinateFrames.enuFrameId_);
  EXPECT_EQ(T_enu_map->childFrameId_, coordinateFrames.mapFrameId_);
}

TEST(GlobalInertialLocalizerTest, ProcessSlamTrajPointAppliesRuntimeEnuToMapTransform) {
  CoordinateFramesManager::instance().clear();
  const auto coordinateFrames = setCoordinateFramesForGnssTests();

  TrajectoryFusion::Parameters parameters;
  parameters.fusionMasterMinDwellTime_ = TimeDuration::zero();
  parameters.fusionMasterGnssFreshnessThreshold_ = std::chrono::milliseconds(10);
  auto trajectoryEstimatorParameters = makeTrajectoryEstimatorParameters();
  trajectoryEstimatorParameters.minNumberOfImuReadingsForPropagation_ = 1U;

  TrajectoryFusion localizer;
  ASSERT_TRUE(localizer.configure(parameters, makeDualGnssSensorConfiguration(), trajectoryEstimatorParameters,
                                  makeDualGnssAlignerParameters(), 50U));

  const auto t0 = TimePoint(std::chrono::seconds(0));
  const auto t1 = TimePoint(std::chrono::seconds(1));
  const auto t2 = TimePoint(std::chrono::seconds(2));
  const auto tGnssBeforeSlam = TimePoint(std::chrono::milliseconds(2950));
  const auto tSlam = TimePoint(std::chrono::seconds(3));

  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(t0, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));
  ASSERT_TRUE(localizer.processDualGnssMeasurement(makeGnss1Measurement(t0), makeGnss2MeasurementWithNominalBaseline(t0)).success_);
  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(t1, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));
  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(t2, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));
  ASSERT_TRUE(
      localizer.processImuMeasurement(ImuStamped(tGnssBeforeSlam, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));

  const Vector3 slamTranslation_map(100.0F, 0.0F, 0.0F);
  const TrajPoint previousSlamTrajPoint_map_base(tGnssBeforeSlam, coordinateFrames.mapFrameId_, coordinateFrames.baseFrameId_,
                                                 slamTranslation_map, Quaternion::Identity());
  const auto bufferedSlamResult = localizer.processSlamTrajPoint_map_robot(previousSlamTrajPoint_map_base);
  EXPECT_FALSE(bufferedSlamResult.success_);

  auto geodeticAnchor = localizer.geodeticAnchor();
  ASSERT_TRUE(geodeticAnchor.has_value());
  const Vector3 wrongStaticTranslation_enu(1000.0F, 0.0F, 0.0F);
  geodeticAnchor->T_enu_map_ =
      TransformSe3(coordinateFrames.enuFrameId_, coordinateFrames.mapFrameId_, wrongStaticTranslation_enu, Quaternion::Identity());
  ASSERT_TRUE(localizer.setGeodeticAnchor(geodeticAnchor.value()));

  const GnssLlaStamped gnss1BeforeSlam(tGnssBeforeSlam, "gnss1", 47.00001, 8.00001, 500.1, GnssFixType::kRtkFix,
                                       GeoCovarianceMatrix::Identity());
  const GnssLlaStamped gnss2BeforeSlam(tGnssBeforeSlam, "gnss2", 47.00001, 8.000012636, 500.1, GnssFixType::kRtkFix,
                                       GeoCovarianceMatrix::Identity());
  const auto gnssResultBeforeSlam = localizer.processDualGnssMeasurement(gnss1BeforeSlam, gnss2BeforeSlam);
  ASSERT_TRUE(gnssResultBeforeSlam.success_);
  ASSERT_TRUE(gnssResultBeforeSlam.TrajPoint_enu_base_.has_value());

  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(tSlam, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));
  const TrajPoint slamTrajPoint_map_base(tSlam, coordinateFrames.mapFrameId_, coordinateFrames.baseFrameId_, slamTranslation_map,
                                         Quaternion::Identity());
  const auto slamResult = localizer.processSlamTrajPoint_map_robot(slamTrajPoint_map_base);

  ASSERT_TRUE(slamResult.success_);
  ASSERT_TRUE(slamResult.TrajPoint_enu_base_.has_value());
  ASSERT_TRUE(slamResult.T_enu_map_.has_value());
  EXPECT_EQ(localizer.fusionMaster(), FusionMaster::kSlam);
  const FloatingPointType continuityToleranceMeters{0.5F};
  EXPECT_NEAR((slamResult.TrajPoint_enu_base_->translation_ - gnssResultBeforeSlam.TrajPoint_enu_base_->translation_).norm(), 0.0F,
              continuityToleranceMeters);
  EXPECT_NEAR(slamResult.T_enu_map_->translation_.x(), gnssResultBeforeSlam.TrajPoint_enu_base_->translation_.x() - slamTranslation_map.x(),
              continuityToleranceMeters);

  const auto geodeticAnchorAfterSlam = localizer.geodeticAnchor();
  ASSERT_TRUE(geodeticAnchorAfterSlam.has_value());
  EXPECT_EQ(geodeticAnchorAfterSlam->T_enu_map_, geodeticAnchor->T_enu_map_);
}

TEST(GlobalInertialLocalizerTest, ProcessSlamTrajPointUsesPreviousRuntimeTransformWhenEnuTrajectoryCannotExtrapolate) {
  CoordinateFramesManager::instance().clear();
  const auto coordinateFrames = setCoordinateFramesForGnssTests();

  TrajectoryFusion::Parameters parameters;
  parameters.fusionMasterMinDwellTime_ = TimeDuration::zero();
  parameters.fusionMasterGnssFreshnessThreshold_ = std::chrono::milliseconds(10);
  auto trajectoryEstimatorParameters = makeTrajectoryEstimatorParameters();
  trajectoryEstimatorParameters.minNumberOfImuReadingsForPropagation_ = 1U;

  TrajectoryFusion localizer;
  ASSERT_TRUE(localizer.configure(parameters, makeDualGnssSensorConfiguration(), trajectoryEstimatorParameters,
                                  makeDualGnssAlignerParameters(), 50U));

  const auto t0 = TimePoint(std::chrono::seconds(0));
  const auto t1 = TimePoint(std::chrono::seconds(1));
  const auto t2 = TimePoint(std::chrono::seconds(2));
  const auto t3 = TimePoint(std::chrono::seconds(3));
  const auto t4 = TimePoint(std::chrono::seconds(4));

  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(t0, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));
  ASSERT_TRUE(localizer.processDualGnssMeasurement(makeGnss1Measurement(t0), makeGnss2MeasurementWithNominalBaseline(t0)).success_);

  const TrajPoint slamTrajPointAtGnssStamp_map_base(t0, coordinateFrames.mapFrameId_, coordinateFrames.baseFrameId_, Vector3::Zero(),
                                                    Quaternion::Identity());
  ASSERT_TRUE(localizer.estimate_T_enu_mapTransform(slamTrajPointAtGnssStamp_map_base).has_value());
  EXPECT_FALSE(localizer.processSlamTrajPoint_map_robot(slamTrajPointAtGnssStamp_map_base).success_);

  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(t1, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));
  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(t2, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));
  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(t3, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));
  ASSERT_TRUE(localizer.processImuMeasurement(ImuStamped(t4, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity())));

  const Vector3 currentSlamTranslation_map(4.0F, 0.0F, 0.0F);
  const TrajPoint currentSlamTrajPoint_map_base(t4, coordinateFrames.mapFrameId_, coordinateFrames.baseFrameId_, currentSlamTranslation_map,
                                                Quaternion::Identity());
  const auto slamResult = localizer.processSlamTrajPoint_map_robot(currentSlamTrajPoint_map_base);

  ASSERT_TRUE(slamResult.success_);
  ASSERT_TRUE(slamResult.T_enu_map_.has_value());
  EXPECT_EQ(localizer.fusionMaster(), FusionMaster::kSlam);
  const FloatingPointType continuityToleranceMeters{0.25F};
  EXPECT_NEAR(slamResult.T_enu_map_->translation_.norm(), 0.0F, continuityToleranceMeters);
}

}  // namespace spatial_atlas::slam
