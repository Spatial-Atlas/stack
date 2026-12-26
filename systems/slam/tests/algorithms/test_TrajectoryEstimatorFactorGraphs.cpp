#include <gtest/gtest.h>

#include <chrono>

#include <gtsam/inference/Symbol.h>

#include "slam/algorithms/TrajectoryEstimatorFactorGraphs.hpp"
#include "slam/kinematics/CoordinateFramesManager.hpp"

namespace spatial_atlas::slam::algorithms {

static TimePoint makeTimePoint(const int64_t seconds) {
  return TimePoint(std::chrono::seconds(seconds));
}

static CoordinateFrames setCoordinateFramesForEstimatorTests() {
  CoordinateFramesManager::instance().clear();
  CoordinateFrames coordinateFrames = CoordinateFramesManager::instance().coordinateFrames();
  coordinateFrames.baseFrameId_ = "base";
  coordinateFrames.imuFrameId_ = "imu";
  coordinateFrames.gnss1FrameId_ = "gnss1";
  coordinateFrames.gnss2FrameId_ = "gnss2";
  coordinateFrames.enuFrameId_ = "enu";
  coordinateFrames.utmFrameId_ = "utm";

  FrameTransformTable staticTransformTable;
  CoordinateFramesManager::instance().setStaticTransformTable(coordinateFrames, staticTransformTable);
  return coordinateFrames;
}

static ImuStamped makeImuMeasurement(const TimePoint& stamp, const Quaternion& orientation = Quaternion::Identity()) {
  return ImuStamped(stamp, "imu", Vector3::Zero(), Vector3::Zero(), orientation);
}

static GnssEnuStamped makeEnuGnssMeasurement(const TimePoint& stamp, const GeoVector3& position = GeoVector3::Zero(),
                                             const GnssFixType fixType = GnssFixType::kRtkFix) {
  GeoCovarianceMatrix covariance = GeoCovarianceMatrix::Identity();
  return GnssEnuStamped(stamp, "enu", position, fixType, covariance);
}

static TransformSe3 makeEnuBaseTransform(const Vector3& translation = Vector3::Zero(),
                                         const Quaternion& rotation = Quaternion::Identity()) {
  return TransformSe3("enu", "base", translation, rotation);
}

TEST(TrajectoryEstimatorFactorGraphsTest, ConfigureInitializesModelsAndParameters) {
  TrajectoryEstimatorFactorGraphs estimator;
  const TrajectoryEstimatorFactorGraphs::Parameters defaultParameters{};

  ASSERT_TRUE(estimator.configure(defaultParameters));
  EXPECT_EQ(estimator.numValues_, 0U);
  EXPECT_NE(estimator.priorPoseNoise_, nullptr);
  EXPECT_NE(estimator.priorVelocityNoise_, nullptr);
  EXPECT_NE(estimator.priorImuBiasNoise_, nullptr);
  EXPECT_NE(estimator.gnssGbasNoiseModel_, nullptr);
  EXPECT_NE(estimator.gnssRtkFixNoiseModel_, nullptr);
  EXPECT_NE(estimator.gnssRtkFloatNoiseModel_, nullptr);
  EXPECT_NE(estimator.imuPreintegrationParams_, nullptr);
}

TEST(TrajectoryEstimatorFactorGraphsTest, InitializeReturnsFirstEstimateAndIncrementsCounter) {
  const CoordinateFrames coordinateFrames = setCoordinateFramesForEstimatorTests();
  setCoordinateFramesForEstimatorTests();
  TrajectoryEstimatorFactorGraphs estimator;
  ASSERT_TRUE(estimator.configure(TrajectoryEstimatorFactorGraphs::Parameters{}));
  const TimePoint timestamp = makeTimePoint(0);
  const gtsam::Pose3 initialPose(gtsam::Rot3(), gtsam::Point3(2.0, -1.0, 0.5));
  const gtsam::Vector3 initialVelocity(0.0, 0.0, 0.0);
  const double kTranslationToleranceMeters = 1e-2;
  const float kRotationTolerance = 1e-5F;

  const auto estimate = estimator.initialize(timestamp, initialPose, initialVelocity);

  ASSERT_TRUE(estimate.has_value());
  EXPECT_EQ(estimator.numValues_, 1U);
  EXPECT_EQ(estimate->stamp_, timestamp);
  EXPECT_EQ(estimate->parentFrameId_, coordinateFrames.enuFrameId_);
  EXPECT_EQ(estimate->childFrameId_, coordinateFrames.baseFrameId_);
  EXPECT_NEAR(estimate->translation_.x(), 2.0, kTranslationToleranceMeters);
  EXPECT_NEAR(estimate->translation_.y(), -1.0, kTranslationToleranceMeters);
  EXPECT_NEAR(estimate->translation_.z(), 0.5, kTranslationToleranceMeters);
  EXPECT_TRUE(estimate->rotation_.coeffs().isApprox(Quaternion::Identity().coeffs(), kRotationTolerance));
}

TEST(TrajectoryEstimatorFactorGraphsTest, AddImuFactorReturnsFalseWhenTrajectoryIsEmpty) {
  TrajectoryEstimatorFactorGraphs estimator;
  ASSERT_TRUE(estimator.configure(TrajectoryEstimatorFactorGraphs::Parameters{}));
  const Trajectory emptyTrajectory;
  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(makeImuMeasurement(makeTimePoint(0)));
  const TimePoint maxTime = makeTimePoint(1);

  const bool added = estimator.addImuFactor(imuBuffer, emptyTrajectory, maxTime);

  EXPECT_FALSE(added);
}

TEST(TrajectoryEstimatorFactorGraphsTest, AddImuFactorStagesFactorAndValuesAfterInitialization) {
  setCoordinateFramesForEstimatorTests();
  TrajectoryEstimatorFactorGraphs estimator;
  ASSERT_TRUE(estimator.configure(TrajectoryEstimatorFactorGraphs::Parameters{}));
  const TimePoint t0 = makeTimePoint(0);
  const TimePoint t1 = makeTimePoint(1);
  const TimePoint t2 = makeTimePoint(2);
  const TimePoint t3 = makeTimePoint(3);
  ImuBuffer initializationImuBuffer;
  initializationImuBuffer.addMeasurement(makeImuMeasurement(t0));
  const gtsam::Pose3 initialPose(gtsam::Rot3(), gtsam::Point3(0.0, 0.0, 0.0));
  const gtsam::Vector3 initialVelocity(0.0, 0.0, 0.0);
  const auto firstEstimate = estimator.initialize(t0, initialPose, initialVelocity);
  ASSERT_TRUE(firstEstimate.has_value());

  Trajectory trajectory;
  trajectory.add(firstEstimate.value());
  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(makeImuMeasurement(t0));
  imuBuffer.addMeasurement(makeImuMeasurement(t1));
  imuBuffer.addMeasurement(makeImuMeasurement(t2));
  imuBuffer.addMeasurement(makeImuMeasurement(t3));

  const bool added = estimator.addImuFactor(imuBuffer, trajectory, t3);

  EXPECT_TRUE(added);
  EXPECT_EQ(estimator.graphFactors_.size(), 1U);
  EXPECT_EQ(estimator.graphValues_.size(), 3U);
}

TEST(TrajectoryEstimatorFactorGraphsTest, AddGnssFactorStagesMeasurementFactor) {
  TrajectoryEstimatorFactorGraphs estimator;
  ASSERT_TRUE(estimator.configure(TrajectoryEstimatorFactorGraphs::Parameters{}));
  const GnssEnuStamped gnssMeasurement = makeEnuGnssMeasurement(makeTimePoint(0), GeoVector3(1.0, 2.0, 3.0));

  const bool added = estimator.addGnssFactor(gnssMeasurement);

  EXPECT_TRUE(added);
  EXPECT_EQ(estimator.graphFactors_.size(), 1U);
}

TEST(TrajectoryEstimatorFactorGraphsTest, AddGnssFactorAcceptsGbasFixType) {
  TrajectoryEstimatorFactorGraphs estimator;
  ASSERT_TRUE(estimator.configure(TrajectoryEstimatorFactorGraphs::Parameters{}));
  const GnssEnuStamped gnssMeasurement = makeEnuGnssMeasurement(makeTimePoint(0), GeoVector3(1.0, 2.0, 3.0), GnssFixType::kGbasFix);

  const bool added = estimator.addGnssFactor(gnssMeasurement);

  EXPECT_TRUE(added);
  EXPECT_EQ(estimator.graphFactors_.size(), 1U);
}

TEST(TrajectoryEstimatorFactorGraphsTest, AddGnssFactorRejectsUnsupportedFixType) {
  TrajectoryEstimatorFactorGraphs estimator;
  ASSERT_TRUE(estimator.configure(TrajectoryEstimatorFactorGraphs::Parameters{}));
  const GnssEnuStamped gnssMeasurement = makeEnuGnssMeasurement(makeTimePoint(0), GeoVector3(1.0, 2.0, 3.0), GnssFixType::kFix);

  const bool added = estimator.addGnssFactor(gnssMeasurement);

  EXPECT_FALSE(added);
  EXPECT_EQ(estimator.graphFactors_.size(), 0U);
}

TEST(TrajectoryEstimatorFactorGraphsTest, updateFollowingDualGnssMeasurementInitializesOnFirstMeasurement) {
  const CoordinateFrames coordinateFrames = setCoordinateFramesForEstimatorTests();
  TrajectoryEstimatorFactorGraphs estimator;
  ASSERT_TRUE(estimator.configure(TrajectoryEstimatorFactorGraphs::Parameters{}));
  const Trajectory emptyTrajectory;
  ImuBuffer imuBuffer;
  const TimePoint t0 = makeTimePoint(0);
  imuBuffer.addMeasurement(makeImuMeasurement(t0));
  const TransformSe3 gnss1_T_enu_base = makeEnuBaseTransform(Vector3(0.0F, 0.0F, 0.0F));
  const TransformSe3 gnss2_T_enu_base = makeEnuBaseTransform(Vector3(0.2F, 0.0F, 0.0F));

  const auto estimate = estimator.updateFollowingDualGnssMeasurement(t0, emptyTrajectory, gnss1_T_enu_base, gnss2_T_enu_base, imuBuffer);

  ASSERT_TRUE(estimate.has_value());
  EXPECT_EQ(estimator.numValues_, 1U);
  EXPECT_EQ(estimate->parentFrameId_, coordinateFrames.enuFrameId_);
  EXPECT_EQ(estimate->childFrameId_, coordinateFrames.baseFrameId_);
}

TEST(TrajectoryEstimatorFactorGraphsTest, updateFollowingDualGnssMeasurementReturnsFollowUpEstimateAfterInitialization) {
  const CoordinateFrames coordinateFrames = setCoordinateFramesForEstimatorTests();
  TrajectoryEstimatorFactorGraphs estimator;
  ASSERT_TRUE(estimator.configure(TrajectoryEstimatorFactorGraphs::Parameters{}));
  const TimePoint t0 = makeTimePoint(0);
  const TimePoint t1 = makeTimePoint(1);
  const TimePoint t2 = makeTimePoint(2);
  const TimePoint t3 = makeTimePoint(3);

  Trajectory trajectory;
  ImuBuffer firstImuBuffer;
  firstImuBuffer.addMeasurement(makeImuMeasurement(t0));
  const TransformSe3 firstGnss1_T_enu_base = makeEnuBaseTransform(Vector3(0.0F, 0.0F, 0.0F));
  const TransformSe3 firstGnss2_T_enu_base = makeEnuBaseTransform(Vector3(0.2F, 0.0F, 0.0F));
  const auto firstEstimate =
      estimator.updateFollowingDualGnssMeasurement(t0, trajectory, firstGnss1_T_enu_base, firstGnss2_T_enu_base, firstImuBuffer);
  ASSERT_TRUE(firstEstimate.has_value());
  trajectory.add(firstEstimate.value());

  ImuBuffer followUpImuBuffer;
  followUpImuBuffer.addMeasurement(makeImuMeasurement(t0));
  followUpImuBuffer.addMeasurement(makeImuMeasurement(t1));
  followUpImuBuffer.addMeasurement(makeImuMeasurement(t2));
  followUpImuBuffer.addMeasurement(makeImuMeasurement(t3));
  const TransformSe3 followUpGnss1_T_enu_base = makeEnuBaseTransform(Vector3(0.4F, -0.2F, 0.1F));
  const TransformSe3 followUpGnss2_T_enu_base = makeEnuBaseTransform(Vector3(0.6F, -0.2F, 0.1F));

  const auto secondEstimate =
      estimator.updateFollowingDualGnssMeasurement(t3, trajectory, followUpGnss1_T_enu_base, followUpGnss2_T_enu_base, followUpImuBuffer);

  ASSERT_TRUE(secondEstimate.has_value());
  EXPECT_EQ(secondEstimate->stamp_, t3);
  EXPECT_EQ(secondEstimate->parentFrameId_, coordinateFrames.enuFrameId_);
  EXPECT_EQ(secondEstimate->childFrameId_, coordinateFrames.baseFrameId_);
  EXPECT_EQ(estimator.numValues_, 2U);
}

TEST(TrajectoryEstimatorFactorGraphsTest, UpdateFollowingSlamPoseReturnsNulloptWhenTrajectoryIsEmpty) {
  setCoordinateFramesForEstimatorTests();
  TrajectoryEstimatorFactorGraphs estimator;
  ASSERT_TRUE(estimator.configure(TrajectoryEstimatorFactorGraphs::Parameters{}));
  const Trajectory emptyTrajectory;
  ImuBuffer imuBuffer;
  const TrajPoint slamTrajPoint(makeTimePoint(0), "enu", "base", Vector3::Zero(), Quaternion::Identity());

  const auto estimate = estimator.updateFollowingSlamPose(emptyTrajectory, slamTrajPoint, imuBuffer);

  EXPECT_FALSE(estimate.has_value());
  EXPECT_EQ(estimator.numValues_, 0U);
}

TEST(TrajectoryEstimatorFactorGraphsTest, UpdateFollowingSlamPoseReturnsFollowUpEstimateAfterInitialization) {
  const CoordinateFrames coordinateFrames = setCoordinateFramesForEstimatorTests();
  TrajectoryEstimatorFactorGraphs estimator;
  ASSERT_TRUE(estimator.configure(TrajectoryEstimatorFactorGraphs::Parameters{}));
  const TimePoint t0 = makeTimePoint(0);
  const TimePoint t1 = makeTimePoint(1);
  const TimePoint t2 = makeTimePoint(2);
  const TimePoint t3 = makeTimePoint(3);

  Trajectory trajectory;
  ImuBuffer firstImuBuffer;
  firstImuBuffer.addMeasurement(makeImuMeasurement(t0));
  const gtsam::Pose3 initialPose(gtsam::Rot3(), gtsam::Point3(0.0, 0.0, 0.0));
  const gtsam::Vector3 initialVelocity(0.0, 0.0, 0.0);
  const auto firstEstimate = estimator.initialize(t0, initialPose, initialVelocity);
  ASSERT_TRUE(firstEstimate.has_value());
  trajectory.add(firstEstimate.value());

  ImuBuffer followUpImuBuffer;
  followUpImuBuffer.addMeasurement(makeImuMeasurement(t0));
  followUpImuBuffer.addMeasurement(makeImuMeasurement(t1));
  followUpImuBuffer.addMeasurement(makeImuMeasurement(t2));
  followUpImuBuffer.addMeasurement(makeImuMeasurement(t3));
  const TrajPoint slamTrajPoint(t3, "enu", "base", Vector3(0.4F, -0.2F, 0.1F), Quaternion::Identity());

  const auto secondEstimate = estimator.updateFollowingSlamPose(trajectory, slamTrajPoint, followUpImuBuffer);

  ASSERT_TRUE(secondEstimate.has_value());
  EXPECT_EQ(secondEstimate->stamp_, t3);
  EXPECT_EQ(secondEstimate->parentFrameId_, coordinateFrames.enuFrameId_);
  EXPECT_EQ(secondEstimate->childFrameId_, coordinateFrames.baseFrameId_);
  EXPECT_EQ(estimator.numValues_, 2U);
}

TEST(TrajectoryEstimatorFactorGraphsTest, MarginalizeAndResetGraphKeepsSingleLatestState) {
  setCoordinateFramesForEstimatorTests();
  TrajectoryEstimatorFactorGraphs estimator;
  ASSERT_TRUE(estimator.configure(TrajectoryEstimatorFactorGraphs::Parameters{}));
  const TimePoint t0 = makeTimePoint(0);
  const gtsam::Pose3 initialPose(gtsam::Rot3(), gtsam::Point3(1.0, -2.0, 0.5));
  const gtsam::Vector3 initialVelocity(0.2, -0.1, 0.0);
  const auto firstEstimate = estimator.initialize(t0, initialPose, initialVelocity);
  ASSERT_TRUE(firstEstimate.has_value());
  const size_t kExpectedNumValuesAfterReset = 1U;
  ASSERT_TRUE(estimator.lastOptimizedValues_.has_value());
  const gtsam::Pose3 latestPose{estimator.lastOptimizedValues_->at<gtsam::Pose3>(gtsam::symbol_shorthand::X(estimator.numValues_ - 1U))};
  const gtsam::Vector3 latestVelocity{
      estimator.lastOptimizedValues_->at<gtsam::Vector3>(gtsam::symbol_shorthand::V(estimator.numValues_ - 1U))};
  const gtsam::imuBias::ConstantBias latestBias{
      estimator.lastOptimizedValues_->at<gtsam::imuBias::ConstantBias>(gtsam::symbol_shorthand::B(estimator.numValues_ - 1U))};

  const bool marginalized = estimator.marginalizeAndResetGraph(latestPose, latestVelocity, latestBias);

  ASSERT_TRUE(marginalized);
  EXPECT_EQ(estimator.numValues_, kExpectedNumValuesAfterReset);
  ASSERT_TRUE(estimator.lastOptimizedValues_.has_value());
  EXPECT_TRUE(estimator.lastOptimizedValues_->exists(gtsam::symbol_shorthand::X(0)));
  EXPECT_TRUE(estimator.lastOptimizedValues_->exists(gtsam::symbol_shorthand::V(0)));
  EXPECT_TRUE(estimator.lastOptimizedValues_->exists(gtsam::symbol_shorthand::B(0)));
}

}  // namespace spatial_atlas::slam::algorithms
