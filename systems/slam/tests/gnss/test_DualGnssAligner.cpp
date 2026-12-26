#include <gtest/gtest.h>

#include <chrono>
#include <cmath>

#include "slam/gnss/DualGnssAligner.hpp"
#include "slam/kinematics/CoordinateFramesManager.hpp"

namespace spatial_atlas::slam::gnss {

// Test plan for DualGnssAligner:
// Covered behavior:
// - Yaw-validation happy path with valid static baseline and non-degenerate horizontal geometry.
// - Core rejection paths: missing static transform, baseline length mismatch, and near-vertical baseline.
// - TRIAD orientation estimation success/failure on minimum required inputs.
//
// Existing gaps:
// - Parameter boundary checks (exactly at thresholds) are not covered.
// - These tests validate numeric outputs only; they do not assert emitted log messages.
// - Integration with TrajectoryFusion is covered in separate tests, not here.
CoordinateFrames configureDualGnssFrames(const std::optional<Vector3>& t_gnss1_gnss2 = Vector3(1.0F, 0.0F, 0.0F)) {
  CoordinateFrames coordinateFrames = CoordinateFramesManager::instance().coordinateFrames();
  coordinateFrames.gnss1FrameId_ = "gnss1";
  coordinateFrames.gnss2FrameId_ = "gnss2";
  coordinateFrames.baseFrameId_ = "base";
  coordinateFrames.imuFrameId_ = "imu";
  coordinateFrames.enuFrameId_ = "enu";
  FrameTransformTable staticTransformTable;
  const TransformSe3 T_base_gnss1(coordinateFrames.baseFrameId_, coordinateFrames.gnss1FrameId_, Vector3::Zero(), Quaternion::Identity());
  staticTransformTable.insert_or_assign(TransformSe3::buildTransformSymbol(T_base_gnss1.parentFrameId_, T_base_gnss1.childFrameId_),
                                        T_base_gnss1);
  if (t_gnss1_gnss2.has_value()) {
    const TransformSe3 T_gnss1_gnss2(coordinateFrames.gnss1FrameId_, coordinateFrames.gnss2FrameId_, t_gnss1_gnss2.value(),
                                     Quaternion::Identity());
    const TransformSe3 T_base_gnss2(coordinateFrames.baseFrameId_, coordinateFrames.gnss2FrameId_,
                                    T_base_gnss1.translation_ + t_gnss1_gnss2.value(), Quaternion::Identity());
    staticTransformTable.insert_or_assign(TransformSe3::buildTransformSymbol(T_gnss1_gnss2.parentFrameId_, T_gnss1_gnss2.childFrameId_),
                                          T_gnss1_gnss2);
    staticTransformTable.insert_or_assign(TransformSe3::buildTransformSymbol(T_base_gnss2.parentFrameId_, T_base_gnss2.childFrameId_),
                                          T_base_gnss2);
  }
  CoordinateFramesManager::instance().setStaticTransformTable(coordinateFrames, staticTransformTable);
  return coordinateFrames;
}

class DualGnssAlignerTest : public ::testing::Test {
 protected:
  void TearDown() override {
    CoordinateFramesManager::instance().clear();
  }
};

TEST_F(DualGnssAlignerTest, ValidateAbsoluteYawReturnsTrueForValidDualGnssData) {
  configureDualGnssFrames(Vector3(1.0F, 0.0F, 0.0F));

  const TimePoint stamp(std::chrono::seconds(1));
  const GnssEnuStamped gnss1Measurement(stamp, "gnss1", GeoVector3(10.0, 20.0, 0.0), GnssFixType::kRtkFix);
  const GnssEnuStamped gnss2Measurement(stamp, "gnss2", GeoVector3(9.0, 20.0, 0.0), GnssFixType::kRtkFix);

  DualGnssAligner aligner;
  EXPECT_TRUE(aligner.validateAbsoluteYawBasedOnDualAntennaPositions(gnss1Measurement, gnss2Measurement,
                                                                     sensors::GnssConfig::DualBaselineAxis::kForward));
}

TEST_F(DualGnssAlignerTest, ValidateAbsoluteYawReturnsTrueForLateralBaselineAxis) {
  configureDualGnssFrames(Vector3(1.0F, 0.0F, 0.0F));

  const TimePoint stamp(std::chrono::seconds(1));
  const GnssEnuStamped gnss1Measurement(stamp, "gnss1", GeoVector3(10.0, 20.0, 0.0), GnssFixType::kRtkFix);
  const GnssEnuStamped gnss2Measurement(stamp, "gnss2", GeoVector3(9.0, 20.0, 0.0), GnssFixType::kRtkFix);

  DualGnssAligner aligner;
  EXPECT_TRUE(aligner.validateAbsoluteYawBasedOnDualAntennaPositions(gnss1Measurement, gnss2Measurement,
                                                                     sensors::GnssConfig::DualBaselineAxis::kLateral));
}

TEST_F(DualGnssAlignerTest, ValidateAbsoluteYawRejectsWhenGnssStaticTransformIsUnavailable) {
  // The aligner first validates the expected GNSS baseline against static transforms.
  // With no gnss1->gnss2 transform available, alignment must be rejected immediately.
  configureDualGnssFrames(std::nullopt);

  const TimePoint stamp(std::chrono::seconds(1));
  const GnssEnuStamped gnss1Measurement(stamp, "gnss1", GeoVector3(0.0, 0.0, 0.0), GnssFixType::kRtkFix);
  const GnssEnuStamped gnss2Measurement(stamp, "gnss2", GeoVector3(1.0, 0.0, 0.0), GnssFixType::kRtkFix);

  DualGnssAligner aligner;
  EXPECT_FALSE(aligner.validateAbsoluteYawBasedOnDualAntennaPositions(gnss1Measurement, gnss2Measurement,
                                                                      sensors::GnssConfig::DualBaselineAxis::kForward));
}

TEST_F(DualGnssAlignerTest, ValidateAbsoluteYawRejectsWhenMeasuredBaselineLengthMismatchesExpectedStaticBaseline) {
  // Expected baseline length comes from static transform norm: ||(2,0,0)|| = 2 m.
  // Measured baseline from samples is ||(0,0,0) - (1,0,0)|| = 1 m.
  // The 1 m error exceeds default tolerance (0.5 m), so rejection is expected.
  configureDualGnssFrames(Vector3(2.0F, 0.0F, 0.0F));

  const TimePoint stamp(std::chrono::seconds(1));
  const GnssEnuStamped gnss1Measurement(stamp, "gnss1", GeoVector3(0.0, 0.0, 0.0), GnssFixType::kRtkFix);
  const GnssEnuStamped gnss2Measurement(stamp, "gnss2", GeoVector3(1.0, 0.0, 0.0), GnssFixType::kRtkFix);

  DualGnssAligner aligner;
  EXPECT_FALSE(aligner.validateAbsoluteYawBasedOnDualAntennaPositions(gnss1Measurement, gnss2Measurement,
                                                                      sensors::GnssConfig::DualBaselineAxis::kForward));
}

TEST_F(DualGnssAlignerTest, ValidateAbsoluteYawRejectsDegenerateHorizontalBaselineEvenWhen3dBaselineIsValid) {
  // Static and measured 3D baselines both have norm 0.2 m, so baseline-length checks pass.
  // However, horizontal norm hypot(dx, dy) is 0, which is below the minimum horizontal
  // baseline threshold required for a stable yaw estimate, so alignment must be rejected.
  configureDualGnssFrames(Vector3(0.0F, 0.0F, 0.2F));

  const TimePoint stamp(std::chrono::seconds(1));
  const GnssEnuStamped gnss1Measurement(stamp, "gnss1", GeoVector3(0.0, 0.0, 0.0), GnssFixType::kRtkFix);
  const GnssEnuStamped gnss2Measurement(stamp, "gnss2", GeoVector3(0.0, 0.0, -0.2), GnssFixType::kRtkFix);

  DualGnssAligner aligner;
  EXPECT_FALSE(aligner.validateAbsoluteYawBasedOnDualAntennaPositions(gnss1Measurement, gnss2Measurement,
                                                                      sensors::GnssConfig::DualBaselineAxis::kForward));
}

TEST_F(DualGnssAlignerTest, EstimateOrientationReturnsValueWhenInputsAreConsistent) {
  configureDualGnssFrames(Vector3(1.0F, 0.0F, 0.0F));

  const TimePoint stamp(std::chrono::seconds(1));
  const GnssEnuStamped gnss1Measurement(stamp, "gnss1", GeoVector3(0.0, 0.0, 0.0), GnssFixType::kRtkFix);
  const GnssEnuStamped gnss2Measurement(stamp, "gnss2", GeoVector3(1.0, 0.0, 0.0), GnssFixType::kRtkFix);

  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(ImuStamped(stamp, "imu", Vector3::Zero(), Vector3::Zero(), Quaternion::Identity()));

  DualGnssAligner aligner;
  const auto estimatedOrientation = aligner.estimateOrientationBasedOnDualAntennaPositionsAndIMuAttitude(
      gnss1Measurement, gnss2Measurement, sensors::GnssConfig::DualBaselineAxis::kForward, imuBuffer);

  ASSERT_TRUE(estimatedOrientation.has_value());
  EXPECT_NEAR(estimatedOrientation->norm(), 1.0, 1e-6);
}

TEST_F(DualGnssAlignerTest, EstimateOrientationReturnsNulloptWithoutImuMeasurements) {
  configureDualGnssFrames(Vector3(1.0F, 0.0F, 0.0F));

  const TimePoint stamp(std::chrono::seconds(1));
  const GnssEnuStamped gnss1Measurement(stamp, "gnss1", GeoVector3(0.0, 0.0, 0.0), GnssFixType::kRtkFix);
  const GnssEnuStamped gnss2Measurement(stamp, "gnss2", GeoVector3(1.0, 0.0, 0.0), GnssFixType::kRtkFix);

  DualGnssAligner aligner;
  ImuBuffer imuBuffer;
  const auto estimatedOrientation = aligner.estimateOrientationBasedOnDualAntennaPositionsAndIMuAttitude(
      gnss1Measurement, gnss2Measurement, sensors::GnssConfig::DualBaselineAxis::kForward, imuBuffer);

  EXPECT_FALSE(estimatedOrientation.has_value());
}

}  // namespace spatial_atlas::slam::gnss
