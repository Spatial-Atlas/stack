#include <gtest/gtest.h>

#include <chrono>
#include <numbers>

#include <logging/typedefs.hpp>

#include <sensors/ImuStamped.hpp>
#include <sensors/PointCloudStamped.hpp>

#include "slam/behavior/initial_guess_search.hpp"
#include "slam/data_structures/Map.hpp"
#include "slam/kinematics/CoordinateFramesManager.hpp"

namespace spatial_atlas::slam::behavior {

// NOLINTBEGIN(bugprone-unchecked-optional-access)

class InitialGuessSearchTest : public ::testing::Test {
 protected:
  void SetUp() override {
    const CoordinateFrames coordinateFrames{
        .imuFrameId_ = "imu",
        .lidarFrameId_ = "lidar",
        .baseFrameId_ = "base",
        .estimationFrameId_ = "estimation",
        .odometryFrameId_ = "odom",
        .mapFrameId_ = "map",
    };
    FrameTransformTable staticTransformTable;
    const TransformSe3 T_base_imu(coordinateFrames.baseFrameId_, coordinateFrames.imuFrameId_);      // NOLINT
    const TransformSe3 T_base_lidar(coordinateFrames.baseFrameId_, coordinateFrames.lidarFrameId_);  // NOLINT
    staticTransformTable.insert_or_assign(TransformSe3::buildTransformSymbol(T_base_imu.parentFrameId_, T_base_imu.childFrameId_),
                                          T_base_imu);
    staticTransformTable.insert_or_assign(TransformSe3::buildTransformSymbol(T_base_lidar.parentFrameId_, T_base_lidar.childFrameId_),
                                          T_base_lidar);
    static_cast<void>(CoordinateFramesManager::instance().setStaticTransformTable(coordinateFrames, staticTransformTable));
  }

  void TearDown() override {
    CoordinateFramesManager::instance().clear();
  }
};

TEST_F(InitialGuessSearchTest, FindInitialGuessSignature) {
  // Prepare data
  const logging::TimePoint now{logging::Clock::now()};
  const std::string parentFrameId{"map"};
  const std::string childFrameId{"base"};
  const PointCloudStamped pc(now, parentFrameId, {});
  const Map map;
  const ImuBuffer imuBuffer;
  const ImuTiltEstimatorParameters imuTiltEstimatorParameters;
  const TransformSe3 identityTransform{parentFrameId, childFrameId};  // NOLINT

  // Find initial guess
  auto result = findInitialGuess(pc, map, imuBuffer, InitialGuessMethod::kIdentityTransform, imuTiltEstimatorParameters);

  // Assert on result
  ASSERT_NE(result, std::nullopt);
  ASSERT_EQ(result->initialGuess_.parentFrameId_, identityTransform.parentFrameId_);
  ASSERT_EQ(result->initialGuess_.childFrameId_, identityTransform.childFrameId_);
  ASSERT_EQ(result->initialGuess_.translation_, identityTransform.translation_);
  ASSERT_EQ(result->initialGuess_.rotation_, identityTransform.rotation_);
}

TEST_F(InitialGuessSearchTest, FindInitialGuessWithAhrsTiltUsesInterpolatedImuOrientation) {
  const TimePoint t0{std::chrono::nanoseconds(0)};
  const TimePoint t1{std::chrono::seconds(2)};
  const TimePoint tMid{std::chrono::seconds(1)};
  const PointCloudStamped pc(tMid, "map", {});
  const Map map;

  const Quaternion orientation0{Quaternion::Identity()};
  static constexpr FloatingPointType kHalfPiRadians{1.57079632679F};
  const Quaternion orientation1{AngleAxis(kHalfPiRadians, Vector3::UnitX())};
  const ImuTiltEstimatorParameters imuTiltEstimatorParameters;

  ImuBuffer imuBuffer;
  ASSERT_TRUE(imuBuffer.addMeasurement(ImuStamped(t0, "base", Vector3::Zero(), Vector3::Zero(), orientation0)));
  ASSERT_TRUE(imuBuffer.addMeasurement(ImuStamped(t1, "base", Vector3::Zero(), Vector3::Zero(), orientation1)));

  const auto result = findInitialGuess(pc, map, imuBuffer, InitialGuessMethod::kIdentityTransformWithAhrsTilt, imuTiltEstimatorParameters);

  ASSERT_TRUE(result.has_value());
  const auto expectedImu = interpolate(ImuStamped(t0, "base", Vector3::Zero(), Vector3::Zero(), orientation0),
                                       ImuStamped(t1, "base", Vector3::Zero(), Vector3::Zero(), orientation1), tMid);
  const Vector3 map_gravityVector(0.0F, 0.0F, -1.0F);
  const Vector3 expected_base_gravityVector = (expectedImu.orientation_.inverse() * map_gravityVector).normalized();
  const Vector3 actual_base_gravityVector = (result->initialGuess_.rotation_.inverse() * map_gravityVector).normalized();
  EXPECT_TRUE(actual_base_gravityVector.isApprox(expected_base_gravityVector, 1e-5F));
}

TEST_F(InitialGuessSearchTest, FindInitialGuessWithTiltFromImuUsesTiltWhenNearZeroVelocity) {
  const TimePoint t0{std::chrono::seconds(0)};
  const TimePoint t1{std::chrono::milliseconds(500)};
  const TimePoint t2{std::chrono::seconds(1)};
  const PointCloudStamped pc(t2, "map", {});
  const Map map;

  static constexpr FloatingPointType kSmallRollRadians = 0.15F;
  const Quaternion R_map_base{AngleAxis(kSmallRollRadians, Vector3::UnitX())};
  const Vector3 map_gravityVector(0.0F, 0.0F, -1.0F);
  const Vector3 expected_base_gravityVector = (R_map_base.inverse() * map_gravityVector).normalized();
  const Vector3 base_Accel = -expected_base_gravityVector * 9.80665F;
  const Vector3 base_Omega(0.01F, 0.01F, 0.01F);

  ImuBuffer imuBuffer;
  ASSERT_TRUE(imuBuffer.addMeasurement(ImuStamped(t0, "base", base_Accel, base_Omega, R_map_base)));
  ASSERT_TRUE(imuBuffer.addMeasurement(ImuStamped(t1, "base", base_Accel, base_Omega, R_map_base)));
  ASSERT_TRUE(imuBuffer.addMeasurement(ImuStamped(t2, "base", base_Accel, base_Omega, R_map_base)));

  ImuTiltEstimatorParameters imuTiltEstimatorParameters;
  imuTiltEstimatorParameters.timeWindowSeconds_ = 1.0;
  imuTiltEstimatorParameters.maxMeanAngularVelocityRadPerSec_ = 0.2;
  imuTiltEstimatorParameters.maxMeanAccelerationNormErrorMetersPerSecond2_ = 0.1;

  const auto result = findInitialGuess(pc, map, imuBuffer, InitialGuessMethod::kIdentityTransformWithImuTilt, imuTiltEstimatorParameters);

  ASSERT_TRUE(result.has_value());
  const Vector3 actual_base_gravityVector = (result->initialGuess_.rotation_.inverse() * map_gravityVector).normalized();
  EXPECT_TRUE(actual_base_gravityVector.isApprox(expected_base_gravityVector, 1e-5F));
}

TEST_F(InitialGuessSearchTest, FindInitialGuessWithTiltFromFrdImuUsesNominalFrdLevelOrientation) {
  const TimePoint t0{std::chrono::seconds(0)};
  const TimePoint t1{std::chrono::milliseconds(500)};
  const TimePoint t2{std::chrono::seconds(1)};
  const PointCloudStamped pc(t2, "map", {});
  const Map map;

  const Vector3 base_Accel(0.0F, 0.0F, -9.80665F);
  const Vector3 base_Omega(0.01F, 0.01F, 0.01F);

  ImuBuffer imuBuffer;
  ASSERT_TRUE(imuBuffer.addMeasurement(ImuStamped(t0, "base", base_Accel, base_Omega)));
  ASSERT_TRUE(imuBuffer.addMeasurement(ImuStamped(t1, "base", base_Accel, base_Omega)));
  ASSERT_TRUE(imuBuffer.addMeasurement(ImuStamped(t2, "base", base_Accel, base_Omega)));

  ImuTiltEstimatorParameters imuTiltEstimatorParameters;
  imuTiltEstimatorParameters.timeWindowSeconds_ = 1.0;
  imuTiltEstimatorParameters.maxMeanAngularVelocityRadPerSec_ = 0.2;
  imuTiltEstimatorParameters.maxMeanAccelerationNormErrorMetersPerSecond2_ = 0.1;
  imuTiltEstimatorParameters.bodyFrameConvention_ = sensors::ImuConfig::FrameConvention::kFrd;

  const auto result = findInitialGuess(pc, map, imuBuffer, InitialGuessMethod::kIdentityTransformWithImuTilt, imuTiltEstimatorParameters);

  ASSERT_TRUE(result.has_value());
  const Quaternion expected_R_map_base{AngleAxis(std::numbers::pi_v<FloatingPointType>, Vector3::UnitX())};
  const Quaternion delta = (expected_R_map_base.inverse() * result->initialGuess_.rotation_).normalized();
  EXPECT_LE(AngleAxis(delta).angle(), 1e-5F);
}

TEST_F(InitialGuessSearchTest, FindInitialGuessWithTiltFromImuRejectsNonStationaryWindow) {
  const TimePoint t0{std::chrono::seconds(0)};
  const TimePoint t1{std::chrono::milliseconds(500)};
  const TimePoint t2{std::chrono::seconds(1)};
  const PointCloudStamped pc(t2, "map", {});
  const Map map;

  static constexpr FloatingPointType kSmallRollRadians = 0.15F;
  const Quaternion R_map_base{AngleAxis(kSmallRollRadians, Vector3::UnitX())};
  const Vector3 map_gravityVector(0.0F, 0.0F, -1.0F);
  const Vector3 base_gravityVector = (R_map_base.inverse() * map_gravityVector).normalized();
  const Vector3 base_Accel = -base_gravityVector * 9.80665F;
  const Vector3 base_Omega(2.0F, 0.0F, 0.0F);

  ImuBuffer imuBuffer;
  ASSERT_TRUE(imuBuffer.addMeasurement(ImuStamped(t0, "base", base_Accel, base_Omega, R_map_base)));
  ASSERT_TRUE(imuBuffer.addMeasurement(ImuStamped(t1, "base", base_Accel, base_Omega, R_map_base)));
  ASSERT_TRUE(imuBuffer.addMeasurement(ImuStamped(t2, "base", base_Accel, base_Omega, R_map_base)));

  ImuTiltEstimatorParameters imuTiltEstimatorParameters;
  imuTiltEstimatorParameters.timeWindowSeconds_ = 1.0;
  imuTiltEstimatorParameters.maxMeanAngularVelocityRadPerSec_ = 0.2;
  imuTiltEstimatorParameters.maxMeanAccelerationNormErrorMetersPerSecond2_ = 0.1;

  const auto result = findInitialGuess(pc, map, imuBuffer, InitialGuessMethod::kIdentityTransformWithImuTilt, imuTiltEstimatorParameters);

  ASSERT_FALSE(result.has_value());
}

// NOLINTEND(bugprone-unchecked-optional-access)

}  // namespace spatial_atlas::slam::behavior
