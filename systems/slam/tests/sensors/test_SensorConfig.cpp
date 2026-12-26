#include <gtest/gtest.h>

#include "slam/sensors/SensorConfig.hpp"

namespace spatial_atlas::slam::sensors {

TEST(SensorMaskTest, BitwiseOperatorsAndRequiredMaskCheckWorkForCombinations) {
  const SensorMask requiredSensors = SensorMask::kLidar | SensorMask::kImu;

  EXPECT_TRUE(hasRequiredSensor(requiredSensors, SensorMask::kLidar));
  EXPECT_TRUE(hasRequiredSensor(requiredSensors, SensorMask::kImu));
  EXPECT_FALSE(hasRequiredSensor(requiredSensors, SensorMask::kGnss));
}

TEST(SensorConfigTest, DefaultSensorSuiteConfigurationStartsEmpty) {
  SensorSuiteConfig sensorsConfiguration;

  EXPECT_FALSE(sensorsConfiguration.lidar_.has_value());
  EXPECT_FALSE(sensorsConfiguration.imu_.has_value());
  EXPECT_FALSE(sensorsConfiguration.gnss_.has_value());
}

TEST(SensorConfigTest, GnssConfigStoresModeAndBaselineAxis) {
  GnssConfig gnssConfiguration;
  gnssConfiguration.mode_ = GnssConfig::Mode::kDual;
  gnssConfiguration.dualBaselineAxis_ = GnssConfig::DualBaselineAxis::kForward;

  EXPECT_EQ(gnssConfiguration.mode_, GnssConfig::Mode::kDual);
  ASSERT_TRUE(gnssConfiguration.dualBaselineAxis_.has_value());
  EXPECT_EQ(gnssConfiguration.dualBaselineAxis_.value(), GnssConfig::DualBaselineAxis::kForward);
}

TEST(SensorConfigTest, ImuFrameConventionDefaultsToFlu) {
  const ImuConfig imuConfiguration;

  EXPECT_EQ(imuConfiguration.gravityDirection_, ImuConfig::GravityDirection::kUp);
  EXPECT_EQ(convertToString(imuConfiguration.gravityDirection_), "up");
  EXPECT_DOUBLE_EQ(imuConfiguration.gravityMagnitude_, 9.80665);
  EXPECT_EQ(imuConfiguration.frameConvention_, ImuConfig::FrameConvention::kFlu);
  EXPECT_EQ(convertToString(imuConfiguration.frameConvention_), "flu");
}

TEST(SensorConfigTest, ImuGravityDirectionParsesFromString) {
  EXPECT_EQ(parseGravityDirectionFromString("up"), ImuConfig::GravityDirection::kUp);
  EXPECT_EQ(parseGravityDirectionFromString("down"), ImuConfig::GravityDirection::kDown);
  EXPECT_FALSE(parseGravityDirectionFromString("invalid").has_value());
}

TEST(SensorConfigTest, ImuFrameConventionParsesFromString) {
  EXPECT_EQ(parseFrameConventionFromString("flu"), ImuConfig::FrameConvention::kFlu);
  EXPECT_EQ(parseFrameConventionFromString("frd"), ImuConfig::FrameConvention::kFrd);
  EXPECT_FALSE(parseFrameConventionFromString("ned").has_value());
}

}  // namespace spatial_atlas::slam::sensors
