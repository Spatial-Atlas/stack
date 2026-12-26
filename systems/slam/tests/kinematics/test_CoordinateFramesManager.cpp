#include <gtest/gtest.h>

#include "slam/kinematics/CoordinateFramesManager.hpp"

namespace spatial_atlas::slam {

class CoordinateFramesManagerTest : public ::testing::Test {
 protected:
  void TearDown() override {
    CoordinateFramesManager::instance().clear();
  }
};

TEST_F(CoordinateFramesManagerTest, SetStaticTransformTableUsesInputTable) {
  const CoordinateFrames coordinateFrames{
      .imuFrameId_ = "imu",
      .lidarFrameId_ = "lidar",
      .baseFrameId_ = "base",
      .gnss1FrameId_ = "gnss1",
      .estimationFrameId_ = "estimation",
      .odometryFrameId_ = "odom",
      .mapFrameId_ = "map",
      .enuFrameId_ = "enu",
      .utmFrameId_ = "utm",
  };
  FrameTransformTable staticTransformTableInput;
  const TransformSe3 T_base_imu("base", "imu", Vector3::Zero(), Quaternion::Identity());
  const TransformSe3 T_base_lidar("base", "lidar", Vector3::Zero(), Quaternion::Identity());
  staticTransformTableInput.insert_or_assign(TransformSe3::buildTransformSymbol(T_base_imu.parentFrameId_, T_base_imu.childFrameId_),
                                             T_base_imu);
  staticTransformTableInput.insert_or_assign(TransformSe3::buildTransformSymbol(T_base_lidar.parentFrameId_, T_base_lidar.childFrameId_),
                                             T_base_lidar);
  const auto& staticTransformTable =
      CoordinateFramesManager::instance().setStaticTransformTable(coordinateFrames, staticTransformTableInput);

  EXPECT_FALSE(staticTransformTable.empty());
}

TEST_F(CoordinateFramesManagerTest, LookupStaticTransformUsesManagerTable) {
  const CoordinateFrames coordinateFrames{
      .imuFrameId_ = "imu",
      .lidarFrameId_ = "lidar",
      .baseFrameId_ = "base",
      .gnss1FrameId_ = "gnss1",
      .estimationFrameId_ = "estimation",
      .odometryFrameId_ = "odom",
      .mapFrameId_ = "map",
      .enuFrameId_ = "enu",
      .utmFrameId_ = "utm",
  };
  FrameTransformTable staticTransformTableInput;
  const TransformSe3 T_base_imu("base", "imu", Vector3::Zero(), Quaternion::Identity());
  const TransformSe3 T_base_lidar("base", "lidar", Vector3::Zero(), Quaternion::Identity());
  staticTransformTableInput.insert_or_assign(TransformSe3::buildTransformSymbol(T_base_imu.parentFrameId_, T_base_imu.childFrameId_),
                                             T_base_imu);
  staticTransformTableInput.insert_or_assign(TransformSe3::buildTransformSymbol(T_base_lidar.parentFrameId_, T_base_lidar.childFrameId_),
                                             T_base_lidar);
  static_cast<void>(CoordinateFramesManager::instance().setStaticTransformTable(coordinateFrames, staticTransformTableInput));

  const auto transform = CoordinateFramesManager::instance().lookupStaticTransform("base", "lidar");

  ASSERT_TRUE(transform.has_value());
  EXPECT_EQ(transform->parentFrameId_, "base");
  EXPECT_EQ(transform->childFrameId_, "lidar");
}

TEST_F(CoordinateFramesManagerTest, ReturnsNulloptWhenNotConfigured) {
  const auto transform = CoordinateFramesManager::instance().lookupStaticTransform("base", "lidar");
  EXPECT_FALSE(transform.has_value());
}

TEST_F(CoordinateFramesManagerTest, ExposesConfiguredFrameIds) {
  const CoordinateFrames configuredInputFrames{
      .imuFrameId_ = "imu",
      .lidarFrameId_ = "lidar",
      .baseFrameId_ = "base",
      .gnss1FrameId_ = "gnss1",
      .estimationFrameId_ = "estimation",
      .odometryFrameId_ = "odom",
      .mapFrameId_ = "map",
      .enuFrameId_ = "enu",
      .utmFrameId_ = "utm",
  };
  FrameTransformTable staticTransformTableInput;
  const TransformSe3 T_base_imu("base", "imu", Vector3::Zero(), Quaternion::Identity());
  const TransformSe3 T_base_lidar("base", "lidar", Vector3::Zero(), Quaternion::Identity());
  staticTransformTableInput.insert_or_assign(TransformSe3::buildTransformSymbol(T_base_imu.parentFrameId_, T_base_imu.childFrameId_),
                                             T_base_imu);
  staticTransformTableInput.insert_or_assign(TransformSe3::buildTransformSymbol(T_base_lidar.parentFrameId_, T_base_lidar.childFrameId_),
                                             T_base_lidar);
  static_cast<void>(CoordinateFramesManager::instance().setStaticTransformTable(configuredInputFrames, staticTransformTableInput));

  const auto configuredFrames = CoordinateFramesManager::instance().coordinateFrames();
  EXPECT_EQ(configuredFrames.imuFrameId_, "imu");
  EXPECT_EQ(configuredFrames.lidarFrameId_, "lidar");
  EXPECT_EQ(configuredFrames.baseFrameId_, "base");
  EXPECT_EQ(configuredFrames.gnss1FrameId_, "gnss1");
  EXPECT_EQ(configuredFrames.estimationFrameId_, "estimation");
  EXPECT_EQ(configuredFrames.odometryFrameId_, "odom");
  EXPECT_EQ(configuredFrames.mapFrameId_, "map");
  EXPECT_EQ(configuredFrames.enuFrameId_, "enu");
  EXPECT_EQ(configuredFrames.utmFrameId_, "utm");
}

TEST_F(CoordinateFramesManagerTest, OptionalGnssFramesDefaultToEmpty) {
  const auto configuredFrames = CoordinateFramesManager::instance().coordinateFrames();
  EXPECT_TRUE(configuredFrames.gnss1FrameId_.empty());
  EXPECT_TRUE(configuredFrames.enuFrameId_.empty());
  EXPECT_TRUE(configuredFrames.utmFrameId_.empty());
}

}  // namespace spatial_atlas::slam
