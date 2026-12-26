#include <gtest/gtest.h>

#include <chrono>
#include <cmath>

#include "slam/data_structures/Map.hpp"

namespace spatial_atlas::slam {

// TODO use primitives from PointCloudGenerator instead of custom helpers
PointCloudStamped makePointCloudWithSinglePoint(const TimePoint& stamp, const std::string& frameId, const Vector3& pointPosition,
                                                const Vector3& pointNormal) {
  DataPoints points = DataPoints::createEmptyXyzNormals(1);
  DataPoints::View featuresView(points.features.block(0, 0, points.features.rows(), points.features.cols()));
  DataPoints::View normalsView(points.getDescriptorViewByName("normals"));
  featuresView(0, 0) = pointPosition.x();
  featuresView(1, 0) = pointPosition.y();
  featuresView(2, 0) = pointPosition.z();
  normalsView(0, 0) = pointNormal.x();
  normalsView(1, 0) = pointNormal.y();
  normalsView(2, 0) = pointNormal.z();
  return PointCloudStamped(stamp, frameId, std::move(points));
}

PointCloudStamped makePlanarPointCloudWithZeroNormals(const TimePoint& stamp, const std::string& frameId,
                                                      const FloatingPointType z = 0.0F) {
  const DataPoints::Index numPoints{4};
  DataPoints points = DataPoints::createEmptyXyzNormals(numPoints);
  DataPoints::View featuresView(points.features.block(0, 0, points.features.rows(), points.features.cols()));
  DataPoints::View normalsView(points.getDescriptorViewByName("normals"));

  featuresView(0, 0) = 0.0F;
  featuresView(1, 0) = 0.0F;
  featuresView(2, 0) = z;
  featuresView(0, 1) = 0.2F;
  featuresView(1, 1) = 0.0F;
  featuresView(2, 1) = z;
  featuresView(0, 2) = 0.0F;
  featuresView(1, 2) = 0.2F;
  featuresView(2, 2) = z;
  featuresView(0, 3) = 0.2F;
  featuresView(1, 3) = 0.2F;
  featuresView(2, 3) = z;
  normalsView.setZero();

  return PointCloudStamped(stamp, frameId, std::move(points));
}

PointCloudStamped makePointCloudWithoutNormals(const TimePoint& stamp, const std::string& frameId, const Vector3& pointPosition) {
  Pm::Matrix features = Pm::Matrix::Ones(Pm::kHomogeneousPointDimension, 1);
  features(0, 0) = pointPosition.x();
  features(1, 0) = pointPosition.y();
  features(2, 0) = pointPosition.z();

  Pm::DataPoints::Labels featureLabels;
  featureLabels.emplace_back(std::string(Pm::DataPoints::FieldLabels::kXcoordinate), 1);
  featureLabels.emplace_back(std::string(Pm::DataPoints::FieldLabels::kYcoordinate), 1);
  featureLabels.emplace_back(std::string(Pm::DataPoints::FieldLabels::kZcoordinate), 1);
  featureLabels.emplace_back(std::string(Pm::DataPoints::FieldLabels::kHomogeneousCoordinate), 1);

  return PointCloudStamped(stamp, frameId, DataPoints{std::move(features), std::move(featureLabels)});
}

TEST(MapTest, AddPointsIntegratesPointCloudAndUpdatesMapSize) {
  const TimePoint stamp(std::chrono::nanoseconds(42));
  const std::string mapFrameId{"map"};
  const std::string robotFrameId{"robot"};
  const Vector3 pointPositionInRobotFrame(1.0F, 2.0F, 3.0F);
  const Vector3 pointNormalInRobotFrame(0.0F, 0.0F, 1.0F);
  const Vector3 expectedPointNormalInMap(0.0F, 0.0F, 0.0F);
  const Vector3 robotTranslationInMap(10.0F, 20.0F, 30.0F);
  const Vector3 expectedPointPositionInMap = pointPositionInRobotFrame + robotTranslationInMap;
  const size_t expectedNumPoints{1U};
  const DataPoints::Index expectedRenderedNumPoints{1};

  const PointCloudStamped pointCloudInRobotFrame =
      makePointCloudWithSinglePoint(stamp, robotFrameId, pointPositionInRobotFrame, pointNormalInRobotFrame);
  const TrajPoint T_map_robot(stamp, mapFrameId, robotFrameId, robotTranslationInMap, Quaternion::Identity());

  Map map;
  ASSERT_TRUE(map.addPoints(T_map_robot, pointCloudInRobotFrame));
  EXPECT_EQ(map.numPoints(), expectedNumPoints);

  const PointCloudStamped renderedMapPointCloud = map.renderAllPoints();
  EXPECT_EQ(renderedMapPointCloud.frameId_, mapFrameId);
  ASSERT_EQ(renderedMapPointCloud.points_.getNbPoints(), expectedRenderedNumPoints);

  DataPoints renderedPoints = renderedMapPointCloud.points_;
  DataPoints::View featuresView(renderedPoints.features.block(0, 0, renderedPoints.features.rows(), renderedPoints.features.cols()));
  DataPoints::View normalsView(renderedPoints.getDescriptorViewByName("normals"));
  EXPECT_FLOAT_EQ(featuresView(0, 0), expectedPointPositionInMap.x());
  EXPECT_FLOAT_EQ(featuresView(1, 0), expectedPointPositionInMap.y());
  EXPECT_FLOAT_EQ(featuresView(2, 0), expectedPointPositionInMap.z());
  EXPECT_FLOAT_EQ(normalsView(0, 0), expectedPointNormalInMap.x());
  EXPECT_FLOAT_EQ(normalsView(1, 0), expectedPointNormalInMap.y());
  EXPECT_FLOAT_EQ(normalsView(2, 0), expectedPointNormalInMap.z());
}

TEST(MapTest, AddPointsAcceptsPointCloudWithoutNormals) {
  const TimePoint stamp(std::chrono::nanoseconds(42));
  const std::string mapFrameId{"map"};
  const std::string robotFrameId{"robot"};
  const Vector3 pointPositionInRobotFrame(1.0F, 2.0F, 3.0F);
  const Vector3 robotTranslationInMap(10.0F, 20.0F, 30.0F);
  const size_t expectedNumPoints{1U};

  const PointCloudStamped pointCloudInRobotFrame = makePointCloudWithoutNormals(stamp, robotFrameId, pointPositionInRobotFrame);
  const TrajPoint T_map_robot(stamp, mapFrameId, robotFrameId, robotTranslationInMap, Quaternion::Identity());

  Map map;
  EXPECT_TRUE(map.addPoints(T_map_robot, pointCloudInRobotFrame));
  EXPECT_EQ(map.numPoints(), expectedNumPoints);
}

TEST(MapTest, AddPointsEstimatesNormalsForInsertedPlanarPoints) {
  const TimePoint stamp(std::chrono::nanoseconds(42));
  const std::string mapFrameId{"map"};
  const std::string robotFrameId{"robot"};
  const TrajPoint T_map_robot(stamp, mapFrameId, robotFrameId, Vector3::Zero(), Quaternion::Identity());
  const voxel_hashing::VoxelHashMapCpu::Parameters mapParameters{0.1F};
  voxel_hashing::SurfaceNormalEstimator::Parameters normalEstimatorParameters;
  normalEstimatorParameters.minNumberOfPoints_ = 4U;
  normalEstimatorParameters.maxRadiusMeters_ = 1.0F;

  Map map;
  ASSERT_TRUE(map.configure(mapParameters, normalEstimatorParameters));

  const PointCloudStamped pointCloudInRobotFrame = makePlanarPointCloudWithZeroNormals(stamp, robotFrameId);
  ASSERT_TRUE(map.addPoints(T_map_robot, pointCloudInRobotFrame));

  const PointCloudStamped renderedMapPointCloud = map.renderAllPoints();
  DataPoints renderedPoints = renderedMapPointCloud.points_;
  DataPoints::View normalsView(renderedPoints.getDescriptorViewByName("normals"));
  for (DataPoints::Index pointIndex{0}; pointIndex < renderedPoints.getNbPoints(); ++pointIndex) {
    EXPECT_NEAR(std::abs(normalsView(0, pointIndex)), 0.0F, 1.0e-4F);
    EXPECT_NEAR(std::abs(normalsView(1, pointIndex)), 0.0F, 1.0e-4F);
    EXPECT_NEAR(std::abs(normalsView(2, pointIndex)), 1.0F, 1.0e-4F);
  }
}

TEST(MapTest, AddPointsOrientsEstimatedNormalsTowardSensorOrigin) {
  const TimePoint stamp(std::chrono::nanoseconds(42));
  const std::string mapFrameId{"map"};
  const std::string robotFrameId{"robot"};
  const FloatingPointType planeZ{1.0F};
  const TrajPoint T_map_robot(stamp, mapFrameId, robotFrameId, Vector3::Zero(), Quaternion::Identity());
  const voxel_hashing::VoxelHashMapCpu::Parameters mapParameters{0.1F};
  voxel_hashing::SurfaceNormalEstimator::Parameters normalEstimatorParameters;
  normalEstimatorParameters.minNumberOfPoints_ = 4U;
  normalEstimatorParameters.maxRadiusMeters_ = 1.5F;

  Map map;
  ASSERT_TRUE(map.configure(mapParameters, normalEstimatorParameters));

  const PointCloudStamped pointCloudInRobotFrame = makePlanarPointCloudWithZeroNormals(stamp, robotFrameId, planeZ);
  ASSERT_TRUE(map.addPoints(T_map_robot, pointCloudInRobotFrame));

  const PointCloudStamped renderedMapPointCloud = map.renderAllPoints();
  DataPoints renderedPoints = renderedMapPointCloud.points_;
  DataPoints::View normalsView(renderedPoints.getDescriptorViewByName("normals"));
  for (DataPoints::Index pointIndex{0}; pointIndex < renderedPoints.getNbPoints(); ++pointIndex) {
    EXPECT_NEAR(normalsView(0, pointIndex), 0.0F, 1.0e-4F);
    EXPECT_NEAR(normalsView(1, pointIndex), 0.0F, 1.0e-4F);
    EXPECT_NEAR(normalsView(2, pointIndex), -1.0F, 1.0e-4F);
  }
}

TEST(MapTest, ClearRemovesAllPoints) {
  const TimePoint stamp(std::chrono::nanoseconds(42));
  const std::string mapFrameId{"map"};
  const std::string robotFrameId{"robot"};
  const Vector3 pointPositionInRobotFrame(1.0F, 2.0F, 3.0F);
  const Vector3 pointNormalInRobotFrame(0.0F, 0.0F, 1.0F);
  const Vector3 robotTranslationInMap(10.0F, 20.0F, 30.0F);
  const Vector3 expectedPointPositionInMap = pointPositionInRobotFrame + robotTranslationInMap;
  const PointCloudStamped pointCloudInRobotFrame =
      makePointCloudWithSinglePoint(stamp, robotFrameId, pointPositionInRobotFrame, pointNormalInRobotFrame);
  const TrajPoint T_map_robot(stamp, mapFrameId, robotFrameId, robotTranslationInMap, Quaternion::Identity());

  // Add points to map
  Map map;
  ASSERT_TRUE(map.addPoints(T_map_robot, pointCloudInRobotFrame));
  EXPECT_EQ(map.numPoints(), 1U);

  // Clear and verify map is empty
  map.clear();
  EXPECT_EQ(map.numPoints(), 0U);
}

TEST(MapTest, AddPointsReturnsFalseWhenPointCloudFrameDoesNotMatchTrajectoryChildFrame) {
  const TimePoint stamp(std::chrono::nanoseconds(42));
  const std::string mapFrameId{"map"};
  const std::string robotFrameId{"robot"};
  const std::string lidarFrameId{"lidar"};
  const Vector3 pointPosition(1.0F, 2.0F, 3.0F);
  const Vector3 pointNormal(0.0F, 0.0F, 1.0F);
  const size_t expectedNumPoints{0U};
  const DataPoints::Index expectedRenderedNumPoints{0};

  const PointCloudStamped pointCloudInLidarFrame = makePointCloudWithSinglePoint(stamp, lidarFrameId, pointPosition, pointNormal);
  const TrajPoint T_map_robot(stamp, mapFrameId, robotFrameId, Vector3::Zero(), Quaternion::Identity());

  Map map;
  EXPECT_FALSE(map.addPoints(T_map_robot, pointCloudInLidarFrame));
  EXPECT_EQ(map.numPoints(), expectedNumPoints);

  const PointCloudStamped renderedMapPointCloud = map.renderAllPoints();
  EXPECT_EQ(renderedMapPointCloud.frameId_, mapFrameId);
  EXPECT_EQ(renderedMapPointCloud.points_.getNbPoints(), expectedRenderedNumPoints);
}

TEST(MapTest, RenderAllPointsOnEmptyMapReturnsMapFrameAndNoPoints) {
  const std::string mapFrameId{"map"};
  const DataPoints::Index expectedRenderedNumPoints{0};

  Map map;
  const PointCloudStamped renderedMapPointCloud = map.renderAllPoints();

  EXPECT_EQ(renderedMapPointCloud.frameId_, mapFrameId);
  EXPECT_EQ(renderedMapPointCloud.points_.getNbPoints(), expectedRenderedNumPoints);
}

}  // namespace spatial_atlas::slam
