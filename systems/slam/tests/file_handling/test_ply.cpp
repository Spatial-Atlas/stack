#include <gtest/gtest.h>

#include <filesystem>
#include <string>
#include <vector>

#include "slam/data_structures/Vector.hpp"
#include "slam/data_structures/octree/Octree.hpp"
#include "slam/data_structures/typedefs.hpp"
#include "slam/file_handling/ply.hpp"

namespace spatial_atlas::slam::file_handling {

// TODO support voxel hash map instead of octree

std::filesystem::path makeTemporaryPlyPath(const std::string& stem) {
  return std::filesystem::temp_directory_path() / (stem + ".ply");
}

octree::Octree createOctreeFromPointCloud(const Pm::DataPoints& pointCloud, const octree::Octree::Parameters& parameters) {
  octree::Octree octree(parameters);

  const Pm::DataPoints::ConstView featuresView(pointCloud.features.block(0, 0, pointCloud.features.rows(), pointCloud.features.cols()));
  const Pm::DataPoints::ConstView normalsView(pointCloud.getDescriptorViewByName("normals"));
  for (Eigen::Index i = 0; i < pointCloud.getNbPoints(); ++i) {
    const Vector position{featuresView(0, i), featuresView(1, i), featuresView(2, i)};
    const Vector normal{normalsView(0, i), normalsView(1, i), normalsView(2, i)};
    octree.insert(Voxel{position, normal});
  }

  return octree;
}

void expectEqualOctreesInCollectionOrder(const octree::Octree& expected, const octree::Octree& actual, const bool compareNormals = true) {
  const std::vector<Voxel*> expectedPoints{expected.collectLeafPoints()};
  const std::vector<Voxel*> actualPoints{actual.collectLeafPoints()};

  ASSERT_EQ(actualPoints.size(), expectedPoints.size());
  for (size_t i = 0; i < expectedPoints.size(); ++i) {
    EXPECT_TRUE(actualPoints.at(i)->position_ == expectedPoints.at(i)->position_);
    if (compareNormals) {
      EXPECT_TRUE(actualPoints.at(i)->normal_ == expectedPoints.at(i)->normal_);
    }
  }
}

TEST(PlyTest, SaveAndLoadPointMatcherGeneratedBoxPreservesPointCount) {
  constexpr Pm::DataPoints::Index kNumberOfGeneratedPoints{256};
  const octree::Octree::Parameters octreeParameters{AxisAlignedBoundingBox{20.0F}, 0.05F};
  const Pm::DataPoints generatedPointCloud{
      Pm::PointCloudGenerator::generateUniformlySampledBox(4.0F, 3.0F, 2.0F, kNumberOfGeneratedPoints)};
  const octree::Octree sourceOctree{createOctreeFromPointCloud(generatedPointCloud, octreeParameters)};
  const size_t expectedPointCount{sourceOctree.collectLeafPoints().size()};

  const std::filesystem::path outputPath{makeTemporaryPlyPath("octree_export_roundtrip")};
  const auto saveOutcome{saveOctreeToPly(sourceOctree, outputPath.string())};
  ASSERT_TRUE(saveOutcome.has_value());
  ASSERT_TRUE(std::filesystem::exists(outputPath));
  EXPECT_GT(std::filesystem::file_size(outputPath), 0U);

  const auto loadOutcome{loadDataPointsFromPly<FloatingPointType>(outputPath.string())};
  ASSERT_TRUE(loadOutcome.has_value());
  const octree::Octree loadedOctree{createOctreeFromPointCloud(loadOutcome.value(), octreeParameters)};
  EXPECT_EQ(loadedOctree.numPoints_, expectedPointCount);
  expectEqualOctreesInCollectionOrder(sourceOctree, loadedOctree, false);
}

TEST(PlyTest, LoadFromSavedPointMatcherCloudRejectsPointsOutsideTargetAabb) {
  constexpr Pm::DataPoints::Index kNumberOfGeneratedPoints{128};
  const octree::Octree::Parameters sourceOctreeParameters{AxisAlignedBoundingBox{40.0F}, 0.05F};
  const octree::Octree::Parameters targetOctreeParameters{AxisAlignedBoundingBox{2.0F}, 0.05F};
  const Pm::StaticCoordVector translation{Pm::StaticCoordVector(10.0F, 0.0F, 0.0F)};
  const Pm::Quaternion rotation{Pm::Quaternion::Identity()};
  const Pm::DataPoints generatedPointCloud{
      Pm::PointCloudGenerator::generateUniformlySampledBox(2.0F, 2.0F, 2.0F, kNumberOfGeneratedPoints, translation, rotation)};
  const octree::Octree sourceOctree{createOctreeFromPointCloud(generatedPointCloud, sourceOctreeParameters)};
  constexpr size_t kExpectedTargetPointCount{0U};
  ASSERT_GT(sourceOctree.numPoints_, kExpectedTargetPointCount);

  const std::filesystem::path outputPath{makeTemporaryPlyPath("octree_export_out_of_bounds")};
  const auto saveOutcome{saveOctreeToPly(sourceOctree, outputPath.string())};
  ASSERT_TRUE(saveOutcome.has_value());

  const auto loadOutcome{loadDataPointsFromPly<FloatingPointType>(outputPath.string())};
  ASSERT_TRUE(loadOutcome.has_value());
  const octree::Octree loadedOctree{createOctreeFromPointCloud(loadOutcome.value(), targetOctreeParameters)};
  EXPECT_EQ(loadedOctree.numPoints_, kExpectedTargetPointCount);
}

}  // namespace spatial_atlas::slam::file_handling
