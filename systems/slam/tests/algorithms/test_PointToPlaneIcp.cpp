#include <gtest/gtest.h>

#include "slam/algorithms/PointToPlaneIcp.hpp"
#include "slam/data_structures/typedefs.hpp"
#include "slam/data_structures/voxel_hashing/VoxelHashMapCpu.hpp"

namespace spatial_atlas::slam::algorithms {

Pm::DataPoints makeXyzOnlyPointCloud(const Pm::DataPoints& pointCloud) {
  Pm::Matrix features{pointCloud.features};

  Pm::DataPoints::Labels featureLabels;
  featureLabels.emplace_back(std::string(Pm::DataPoints::FieldLabels::kXcoordinate), 1);
  featureLabels.emplace_back(std::string(Pm::DataPoints::FieldLabels::kYcoordinate), 1);
  featureLabels.emplace_back(std::string(Pm::DataPoints::FieldLabels::kZcoordinate), 1);
  featureLabels.emplace_back(std::string(Pm::DataPoints::FieldLabels::kHomogeneousCoordinate), 1);

  return Pm::DataPoints{std::move(features), std::move(featureLabels)};
}

TEST(PointToPlaneIcpTest, RegisterPoints_EmptyReading) {
  Pm::DataPoints reading;
  voxel_hashing::VoxelHashMapCpu reference(voxel_hashing::VoxelHashMapCpu::Parameters{});
  TransformSe3 initialGuess_T_ref_read("map", "robot");

  PointToPlaneIcp icp;
  EXPECT_THROW(icp.registerPoints(reading, reference, initialGuess_T_ref_read), std::runtime_error);
}

TEST(PointToPlaneIcpTest, RegisterPoints_BasicAlignment) {
  const float kTransformTolerance{1e-3F};

  const Pm::DataPoints boxPointCloud{Pm::PointCloudGenerator::generateUniformlySampledBox()};

  // Fill reading.
  Pm::DataPoints reading{boxPointCloud};

  // Init reference.
  voxel_hashing::VoxelHashMapCpu reference(voxel_hashing::VoxelHashMapCpu::Parameters{});

  // Fill reference.
  TransformSe3 initialGuess_T_ref_read("map", "robot");
  Pm::DataPoints::View featuresView(reading.features.block(0, 0, reading.features.rows(), reading.features.cols()));
  Pm::DataPoints::View normalsView(reading.getDescriptorViewByName("normals"));
  for (Eigen::Index i = 0; i < reading.getNbPoints(); ++i) {
    Voxel point{{featuresView(0, i), featuresView(1, i), featuresView(2, i)}, {normalsView(0, i), normalsView(1, i), normalsView(2, i)}};
    reference.insert(std::move(point));
  }

  // Register reading against reference.
  PointToPlaneIcp icp;
  auto result = icp.registerPoints(reading, reference, initialGuess_T_ref_read);

  // Assertions.
  ASSERT_NE(result, std::nullopt);
  // NOLINTBEGIN(bugprone-unchecked-optional-access)
  ASSERT_TRUE(result->success_);
  EXPECT_TRUE(result->T_ref_read_.isApproximatelyEqual(initialGuess_T_ref_read, kTransformTolerance))
      << "Expected the estimated transformation to be approximately equal to the initial guess."  // NOLINT
      << "\nEstimated transformation:\n"                                                          // NOLINT
      << result->T_ref_read_ << "\nInitial guess:\n"                                              // NOLINT
      << initialGuess_T_ref_read;                                                                 // NOLINT
  // NOLINTEND(bugprone-unchecked-optional-access)
}

TEST(PointToPlaneIcpTest, RegisterPointsAcceptsReadingWithoutNormals) {
  const Pm::DataPoints boxPointCloud{Pm::PointCloudGenerator::generateUniformlySampledBox()};
  Pm::DataPoints reading{makeXyzOnlyPointCloud(boxPointCloud)};

  voxel_hashing::VoxelHashMapCpu reference(voxel_hashing::VoxelHashMapCpu::Parameters{});
  TransformSe3 initialGuess_T_ref_read("map", "robot");
  Pm::DataPoints::ConstView featuresView(boxPointCloud.features.block(0, 0, boxPointCloud.features.rows(), boxPointCloud.features.cols()));
  Pm::DataPoints::ConstView normalsView(boxPointCloud.getDescriptorViewByName("normals"));
  for (Eigen::Index i = 0; i < boxPointCloud.getNbPoints(); ++i) {
    Voxel point{{featuresView(0, i), featuresView(1, i), featuresView(2, i)}, {normalsView(0, i), normalsView(1, i), normalsView(2, i)}};
    reference.insert(std::move(point));
  }

  PointToPlaneIcp icp;
  const auto result = icp.registerPoints(reading, reference, initialGuess_T_ref_read);

  ASSERT_NE(result, std::nullopt);
  EXPECT_TRUE(result->success_);
}

}  // namespace spatial_atlas::slam::algorithms
