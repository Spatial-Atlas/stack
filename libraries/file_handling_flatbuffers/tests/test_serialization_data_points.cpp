#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <random>
#include <string>

#include <flatbuffers/flatbuffers.h>

#include "file_handling_flatbuffers/serialization_point_clouds.hpp"

namespace file_handling_flatbuffers {

DataPoints makeDataPointsWithDescriptorsAndIndexGrid() {
  constexpr Eigen::Index kRowsFeatures{4};
  constexpr Eigen::Index kRowsDescriptors{4};
  constexpr Eigen::Index kNumPoints{12};
  constexpr Eigen::Index kGridRows{3};
  constexpr Eigen::Index kGridCols{4};

  MatrixF32 features(kRowsFeatures, kNumPoints);
  MatrixF32 descriptors(kRowsDescriptors, kNumPoints);
  MatrixI64 indexGrid(kGridRows, kGridCols);

  std::mt19937 generator(2026U);
  std::uniform_real_distribution<float> featureDistribution(-100.0F, 100.0F);
  std::uniform_real_distribution<float> descriptorDistribution(-10.0F, 10.0F);
  for (Eigen::Index col{0}; col < kNumPoints; ++col) {
    for (Eigen::Index row{0}; row < kRowsFeatures; ++row) {
      features(row, col) = featureDistribution(generator);
    }
    for (Eigen::Index row{0}; row < kRowsDescriptors; ++row) {
      descriptors(row, col) = descriptorDistribution(generator);
    }
  }

  int64_t linearIndex{0};
  for (Eigen::Index row{0}; row < kGridRows; ++row) {
    for (Eigen::Index col{0}; col < kGridCols; ++col) {
      indexGrid(row, col) = linearIndex++;
    }
  }

  DataPoints::Labels featureLabels;
  featureLabels.emplace_back("x", 1U);
  featureLabels.emplace_back("y", 1U);
  featureLabels.emplace_back("z", 1U);
  featureLabels.emplace_back("pad", 1U);

  DataPoints::Labels descriptorLabels;
  descriptorLabels.emplace_back("normals", 3U);
  descriptorLabels.emplace_back("time", 1U);

  return DataPoints(std::move(features), std::move(featureLabels), std::move(descriptors), std::move(descriptorLabels),
                    std::move(indexGrid));
}

DataPoints makeDataPointsOnlyFeatures() {
  constexpr Eigen::Index kRowsFeatures{4};
  constexpr Eigen::Index kNumPoints{8};
  MatrixF32 features(kRowsFeatures, kNumPoints);

  std::mt19937 generator(777U);
  std::uniform_real_distribution<float> distribution(-1.0F, 1.0F);
  for (Eigen::Index col{0}; col < kNumPoints; ++col) {
    for (Eigen::Index row{0}; row < kRowsFeatures; ++row) {
      features(row, col) = distribution(generator);
    }
  }

  DataPoints::Labels featureLabels;
  featureLabels.emplace_back("x", 1U);
  featureLabels.emplace_back("y", 1U);
  featureLabels.emplace_back("z", 1U);
  featureLabels.emplace_back("pad", 1U);

  return DataPoints(std::move(features), std::move(featureLabels));
}

TEST(SerializationDataPointsTest, RoundTripWithDescriptorsAndIndexGridPreservesData) {
  const DataPoints original = makeDataPointsWithDescriptorsAndIndexGrid();

  flatbuffers::FlatBufferBuilder builder;
  const auto serialized = serializeDataPoints(builder, original);
  ASSERT_TRUE(serialized.has_value()) << serialized.error().details_;
  builder.Finish(serialized.value());

  const auto* root = flatbuffers::GetRoot<file_handling::fbs::DataPoints>(builder.GetBufferPointer());
  const auto deserialized = deserializeDataPoints(*root);
  ASSERT_TRUE(deserialized.has_value()) << deserialized.error().details_;

  EXPECT_TRUE(deserialized->features.isApprox(original.features));
  EXPECT_EQ(deserialized->featureLabels, original.featureLabels);
  EXPECT_TRUE(deserialized->descriptors.isApprox(original.descriptors));
  EXPECT_EQ(deserialized->descriptorLabels, original.descriptorLabels);
  EXPECT_TRUE(deserialized->indexGrid.isApprox(original.indexGrid));
}

TEST(SerializationDataPointsTest, RoundTripWithOnlyFeaturesPreservesData) {
  const DataPoints original = makeDataPointsOnlyFeatures();

  flatbuffers::FlatBufferBuilder builder;
  const auto serialized = serializeDataPoints(builder, original);
  ASSERT_TRUE(serialized.has_value()) << serialized.error().details_;
  builder.Finish(serialized.value());

  const auto* root = flatbuffers::GetRoot<file_handling::fbs::DataPoints>(builder.GetBufferPointer());
  const auto deserialized = deserializeDataPoints(*root);
  ASSERT_TRUE(deserialized.has_value()) << deserialized.error().details_;

  EXPECT_TRUE(deserialized->features.isApprox(original.features));
  EXPECT_EQ(deserialized->featureLabels, original.featureLabels);
  EXPECT_EQ(deserialized->descriptors.rows(), 0);
  EXPECT_EQ(deserialized->descriptors.cols(), 0);
  EXPECT_TRUE(deserialized->descriptorLabels.empty());
  EXPECT_EQ(deserialized->indexGrid.size(), 0);
}

}  // namespace file_handling_flatbuffers
