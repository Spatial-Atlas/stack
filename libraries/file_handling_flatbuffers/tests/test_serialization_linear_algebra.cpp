#include <gtest/gtest.h>

#include <cstdint>
#include <random>
#include <utility>
#include <vector>

#include <flatbuffers/flatbuffers.h>

#include "file_handling_flatbuffers/serialization_linear_algebra.hpp"

namespace file_handling_flatbuffers {

class SerializationLinearAlgebraTestFixture : public ::testing::Test {
 protected:
  using MatrixSize = std::pair<Eigen::Index, Eigen::Index>;

  const std::vector<MatrixSize> matrixSizes_{
      {0, 0},    // NOLINT
      {1, 1},    // NOLINT
      {1, 17},   // NOLINT
      {17, 1},   // NOLINT
      {3, 7},    // NOLINT
      {16, 16},  // NOLINT
      {64, 32},  // NOLINT
  };

  static MatrixF32 createRandomMatrixF32(const Eigen::Index rows, const Eigen::Index cols, std::mt19937& generator) {
    MatrixF32 matrix(rows, cols);
    std::uniform_real_distribution<float> distribution(-500.0F, 500.0F);
    for (Eigen::Index col{0}; col < cols; ++col) {
      for (Eigen::Index row{0}; row < rows; ++row) {
        matrix(row, col) = distribution(generator);
      }
    }
    return matrix;
  }

  static MatrixI64 createRandomMatrixI64(const Eigen::Index rows, const Eigen::Index cols, std::mt19937& generator) {
    MatrixI64 matrix(rows, cols);
    std::uniform_int_distribution<int64_t> distribution(-50000, 50000);
    for (Eigen::Index col{0}; col < cols; ++col) {
      for (Eigen::Index row{0}; row < rows; ++row) {
        matrix(row, col) = distribution(generator);
      }
    }
    return matrix;
  }
};

TEST_F(SerializationLinearAlgebraTestFixture, MatrixF32RoundTripPreservesShapeAndValues) {
  std::mt19937 generator(1234U);

  for (const auto& [rows, cols] : matrixSizes_) {
    const MatrixF32 original = createRandomMatrixF32(rows, cols, generator);

    flatbuffers::FlatBufferBuilder builder;
    const auto serializedMatrixOffset = serializeMatrixF32(builder, original);
    ASSERT_TRUE(serializedMatrixOffset.has_value()) << serializedMatrixOffset.error().details_;
    builder.Finish(serializedMatrixOffset.value());

    const auto* matrixBuffer = flatbuffers::GetRoot<file_handling::fbs::MatrixF32>(builder.GetBufferPointer());
    const auto deserializedMatrix = deserializeMatrixF32(*matrixBuffer);
    ASSERT_TRUE(deserializedMatrix.has_value()) << deserializedMatrix.error().details_;

    EXPECT_EQ(deserializedMatrix->rows(), original.rows());
    EXPECT_EQ(deserializedMatrix->cols(), original.cols());
    EXPECT_TRUE(deserializedMatrix->isApprox(original));
  }
}

TEST_F(SerializationLinearAlgebraTestFixture, MatrixI64RoundTripPreservesShapeAndValues) {
  std::mt19937 generator(5678U);

  for (const auto& [rows, cols] : matrixSizes_) {
    const MatrixI64 original = createRandomMatrixI64(rows, cols, generator);

    flatbuffers::FlatBufferBuilder builder;
    const auto serializedMatrixOffset = serializeMatrixI64(builder, original);
    ASSERT_TRUE(serializedMatrixOffset.has_value()) << serializedMatrixOffset.error().details_;
    builder.Finish(serializedMatrixOffset.value());

    const auto* matrixBuffer = flatbuffers::GetRoot<file_handling::fbs::MatrixI64>(builder.GetBufferPointer());
    const auto deserializedMatrix = deserializeMatrixI64(*matrixBuffer);
    ASSERT_TRUE(deserializedMatrix.has_value()) << deserializedMatrix.error().details_;

    EXPECT_EQ(deserializedMatrix->rows(), original.rows());
    EXPECT_EQ(deserializedMatrix->cols(), original.cols());
    EXPECT_TRUE(deserializedMatrix->isApprox(original));
  }
}

TEST_F(SerializationLinearAlgebraTestFixture, Vector3F32RoundTripPreservesValues) {
  const Vector3F32 originalVector(1.25F, -2.5F, 3.75F);

  flatbuffers::FlatBufferBuilder builder;
  const auto serializedVectorOffset = serializeVector3F32(builder, originalVector);
  builder.Finish(serializedVectorOffset);

  const auto* vectorBuffer = flatbuffers::GetRoot<file_handling::fbs::Vector3F32>(builder.GetBufferPointer());
  const auto deserializedVector = deserializeVector3F32(*vectorBuffer);

  EXPECT_TRUE(deserializedVector.isApprox(originalVector));
}

TEST_F(SerializationLinearAlgebraTestFixture, QuaternionF32RoundTripPreservesValues) {
  const QuaternionF32 originalQuaternion(0.9238795F, 0.3826834F, -0.013F, 0.002F);

  flatbuffers::FlatBufferBuilder builder;
  const auto serializedQuaternionOffset = serializeQuaternionF32(builder, originalQuaternion);
  builder.Finish(serializedQuaternionOffset);

  const auto* quaternionBuffer = flatbuffers::GetRoot<file_handling::fbs::QuaternionF32>(builder.GetBufferPointer());
  const auto deserializedQuaternion = deserializeQuaternionF32(*quaternionBuffer);

  EXPECT_TRUE(deserializedQuaternion.coeffs().isApprox(originalQuaternion.coeffs()));
}

TEST_F(SerializationLinearAlgebraTestFixture, QuaternionF64RoundTripPreservesValues) {
  const QuaternionF64 originalQuaternion(0.9238795325, -0.0123456789, 0.1000000001, -0.3512345678);

  flatbuffers::FlatBufferBuilder builder;
  const auto serializedQuaternionOffset = serializeQuaternionF64(builder, originalQuaternion);
  builder.Finish(serializedQuaternionOffset);

  const auto* quaternionBuffer = flatbuffers::GetRoot<file_handling::fbs::QuaternionF64>(builder.GetBufferPointer());
  const auto deserializedQuaternion = deserializeQuaternionF64(*quaternionBuffer);

  EXPECT_TRUE(deserializedQuaternion.coeffs().isApprox(originalQuaternion.coeffs()));
}

}  // namespace file_handling_flatbuffers
