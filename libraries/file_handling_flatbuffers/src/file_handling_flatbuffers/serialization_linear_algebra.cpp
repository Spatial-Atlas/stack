#include "file_handling_flatbuffers/serialization_linear_algebra.hpp"

#include <cstddef>
#include <cstring>
#include <limits>
#include <optional>
#include <sstream>

namespace file_handling_flatbuffers {

template <typename ScalarType>
tl::expected<Eigen::Matrix<ScalarType, Eigen::Dynamic, Eigen::Dynamic>, FileErrorDescriptor> deserializeColumnMajor(
    const int64_t rows, const int64_t cols, const flatbuffers::Vector<ScalarType>* values) {
  if (values == nullptr) {
    return tl::unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kMalformedFileContent,
        .details_ = "Matrix values vector is null.",
    });
  }

  if (rows < 0 || cols < 0) {
    std::ostringstream oss;
    oss << "Matrix dimensions must be non-negative. rows=" << rows << " cols=" << cols;
    return tl::unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kMalformedFileContent,
        .details_ = oss.str(),
    });
  }

  const std::size_t expectedSize{static_cast<std::size_t>(rows * cols)};
  if (expectedSize != values->size()) {
    std::ostringstream oss;
    oss << "Matrix values size mismatch. expected=" << expectedSize << " actual=" << values->size();
    return tl::unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kMalformedFileContent,
        .details_ = oss.str(),
    });
  }

  Eigen::Matrix<ScalarType, Eigen::Dynamic, Eigen::Dynamic> matrix(static_cast<Eigen::Index>(rows), static_cast<Eigen::Index>(cols));
  std::memcpy(matrix.data(), values->Data(), expectedSize * sizeof(ScalarType));
  return matrix;
}

flatbuffers::Offset<file_handling::fbs::Vector3F32> serializeVector3F32(flatbuffers::FlatBufferBuilder& builder, const Vector3F32& vector) {
  return file_handling::fbs::CreateVector3F32(builder, vector.x(), vector.y(), vector.z());
}

flatbuffers::Offset<file_handling::fbs::Vector3F64> serializeVector3F64(flatbuffers::FlatBufferBuilder& builder, const Vector3F64& vector) {
  return file_handling::fbs::CreateVector3F64(builder, vector.x(), vector.y(), vector.z());
}

flatbuffers::Offset<file_handling::fbs::QuaternionF32> serializeQuaternionF32(flatbuffers::FlatBufferBuilder& builder,
                                                                              const QuaternionF32& quaternion) {
  return file_handling::fbs::CreateQuaternionF32(builder, quaternion.w(), quaternion.x(), quaternion.y(), quaternion.z());
}

flatbuffers::Offset<file_handling::fbs::QuaternionF64> serializeQuaternionF64(flatbuffers::FlatBufferBuilder& builder,
                                                                              const QuaternionF64& quaternion) {
  return file_handling::fbs::CreateQuaternionF64(builder, quaternion.w(), quaternion.x(), quaternion.y(), quaternion.z());
}

Vector3F32 deserializeVector3F32(const file_handling::fbs::Vector3F32& serializedVector) {
  return Vector3F32(serializedVector.x(), serializedVector.y(), serializedVector.z());
}

Vector3F64 deserializeVector3F64(const file_handling::fbs::Vector3F64& serializedVector) {
  return Vector3F64(serializedVector.x(), serializedVector.y(), serializedVector.z());
}

QuaternionF32 deserializeQuaternionF32(const file_handling::fbs::QuaternionF32& serializedQuaternion) {
  return QuaternionF32(serializedQuaternion.w(), serializedQuaternion.x(), serializedQuaternion.y(), serializedQuaternion.z());
}

QuaternionF64 deserializeQuaternionF64(const file_handling::fbs::QuaternionF64& serializedQuaternion) {
  return QuaternionF64(serializedQuaternion.w(), serializedQuaternion.x(), serializedQuaternion.y(), serializedQuaternion.z());
}

tl::expected<flatbuffers::Offset<file_handling::fbs::MatrixF32>, FileErrorDescriptor> serializeMatrixF32(
    flatbuffers::FlatBufferBuilder& builder, const MatrixF32& matrix) {
  const std::size_t totalNumberOfElements{static_cast<std::size_t>(matrix.rows() * matrix.cols())};
  const auto valuesOffset = builder.CreateVector(matrix.data(), totalNumberOfElements);
  return file_handling::fbs::CreateMatrixF32(builder, static_cast<int64_t>(matrix.rows()), static_cast<int64_t>(matrix.cols()),
                                             valuesOffset);
}

tl::expected<flatbuffers::Offset<file_handling::fbs::MatrixI64>, FileErrorDescriptor> serializeMatrixI64(
    flatbuffers::FlatBufferBuilder& builder, const MatrixI64& matrix) {
  const std::size_t totalNumberOfElements{static_cast<std::size_t>(matrix.rows() * matrix.cols())};
  const auto valuesOffset = builder.CreateVector(matrix.data(), totalNumberOfElements);
  return file_handling::fbs::CreateMatrixI64(builder, static_cast<int64_t>(matrix.rows()), static_cast<int64_t>(matrix.cols()),
                                             valuesOffset);
}

tl::expected<MatrixF32, FileErrorDescriptor> deserializeMatrixF32(const file_handling::fbs::MatrixF32& serializedMatrix) {
  return deserializeColumnMajor<float>(serializedMatrix.rows(), serializedMatrix.cols(), serializedMatrix.values());
}

tl::expected<MatrixI64, FileErrorDescriptor> deserializeMatrixI64(const file_handling::fbs::MatrixI64& serializedMatrix) {
  return deserializeColumnMajor<int64_t>(serializedMatrix.rows(), serializedMatrix.cols(), serializedMatrix.values());
}

}  // namespace file_handling_flatbuffers
