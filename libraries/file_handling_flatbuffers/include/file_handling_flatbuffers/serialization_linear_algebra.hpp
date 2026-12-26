#pragma once

#include <cstdint>

#include <flatbuffers/flatbuffers.h>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <tl/expected.hpp>

#include <file_handling/FileErrorDescriptor.hpp>

#include <file_handling_flatbuffers/LinearAlgebra_generated.h>
#include <file_handling_flatbuffers/typedefs.hpp>

namespace file_handling_flatbuffers {

using MatrixF32 = Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic>;
using MatrixI64 = Eigen::Matrix<int64_t, Eigen::Dynamic, Eigen::Dynamic>;
using Vector3F32 = Eigen::Matrix<float, 3, 1>;
using Vector3F64 = Eigen::Matrix<double, 3, 1>;
using QuaternionF32 = Eigen::Quaternion<float>;
using QuaternionF64 = Eigen::Quaternion<double>;

flatbuffers::Offset<file_handling::fbs::Vector3F32> serializeVector3F32(flatbuffers::FlatBufferBuilder& builder, const Vector3F32& vector);
flatbuffers::Offset<file_handling::fbs::Vector3F64> serializeVector3F64(flatbuffers::FlatBufferBuilder& builder, const Vector3F64& vector);

flatbuffers::Offset<file_handling::fbs::QuaternionF32> serializeQuaternionF32(flatbuffers::FlatBufferBuilder& builder,
                                                                              const QuaternionF32& quaternion);
flatbuffers::Offset<file_handling::fbs::QuaternionF64> serializeQuaternionF64(flatbuffers::FlatBufferBuilder& builder,
                                                                              const QuaternionF64& quaternion);

Vector3F32 deserializeVector3F32(const file_handling::fbs::Vector3F32& serializedVector);
Vector3F64 deserializeVector3F64(const file_handling::fbs::Vector3F64& serializedVector);

QuaternionF32 deserializeQuaternionF32(const file_handling::fbs::QuaternionF32& serializedQuaternion);
QuaternionF64 deserializeQuaternionF64(const file_handling::fbs::QuaternionF64& serializedQuaternion);

tl::expected<flatbuffers::Offset<file_handling::fbs::MatrixF32>, FileErrorDescriptor> serializeMatrixF32(
    flatbuffers::FlatBufferBuilder& builder, const MatrixF32& matrix);

tl::expected<flatbuffers::Offset<file_handling::fbs::MatrixI64>, FileErrorDescriptor> serializeMatrixI64(
    flatbuffers::FlatBufferBuilder& builder, const MatrixI64& matrix);

tl::expected<MatrixF32, FileErrorDescriptor> deserializeMatrixF32(const file_handling::fbs::MatrixF32& serializedMatrix);

tl::expected<MatrixI64, FileErrorDescriptor> deserializeMatrixI64(const file_handling::fbs::MatrixI64& serializedMatrix);

}  // namespace file_handling_flatbuffers
