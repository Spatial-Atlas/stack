#include "file_handling_flatbuffers/serialization_point_clouds.hpp"

#include <cstdint>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace file_handling_flatbuffers {

tl::expected<flatbuffers::Offset<flatbuffers::Vector<flatbuffers::Offset<file_handling::fbs::Label>>>, FileErrorDescriptor> serializeLabels(
    flatbuffers::FlatBufferBuilder& builder, const DataPoints::Labels& labels) {
  std::vector<flatbuffers::Offset<file_handling::fbs::Label>> serializedLabels;
  serializedLabels.reserve(labels.size());

  for (const auto& label : labels) {
    const auto serializedLabel = file_handling::fbs::CreateLabelDirect(builder, label.text.c_str(), static_cast<uint32_t>(label.span));
    serializedLabels.emplace_back(serializedLabel);
  }

  return builder.CreateVector(serializedLabels);
}

tl::expected<DataPoints::Labels, FileErrorDescriptor> deserializeLabels(
    const flatbuffers::Vector<flatbuffers::Offset<file_handling::fbs::Label>>* serializedLabels) {
  if (serializedLabels == nullptr) {
    return tl::unexpected(FileErrorDescriptor{
        .code_ = FileErrorDescriptor::Code::kMalformedFileContent,
        .details_ = "Labels vector is null.",
    });
  }

  DataPoints::Labels labels;
  labels.reserve(serializedLabels->size());
  for (const auto* serializedLabel : *serializedLabels) {
    labels.emplace_back(serializedLabel->text()->str(), serializedLabel->span());
  }

  return labels;
}

tl::expected<flatbuffers::Offset<file_handling::fbs::DataPoints>, FileErrorDescriptor> serializeDataPoints(
    flatbuffers::FlatBufferBuilder& builder, const DataPoints& dataPoints) {
  const auto serializedFeatures = serializeMatrixF32(builder, dataPoints.features);
  if (!serializedFeatures.has_value()) {
    return tl::unexpected(serializedFeatures.error());
  }

  const auto serializedFeatureLabels = serializeLabels(builder, dataPoints.featureLabels);
  if (!serializedFeatureLabels.has_value()) {
    return tl::unexpected(serializedFeatureLabels.error());
  }

  const auto serializedDescriptors = serializeMatrixF32(builder, dataPoints.descriptors);
  if (!serializedDescriptors.has_value()) {
    return tl::unexpected(serializedDescriptors.error());
  }

  const auto serializedDescriptorLabels = serializeLabels(builder, dataPoints.descriptorLabels);
  if (!serializedDescriptorLabels.has_value()) {
    return tl::unexpected(serializedDescriptorLabels.error());
  }

  const MatrixI64 indexGridMatrix = dataPoints.indexGrid.template cast<int64_t>();
  const auto serializedIndexGrid = serializeMatrixI64(builder, indexGridMatrix);
  if (!serializedIndexGrid.has_value()) {
    return tl::unexpected(serializedIndexGrid.error());
  }

  return file_handling::fbs::CreateDataPoints(builder, serializedFeatures.value(), serializedFeatureLabels.value(),
                                              serializedDescriptors.value(), serializedDescriptorLabels.value(),
                                              serializedIndexGrid.value());
}

tl::expected<DataPoints, FileErrorDescriptor> deserializeDataPoints(const file_handling::fbs::DataPoints& serializedDataPoints) {
  const auto features = deserializeMatrixF32(*serializedDataPoints.features());
  if (!features.has_value()) {
    return tl::unexpected(features.error());
  }

  const auto featureLabels = deserializeLabels(serializedDataPoints.feature_labels());
  if (!featureLabels.has_value()) {
    return tl::unexpected(featureLabels.error());
  }

  const auto deserializedDescriptors = deserializeMatrixF32(*serializedDataPoints.descriptors());
  if (!deserializedDescriptors.has_value()) {
    return tl::unexpected(deserializedDescriptors.error());
  }
  MatrixF32 descriptors{std::move(deserializedDescriptors.value())};

  const auto deserializedDescriptorLabels = deserializeLabels(serializedDataPoints.descriptor_labels());
  if (!deserializedDescriptorLabels.has_value()) {
    return tl::unexpected(deserializedDescriptorLabels.error());
  }
  DataPoints::Labels descriptorLabels{std::move(deserializedDescriptorLabels.value())};

  const auto deserializedIndexGrid = deserializeMatrixI64(*serializedDataPoints.index_grid());
  if (!deserializedIndexGrid.has_value()) {
    return tl::unexpected(deserializedIndexGrid.error());
  }
  IndexMatrix indexGrid{std::move(deserializedIndexGrid.value())};

  return DataPoints(features.value(), featureLabels.value(), std::move(descriptors), std::move(descriptorLabels), std::move(indexGrid));
}

}  // namespace file_handling_flatbuffers
