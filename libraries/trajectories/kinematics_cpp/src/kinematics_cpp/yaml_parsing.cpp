#include "kinematics_cpp/yaml_parsing.hpp"

#include <stdexcept>

namespace spatial_atlas::kinematics {

template <typename FloatingPointType>
typename TransformSe3T<FloatingPointType>::TranslationVector loadTranslationFromYaml(const YAML::Node& translationNode,
                                                                                     const std::string& transformId) {
  if (!translationNode || !translationNode.IsSequence() || translationNode.size() != 3U) {
    throw std::invalid_argument("Transform '" + transformId + "' has invalid 'translation' format. Expected 3 elements.");
  }

  return typename TransformSe3T<FloatingPointType>::TranslationVector{
      translationNode[0].as<FloatingPointType>(),
      translationNode[1].as<FloatingPointType>(),
      translationNode[2].as<FloatingPointType>(),
  };
}

template <typename FloatingPointType>
typename TransformSe3T<FloatingPointType>::RotationMatrix loadRotationMatrixFromYaml(const YAML::Node& rotationNode,
                                                                                     const std::string& transformId) {
  static constexpr size_t kExpectedRowColSize{3U};
  static constexpr size_t kExpectedFlatSize{kExpectedRowColSize * kExpectedRowColSize};

  if (!rotationNode || !rotationNode.IsSequence()) {
    throw std::invalid_argument("Transform '" + transformId + "' has invalid 'rotation' format. Expected a 3x3 matrix or 9 values.");
  }

  typename TransformSe3T<FloatingPointType>::RotationMatrix rotation{TransformSe3T<FloatingPointType>::RotationMatrix::Identity()};

  if (rotationNode.size() == kExpectedRowColSize && rotationNode[0].IsSequence()) {
    for (Eigen::Index row{0}; row < static_cast<Eigen::Index>(kExpectedRowColSize); ++row) {
      const YAML::Node rowNode{rotationNode[row]};
      if (!rowNode.IsSequence() || rowNode.size() != kExpectedRowColSize) {
        throw std::invalid_argument("Transform '" + transformId + "' has invalid 'rotation' row. Expected 3 elements per row.");
      }
      for (Eigen::Index col{0}; col < static_cast<Eigen::Index>(kExpectedRowColSize); ++col) {
        rotation(row, col) = rowNode[col].as<FloatingPointType>();
      }
    }
    return rotation;
  }

  if (rotationNode.size() == kExpectedFlatSize) {
    for (Eigen::Index index{0}; index < static_cast<Eigen::Index>(kExpectedFlatSize); ++index) {
      const Eigen::Index row{index / static_cast<Eigen::Index>(kExpectedRowColSize)};
      const Eigen::Index col{index % static_cast<Eigen::Index>(kExpectedRowColSize)};
      rotation(row, col) = rotationNode[index].as<FloatingPointType>();
    }
    return rotation;
  }

  throw std::invalid_argument("Transform '" + transformId + "' has invalid 'rotation' format. Expected a 3x3 matrix or 9 values.");
}

template <typename FloatingPointType>
TransformSe3T<FloatingPointType> loadTransformSe3FromYaml(const YAML::Node& transformNode, const std::string& parentFrameId,
                                                          const std::string& childFrameId, const std::string& transformId) {
  // Load rotation and translation from YAML.
  const auto rotation = loadRotationMatrixFromYaml<FloatingPointType>(transformNode["rotation"], transformId);
  const auto translation = loadTranslationFromYaml<FloatingPointType>(transformNode["translation"], transformId);

  // Convert rotation matrix to quaternion and normalize.
  typename TransformSe3T<FloatingPointType>::RotationQuaternion quaternion{rotation};
  quaternion.normalize();

  return TransformSe3T<FloatingPointType>(parentFrameId, childFrameId, translation, quaternion);
}

// Template specializations
template TransformSe3T<float>::TranslationVector loadTranslationFromYaml<float>(const YAML::Node&, const std::string&);
template TransformSe3T<double>::TranslationVector loadTranslationFromYaml<double>(const YAML::Node&, const std::string&);

template TransformSe3T<float>::RotationMatrix loadRotationMatrixFromYaml<float>(const YAML::Node&, const std::string&);
template TransformSe3T<double>::RotationMatrix loadRotationMatrixFromYaml<double>(const YAML::Node&, const std::string&);

template TransformSe3T<float> loadTransformSe3FromYaml<float>(const YAML::Node&, const std::string&, const std::string&,
                                                              const std::string&);
template TransformSe3T<double> loadTransformSe3FromYaml<double>(const YAML::Node&, const std::string&, const std::string&,
                                                                const std::string&);

}  // namespace spatial_atlas::kinematics
