#pragma once

#include <string>

#include <yaml-cpp/yaml.h>
#include <Eigen/Core>

#include "kinematics_cpp/TransformSe3.hpp"

namespace spatial_atlas::kinematics {

template <typename FloatingPointType>
typename TransformSe3T<FloatingPointType>::TranslationVector loadTranslationFromYaml(const YAML::Node& translationNode,
                                                                                     const std::string& transformId);

template <typename FloatingPointType>
typename TransformSe3T<FloatingPointType>::RotationMatrix loadRotationMatrixFromYaml(const YAML::Node& rotationNode,
                                                                                     const std::string& transformId);

template <typename FloatingPointType>
TransformSe3T<FloatingPointType> loadTransformSe3FromYaml(const YAML::Node& transformNode, const std::string& parentFrameId,
                                                          const std::string& childFrameId, const std::string& transformId);

// Template specializations
extern template TransformSe3T<float>::TranslationVector loadTranslationFromYaml<float>(const YAML::Node&, const std::string&);
extern template TransformSe3T<double>::TranslationVector loadTranslationFromYaml<double>(const YAML::Node&, const std::string&);

extern template TransformSe3T<float>::RotationMatrix loadRotationMatrixFromYaml<float>(const YAML::Node&, const std::string&);
extern template TransformSe3T<double>::RotationMatrix loadRotationMatrixFromYaml<double>(const YAML::Node&, const std::string&);

extern template TransformSe3T<float> loadTransformSe3FromYaml<float>(const YAML::Node&, const std::string&, const std::string&,
                                                                     const std::string&);
extern template TransformSe3T<double> loadTransformSe3FromYaml<double>(const YAML::Node&, const std::string&, const std::string&,
                                                                       const std::string&);

}  // namespace spatial_atlas::kinematics
