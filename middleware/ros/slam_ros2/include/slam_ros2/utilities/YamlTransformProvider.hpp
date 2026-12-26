#pragma once

#include <optional>
#include <string>
#include <unordered_map>

#include <yaml-cpp/yaml.h>

#include <slam/kinematics/CoordinateFramesManager.hpp>

namespace spatial_atlas::slam::ros2 {

class YamlTransformProvider final {
 public:
  std::optional<slam::FrameTransformTable> fetchTransforms(const slam::CoordinateFrames& coordinateFrames,
                                                           const std::string& configurationFilePath) const;

 private:
  static YAML::Node readRosParametersNode(const std::string& configurationFilePath);

  static std::unordered_map<std::string, std::string> buildAliasToFrameIdMap(const slam::CoordinateFrames& coordinateFrames);

  static std::string resolveFrameId(const std::string& token, const std::unordered_map<std::string, std::string>& aliasToFrameId);

  static slam::FrameTransformTable loadStaticTransformTable(const std::string& configurationFilePath,
                                                            const slam::CoordinateFrames& coordinateFrames);
};

}  // namespace spatial_atlas::slam::ros2
