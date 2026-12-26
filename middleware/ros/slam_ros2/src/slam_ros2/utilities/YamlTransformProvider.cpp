#include "slam_ros2/utilities/YamlTransformProvider.hpp"

#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <yaml-cpp/yaml.h>

#include <kinematics_cpp/yaml_parsing.hpp>

#include <logging/EventSink.hpp>

namespace spatial_atlas::slam::ros2 {

YAML::Node findFirstMapContainingAnyKey(const YAML::Node& node, const std::vector<std::string>& keys) {
  if (!node) {
    return YAML::Node();
  }

  if (node.IsMap()) {
    for (const auto& key : keys) {
      if (node[key]) {
        return node;
      }
    }
    for (const auto& entry : node) {
      YAML::Node found = findFirstMapContainingAnyKey(entry.second, keys);
      if (found) {
        return found;
      }
    }
  } else if (node.IsSequence()) {
    for (const auto& item : node) {
      YAML::Node found = findFirstMapContainingAnyKey(item, keys);
      if (found) {
        return found;
      }
    }
  }

  return YAML::Node();
}

std::optional<slam::FrameTransformTable> YamlTransformProvider::fetchTransforms(const slam::CoordinateFrames& coordinateFrames,
                                                                                const std::string& configurationFilePath) const {
  try {
    return loadStaticTransformTable(configurationFilePath, coordinateFrames);
  } catch (const YAML::Exception& exception) {
    logging::log(logging::EventSeverity::kWarning,
                 "Failed to parse YAML transform provider config '" + configurationFilePath + "': " + std::string(exception.what()));
    return std::nullopt;
  } catch (const std::invalid_argument& exception) {
    logging::log(logging::EventSeverity::kWarning,
                 "Invalid YAML transform provider config '" + configurationFilePath + "': " + std::string(exception.what()));
    return std::nullopt;
  } catch (const std::runtime_error& exception) {
    logging::log(logging::EventSeverity::kWarning,
                 "Failed to initialize YAML transform provider from '" + configurationFilePath + "': " + std::string(exception.what()));
    return std::nullopt;
  }
}

YAML::Node YamlTransformProvider::readRosParametersNode(const std::string& configurationFilePath) {
  const YAML::Node root = YAML::LoadFile(configurationFilePath);
  if (!root.IsMap()) {
    return root;
  }

  const std::vector<std::string> keysToFind{"coordinate_frames", "transforms"};
  const YAML::Node foundInRoot = findFirstMapContainingAnyKey(root, keysToFind);
  if (foundInRoot) {
    return foundInRoot;
  }

  return root;
}

std::unordered_map<std::string, std::string> YamlTransformProvider::buildAliasToFrameIdMap(const slam::CoordinateFrames& coordinateFrames) {
  std::unordered_map<std::string, std::string> aliasToFrameId{
      {"imu", coordinateFrames.imuFrameId_},
      {"lidar", coordinateFrames.lidarFrameId_},
      {"base", coordinateFrames.baseFrameId_},
      {"robot", coordinateFrames.baseFrameId_},
      {"estimation", coordinateFrames.estimationFrameId_},
      {"odometry", coordinateFrames.odometryFrameId_},
      {"map", coordinateFrames.mapFrameId_},
  };
  if (!coordinateFrames.gnss1FrameId_.empty()) {
    aliasToFrameId.insert_or_assign("gnss1", coordinateFrames.gnss1FrameId_);
    aliasToFrameId.insert_or_assign("gnss", coordinateFrames.gnss1FrameId_);
  }
  if (!coordinateFrames.gnss2FrameId_.empty()) {
    aliasToFrameId.insert_or_assign("gnss2", coordinateFrames.gnss2FrameId_);
  }
  if (!coordinateFrames.enuFrameId_.empty()) {
    aliasToFrameId.insert_or_assign("enu", coordinateFrames.enuFrameId_);
  }
  if (!coordinateFrames.utmFrameId_.empty()) {
    aliasToFrameId.insert_or_assign("utm", coordinateFrames.utmFrameId_);
  }

  const std::vector<std::string> knownFrameIds{
      coordinateFrames.imuFrameId_,        coordinateFrames.lidarFrameId_,    coordinateFrames.baseFrameId_,
      coordinateFrames.estimationFrameId_, coordinateFrames.odometryFrameId_, coordinateFrames.mapFrameId_,
      coordinateFrames.gnss1FrameId_,      coordinateFrames.gnss2FrameId_,    coordinateFrames.enuFrameId_,
      coordinateFrames.utmFrameId_,
  };
  for (const auto& frameId : knownFrameIds) {
    if (frameId.empty()) {
      continue;
    }
    aliasToFrameId.insert_or_assign(frameId, frameId);
  }

  return aliasToFrameId;
}

std::string YamlTransformProvider::resolveFrameId(const std::string& token,
                                                  const std::unordered_map<std::string, std::string>& aliasToFrameId) {
  const auto it = aliasToFrameId.find(token);
  if (it == aliasToFrameId.end() || it->second.empty()) {
    throw std::invalid_argument("Unknown frame alias or frame ID '" + token + "' while parsing YAML transforms.");
  }
  return it->second;
}

slam::FrameTransformTable YamlTransformProvider::loadStaticTransformTable(const std::string& configurationFilePath,
                                                                          const slam::CoordinateFrames& coordinateFrames) {
  slam::FrameTransformTable staticTransformTable;
  const YAML::Node parametersNode = readRosParametersNode(configurationFilePath);
  const YAML::Node transformsNode = parametersNode["transforms"];
  if (!transformsNode || !transformsNode.IsMap()) {
    logging::log(logging::EventSeverity::kWarning, "Missing or invalid 'transforms' map in sensor configuration: " + configurationFilePath);
  }

  const auto aliasToFrameId = buildAliasToFrameIdMap(coordinateFrames);

  for (const auto& entry : transformsNode) {
    const std::string transformId{entry.first.as<std::string>()};
    const auto frameIds{slam::TransformSe3::extractFrameIdsFromAlgebraicNotation(transformId)};
    if (!frameIds.has_value()) {
      logging::log(logging::EventSeverity::kWarning, "Invalid transform key '" + transformId + "'. Expected format T_parent_child.");
    }

    // Extract data from YAML and parse it into a TransformSe3.
    const std::string parentFrameId{resolveFrameId(frameIds->first, aliasToFrameId)};
    const std::string childFrameId{resolveFrameId(frameIds->second, aliasToFrameId)};
    const YAML::Node transformNode{entry.second};
    const slam::TransformSe3 transform =
        kinematics::loadTransformSe3FromYaml<slam::FloatingPointType>(transformNode, parentFrameId, childFrameId, transformId);

    // Add the transforms to the table
    staticTransformTable.insert_or_assign(slam::TransformSe3::buildTransformSymbol(transform.parentFrameId_, transform.childFrameId_),
                                          transform);

    staticTransformTable.insert_or_assign(slam::TransformSe3::buildTransformSymbol(transform.childFrameId_, transform.parentFrameId_),
                                          transform.inverse());
  }

  if (staticTransformTable.empty()) {
    logging::log(logging::EventSeverity::kWarning, "No transforms were loaded from sensor configuration: " + configurationFilePath);
  }

  return staticTransformTable;
}

}  // namespace spatial_atlas::slam::ros2
