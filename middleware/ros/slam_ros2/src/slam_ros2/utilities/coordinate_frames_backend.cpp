#include "slam_ros2/utilities/coordinate_frames_backend.hpp"

#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

#include <logging/EventSink.hpp>
#include <slam/kinematics/CoordinateFramesManager.hpp>

#include "slam_ros2/utilities/Tf2TransformProvider.hpp"
#include "slam_ros2/utilities/YamlTransformProvider.hpp"

namespace spatial_atlas::slam::ros2 {

std::optional<slam::CoordinateFrames> tryLoadCoordinateFramesFromNode(rclcpp::Node& node) {
  // Declare parameters
  node.declare_parameter<std::string>("coordinate_frames.robot.imu", "");
  node.declare_parameter<std::string>("coordinate_frames.robot.lidar", "");
  node.declare_parameter<std::string>("coordinate_frames.robot.base", "");
  node.declare_parameter<std::string>("coordinate_frames.robot.gnss1", "");
  node.declare_parameter<std::string>("coordinate_frames.robot.gnss2", "");
  node.declare_parameter<std::string>("coordinate_frames.robot.estimation", "");
  node.declare_parameter<std::string>("coordinate_frames.inertial.odometry", "");
  node.declare_parameter<std::string>("coordinate_frames.inertial.map", "");
  node.declare_parameter<std::string>("coordinate_frames.inertial.enu", "");
  node.declare_parameter<std::string>("coordinate_frames.inertial.utm", "");

  const std::string imuFrameId{node.get_parameter("coordinate_frames.robot.imu").as_string()};
  const std::string lidarFrameId{node.get_parameter("coordinate_frames.robot.lidar").as_string()};
  const std::string baseFrameId{node.get_parameter("coordinate_frames.robot.base").as_string()};
  const std::string gnss1FrameId{node.get_parameter("coordinate_frames.robot.gnss1").as_string()};
  const std::string gnss2FrameId{node.get_parameter("coordinate_frames.robot.gnss2").as_string()};
  const std::string estimationFrameId{node.get_parameter("coordinate_frames.robot.estimation").as_string()};

  const std::string odometryFrameId{node.get_parameter("coordinate_frames.inertial.odometry").as_string()};
  const std::string mapFrameId{node.get_parameter("coordinate_frames.inertial.map").as_string()};
  const std::string enuFrameId{node.get_parameter("coordinate_frames.inertial.enu").as_string()};
  const std::string utmFrameId{node.get_parameter("coordinate_frames.inertial.utm").as_string()};

  if (imuFrameId.empty() || lidarFrameId.empty() || baseFrameId.empty() || estimationFrameId.empty() || odometryFrameId.empty() ||
      mapFrameId.empty()) {
    logging::log(logging::EventSeverity::kWarning,
                 "One or more coordinate frame parameters are empty. Ensure that all of the following parameters are set: " +
                     std::string("coordinate_frames.robot.imu, coordinate_frames.robot.lidar, ") +
                     std::string("coordinate_frames.robot.base, coordinate_frames.robot.estimation, ") +
                     std::string("coordinate_frames.inertial.odometry, coordinate_frames.inertial.map."));
    return std::nullopt;
  }

  return slam::CoordinateFrames{
      .imuFrameId_ = imuFrameId,
      .lidarFrameId_ = lidarFrameId,
      .baseFrameId_ = baseFrameId,
      .gnss1FrameId_ = gnss1FrameId,
      .gnss2FrameId_ = gnss2FrameId,
      .estimationFrameId_ = estimationFrameId,
      .odometryFrameId_ = odometryFrameId,
      .mapFrameId_ = mapFrameId,
      .enuFrameId_ = enuFrameId,
      .utmFrameId_ = utmFrameId,
  };
}

bool configureCoordinateFramesManager(rclcpp::Node& node, const tf2_ros::Buffer& tfBuffer) {
  // Choose the frame provider backend.
  node.declare_parameter<std::string>("coordinate_frames.provider_backend", "yaml");
  node.declare_parameter<std::string>("coordinate_frames.transforms_file", "");
  const std::string frameProviderBackend{node.get_parameter("coordinate_frames.provider_backend").as_string()};
  const auto coordinateFrames = tryLoadCoordinateFramesFromNode(node);
  if (!coordinateFrames.has_value()) {
    logging::log(logging::EventSeverity::kWarning,
                 "Missing coordinate frame parameters. Configure coordinate_frames.robot.* and coordinate_frames.inertial.*.");
    return false;
  }
  std::ostringstream oss;
  oss << "Configuring CoordinateFramesManager with robot frames (base: '" << coordinateFrames->baseFrameId_ << "', lidar: '"
      << coordinateFrames->lidarFrameId_ << "', imu: '" << coordinateFrames->imuFrameId_ << "', estimation: '"
      << coordinateFrames->estimationFrameId_ << "'";
  if (!coordinateFrames->gnss1FrameId_.empty()) {
    oss << ", gnss1: '" << coordinateFrames->gnss1FrameId_ << "'";
  }
  if (!coordinateFrames->gnss2FrameId_.empty()) {
    oss << ", gnss2: '" << coordinateFrames->gnss2FrameId_ << "'";
  }
  oss << ") and inertial frames (map: '" << coordinateFrames->mapFrameId_ << "', odometry: '" << coordinateFrames->odometryFrameId_ << "'";
  if (!coordinateFrames->enuFrameId_.empty()) {
    oss << ", enu: '" << coordinateFrames->enuFrameId_ << "'";
  }
  if (!coordinateFrames->utmFrameId_.empty()) {
    oss << ", utm: '" << coordinateFrames->utmFrameId_ << "'";
  }
  oss << ").";
  logging::log(logging::EventSeverity::kDebug, oss.str());

  if (frameProviderBackend == "yaml") {
    logging::log(logging::EventSeverity::kInfo, "Using YAML backend for static coordinate frame transforms.");
    YamlTransformProvider staticTransformBackend;
    const std::string yamlConfigFile{node.get_parameter("coordinate_frames.transforms_file").as_string()};
    try {
      const auto staticTransformTable = staticTransformBackend.fetchTransforms(coordinateFrames.value(), yamlConfigFile);
      if (!staticTransformTable.has_value()) {
        logging::log(logging::EventSeverity::kWarning, "Failed to fetch static transforms from YAML backend for '" + yamlConfigFile + "'.");
        return false;
      }
      slam::CoordinateFramesManager::instance().setStaticTransformTable(coordinateFrames.value(), staticTransformTable.value());
    } catch (const std::runtime_error& exception) {
      logging::log(logging::EventSeverity::kWarning,
                   "Failed to configure static transforms from YAML file '" + yamlConfigFile + "': " + std::string(exception.what()));
      return false;
    }
  } else if (frameProviderBackend == "tf2") {
    logging::log(logging::EventSeverity::kInfo, "Using tf2 backend for static coordinate frame transforms.");
    Tf2TransformProvider staticTransformBackend;
    try {
      const auto staticTransformTable = staticTransformBackend.fetchTransforms(coordinateFrames.value(), tfBuffer);
      if (!staticTransformTable.has_value()) {
        logging::log(logging::EventSeverity::kWarning, "Failed to fetch static transforms from tf2 backend.");
        return false;
      }
      slam::CoordinateFramesManager::instance().setStaticTransformTable(coordinateFrames.value(), staticTransformTable.value());
    } catch (const std::runtime_error& exception) {
      logging::log(logging::EventSeverity::kWarning,
                   "Failed to configure static transforms from tf2. Ensure that all robot frames are connected in the tf2 tree. " +
                       std::string(exception.what()));
      return false;
    }
    return true;
  } else {
    logging::log(logging::EventSeverity::kWarning,
                 "Unsupported frame_provider.backend '" + frameProviderBackend + "'. Supported backends are tf2 and yaml.");
    return false;
  }

  return true;
}

}  // namespace spatial_atlas::slam::ros2
