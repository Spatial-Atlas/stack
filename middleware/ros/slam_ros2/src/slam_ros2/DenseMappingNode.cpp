#include "slam_ros2/DenseMappingNode.hpp"

#include <chrono>
#include <exception>
#include <utility>

#include <logging/EventSink.hpp>

#include <file_handling/FileErrorDescriptor.hpp>

#include <slam/kinematics/CoordinateFramesManager.hpp>

#include <tf2/exceptions.h>
#include <file_handling_ros2_msgs/msg/file_error_descriptor.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include "slam_ros2/utilities/Ros2EventSinkBackend.hpp"
#include "slam_ros2/utilities/coordinate_frames_backend.hpp"
#include "slam_ros2/utilities/deserialization.hpp"
#include "slam_ros2/utilities/serialization.hpp"
#include "slam_ros2/utilities/slam_config_utils.hpp"

namespace spatial_atlas::slam::ros2 {

DenseMappingNode::DenseMappingNode(const std::string& nodeName, const rclcpp::NodeOptions& options)
    : rclcpp::Node(nodeName, options),
      tfBuffer_(std::make_unique<tf2_ros::Buffer>(this->get_clock())),
      tfListener_(std::make_unique<tf2_ros::TransformListener>(*tfBuffer_)) {
}

bool DenseMappingNode::readParameters() {
  if (!configureEventSink(*this)) {
    logging::log(logging::EventSeverity::kError, "Failed to configure event sink.");
    return false;
  }
  if (!configureCoordinateFramesManager(*this, *tfBuffer_)) {
    logging::log(logging::EventSeverity::kError, "Failed to configure coordinate frame manager.");
    return false;
  }

  this->declare_parameter<std::string>("input_point_cloud_topic", parameters_.inputPointCloudTopic_);
  this->declare_parameter<double>("publish_period_s", parameters_.publishPeriodSeconds_);
  this->declare_parameter<double>("tf_lookup_timeout_s", parameters_.tfLookupTimeoutSeconds_);
  this->declare_parameter<std::string>("init_operation_mode", "Active");

  parameters_.inputPointCloudTopic_ = this->get_parameter("input_point_cloud_topic").as_string();
  parameters_.publishPeriodSeconds_ = this->get_parameter("publish_period_s").as_double();
  parameters_.tfLookupTimeoutSeconds_ = this->get_parameter("tf_lookup_timeout_s").as_double();
  const std::string operationModeString = this->get_parameter("init_operation_mode").as_string();
  const auto parsedOperationMode = slam::parseGenericOperationModeFromString(operationModeString);
  if (!parsedOperationMode.has_value()) {
    return false;
  }
  operationMode_ = parsedOperationMode.value();

  if (parameters_.inputPointCloudTopic_.empty()) {
    logging::log(logging::EventSeverity::kError, "Invalid parameter: input_point_cloud_topic must be non-empty.");
    return false;
  }
  if (parameters_.publishPeriodSeconds_ <= 0.0) {
    logging::log(logging::EventSeverity::kError, "Invalid parameter publish_period_s: must be > 0.");
    return false;
  }
  if (parameters_.tfLookupTimeoutSeconds_ < 0.0) {
    logging::log(logging::EventSeverity::kError, "Invalid parameter tf_lookup_timeout_s: must be >= 0.");
    return false;
  }

  auto voxelHashMapParameters = readVoxelHashMapParameters(*this);
  if (!voxelHashMapParameters.has_value()) {
    return false;
  }
  auto mapNormalEstimatorParameters = readVoxelHashMapNormalEstimatorParameters(*this);
  if (!mapNormalEstimatorParameters.has_value()) {
    return false;
  }
  if (!map_.configure(std::move(voxelHashMapParameters.value()), std::move(mapNormalEstimatorParameters.value()))) {
    return false;
  }

  return true;
}

void DenseMappingNode::initTransport() {
  rclcpp::QoS sensorDataQos(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_sensor_data));
  sensorDataQos.keep_last(1);
  sensorDataQos.best_effort();
  sensorDataQos.durability_volatile();

  // Publishers
  rclcpp::QoS latchedQos(1);
  latchedQos.best_effort();
  latchedQos.transient_local();
  mapPointCloudPublisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/dense_mapper/map_point_cloud", latchedQos);
  operationModePublisher_ =
      this->create_publisher<slam_ros2_msgs::msg::GenericOperationModeStamped>("/dense_mapper/operation_mode", latchedQos);

  // Services
  importMapFromFileService_ = this->create_service<file_handling_ros2_msgs::srv::LoadFile>(
      "/dense_mapper/import_map_from_file",
      std::bind(&DenseMappingNode::importMapFromFileServiceCallback, this, std::placeholders::_1, std::placeholders::_2));
  saveMapToFileService_ = this->create_service<file_handling_ros2_msgs::srv::SaveFile>(
      "/dense_mapper/export_map_to_file",
      std::bind(&DenseMappingNode::saveMapToFileServiceCallback, this, std::placeholders::_1, std::placeholders::_2));
  switchOperationModeService_ = this->create_service<slam_ros2_msgs::srv::SwitchGenericOperationMode>(
      "/dense_mapper/switch_operation_mode",
      std::bind(&DenseMappingNode::switchOperationModeServiceCallback, this, std::placeholders::_1, std::placeholders::_2));

  const auto publishPeriod = std::chrono::duration<double>(parameters_.publishPeriodSeconds_);
  mapPointCloudPublishTimer_ = this->create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(publishPeriod),
                                                       std::bind(&DenseMappingNode::publishMapPointCloudTimerCallback, this));
  const auto statusDescriptorsPublishPeriod = std::chrono::duration<double>(0.05);
  statusDescriptorsPublishTimer_ =
      this->create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(statusDescriptorsPublishPeriod),
                              std::bind(&DenseMappingNode::publishStatusDescriptorsTimerCallback, this));

  // Subscribers
  pointCloudSubscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      parameters_.inputPointCloudTopic_, sensorDataQos, std::bind(&DenseMappingNode::pointCloudCallback, this, std::placeholders::_1));
}

void DenseMappingNode::pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (operationMode_ == GenericOperationMode::kInactive) {
      return;
    }
  }

  logging::log(logging::EventSeverity::kDebug,
               "Received point cloud message with " + std::to_string(msg->width * msg->height) + " points.");
  auto pointCloudInSensorFrame = deserialize(*msg);
  if (!pointCloudInSensorFrame.has_value()) {
    logging::log(logging::EventSeverity::kWarning, "Failed to deserialize PointCloud2 message.");
    return;
  }

  auto pointCloudInMapFrame = transformPointCloudToMapFrame(std::move(*pointCloudInSensorFrame));
  if (!pointCloudInMapFrame.has_value()) {
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  const size_t numberOfInsertedPoints{integratePointCloudIntoMap(*pointCloudInMapFrame)};
  if (numberOfInsertedPoints == 0U) {
    logging::log(logging::EventSeverity::kDebug, "No point inserted in map for current point cloud.");
  }
}

void DenseMappingNode::publishStatusDescriptorsTimerCallback() {
  publishOperationMode();
}

void DenseMappingNode::publishOperationMode() {
  slam_ros2_msgs::msg::GenericOperationModeStamped operationModeMsg;
  operationModeMsg.stamp = this->now();
  operationModeMsg.data = serialize(operationMode_);
  operationModePublisher_->publish(operationModeMsg);
}

void DenseMappingNode::publishMapPointCloudTimerCallback() {
  std::lock_guard<std::mutex> lock(mutex_);

  const size_t currentPointCount{map_.voxels().numPoints_};
  if (lastPublishedPointCount_.has_value() && currentPointCount == lastPublishedPointCount_.value()) {
    // Skip if the point cloud hasn't changed since the last time it was published.
    return;
  }

  publishMapPointCloud();
}

void DenseMappingNode::publishMapPointCloud() {
  PointCloudStamped mapPointCloud{map_.renderAllPoints()};
  logging::log(logging::EventSeverity::kDebug,
               "Publishing map point cloud with " + std::to_string(mapPointCloud.points_.getNbPoints()) + " points.");
  mapPointCloudPublisher_->publish(serialize(mapPointCloud));
  lastPublishedPointCount_ = static_cast<size_t>(mapPointCloud.points_.getNbPoints());
}

void DenseMappingNode::importMapFromFileServiceCallback(const std::shared_ptr<file_handling_ros2_msgs::srv::LoadFile::Request> request,
                                                        std::shared_ptr<file_handling_ros2_msgs::srv::LoadFile::Response> response) {
  logging::log(logging::EventSeverity::kInfo, "Received request to load map from file: '" + request->file_path + "'.");
  std::lock_guard<std::mutex> lock(mutex_);
  const auto loadOutcome = mapFileManager_.loadMapFromFile(request->file_path, map_);
  if (!loadOutcome.has_value()) {
    response->success = false;
    response->file_error = serialize(loadOutcome.error());
    return;
  }

  logging::log(logging::EventSeverity::kInfo,
               "Finished loading map from file. Inserted points into voxel hash map: " + std::to_string(map_.voxels().numPoints_) + ".");
  response->success = true;
  response->message = "Loaded " + std::to_string(map_.voxels().numPoints_) + " points from file.";

  logging::log(logging::EventSeverity::kInfo, "Map loading from file completed successfully.");

  // Publish point cloud.
  publishMapPointCloud();
}

void DenseMappingNode::saveMapToFileServiceCallback(const std::shared_ptr<file_handling_ros2_msgs::srv::SaveFile::Request> request,
                                                    std::shared_ptr<file_handling_ros2_msgs::srv::SaveFile::Response> response) {
  logging::log(logging::EventSeverity::kInfo, "Received request to save map to file: '" + request->file_path + "'.");
  std::lock_guard<std::mutex> lock(mutex_);
  const auto saveOutcome = mapFileManager_.saveMapToFile(request->file_path, map_);
  if (!saveOutcome.has_value()) {
    response->success = false;
    response->file_error = serialize(saveOutcome.error());
    return;
  }

  response->success = true;
  response->message = "Saved " + std::to_string(map_.voxels().numPoints_) + " points to '" + request->file_path + "'.";
  response->file_error.code = file_handling_ros2_msgs::msg::FileErrorDescriptor::OK;
  response->file_error.details = "";

  logging::log(logging::EventSeverity::kInfo, "Map successfully saved to file: '" + request->file_path + "'.");
}

void DenseMappingNode::switchOperationModeServiceCallback(
    const std::shared_ptr<slam_ros2_msgs::srv::SwitchGenericOperationMode::Request> request,
    std::shared_ptr<slam_ros2_msgs::srv::SwitchGenericOperationMode::Response> response) {
  const auto desiredOperationMode = deserialize(request->desired_operation_mode);
  if (!desiredOperationMode.has_value()) {
    response->success = false;
    response->message = "Invalid desired_operation_mode value.";
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  operationMode_ = desiredOperationMode.value();
  response->success = true;
  response->message = "Operation mode switched to '" + convertToString(desiredOperationMode.value()) + "' successfully.";
  logging::log(logging::EventSeverity::kInfo, response->message);

  publishOperationMode();
}

std::optional<PointCloudStamped> DenseMappingNode::transformPointCloudToMapFrame(PointCloudStamped pointCloudInSensorFrame) const {
  const std::string mapFrameId = slam::CoordinateFramesManager::instance().coordinateFrames().mapFrameId_;
  if (mapFrameId.empty()) {
    logging::log(logging::EventSeverity::kWarning, "Map frame is empty in CoordinateFramesManager.");
    return std::nullopt;
  }

  geometry_msgs::msg::TransformStamped T_map_sensorMsg;
  try {
    const rclcpp::Duration tfLookupTimeout = rclcpp::Duration::from_seconds(parameters_.tfLookupTimeoutSeconds_);
    T_map_sensorMsg = tfBuffer_->lookupTransform(mapFrameId, pointCloudInSensorFrame.frameId_, serialize(pointCloudInSensorFrame.stamp_),
                                                 tfLookupTimeout);
  } catch (const tf2::TransformException& ex) {
    logging::log(logging::EventSeverity::kWarning,
                 "Failed to lookup T_" + mapFrameId + "_" + pointCloudInSensorFrame.frameId_ + ": " + ex.what());
    return std::nullopt;
  }

  const slam::TransformSe3 T_map_sensor{deserialize(T_map_sensorMsg)};
  if (!pointCloudInSensorFrame.multiplyOnTheLeft(T_map_sensor)) {
    logging::log(logging::EventSeverity::kWarning, "Failed to transform point cloud to map frame.");
    return std::nullopt;
  }

  // Confusing naming: After applying T_map_sensor, the point cloud is in the map frame.
  return pointCloudInSensorFrame;
}

// TODO remove by improving the signature of Map::addPoints
size_t DenseMappingNode::integratePointCloudIntoMap(PointCloudStamped& pointCloudInMapFrame) {
  const size_t initialPointCount{map_.voxels().numPoints_};
  const TrajPoint identityTrajPoint{
      pointCloudInMapFrame.stamp_, pointCloudInMapFrame.frameId_, pointCloudInMapFrame.frameId_, Vector3::Zero(), Quaternion::Identity(),
  };
  if (!map_.addPoints(identityTrajPoint, pointCloudInMapFrame)) {
    logging::log(logging::EventSeverity::kWarning, "Failed to add points to map.");
    return 0U;
  }

  const size_t numberOfInsertedPoints{map_.voxels().numPoints_ - initialPointCount};
  logging::log(logging::EventSeverity::kDebug, "Inserted " + std::to_string(numberOfInsertedPoints) + " points into map.");

  return numberOfInsertedPoints;
}

}  // namespace spatial_atlas::slam::ros2
