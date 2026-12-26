#include "slam_ros2/TransformBroadcasterNode.hpp"

#include <chrono>
#include <string>
#include <string_view>
#include <vector>

#include <logging/EventSink.hpp>
#include <slam/kinematics/CoordinateFramesManager.hpp>

#include "slam_ros2/utilities/Ros2EventSinkBackend.hpp"
#include "slam_ros2/utilities/coordinate_frames_backend.hpp"
#include "slam_ros2/utilities/deserialization.hpp"
#include "slam_ros2/utilities/serialization.hpp"

namespace spatial_atlas::slam::ros2 {

TransformBroadcasterNode::TransformBroadcasterNode(const std::string& nodeName)
    : rclcpp::Node(nodeName),
      tfBroadcaster_(std::make_unique<tf2_ros::TransformBroadcaster>(this)),
      staticTfBroadcaster_(std::make_unique<tf2_ros::StaticTransformBroadcaster>(this)),
      tfBuffer_(std::make_unique<tf2_ros::Buffer>(this->get_clock())),
      tfListener_(std::make_unique<tf2_ros::TransformListener>(*tfBuffer_)) {
}

bool TransformBroadcasterNode::readParameters() {
  if (!configureEventSink(*this)) {
    logging::log(logging::EventSeverity::kError, "Failed to configure event sink.");
    return false;
  }
  if (!configureCoordinateFramesManager(*this, *tfBuffer_)) {
    logging::log(logging::EventSeverity::kError, "Failed to configure coordinate frame manager.");
    return false;
  }

  this->declare_parameter<bool>("broadcast_static_transforms", broadcastStaticTransformsIsEnabled_);
  broadcastStaticTransformsIsEnabled_ = this->get_parameter("broadcast_static_transforms").as_bool();

  return true;
}

void TransformBroadcasterNode::initTransport() {
  rclcpp::QoS latchedQoS(1);
  latchedQoS.reliable();
  latchedQoS.transient_local();

  T_map_originPublisher_ =
      this->create_publisher<geometry_msgs::msg::PoseStamped>("/transform_broadcaster/coordinate_frames/T_map_origin", latchedQoS);
  T_enu_originPublisher_ =
      this->create_publisher<geometry_msgs::msg::PoseStamped>("/transform_broadcaster/coordinate_frames/T_enu_origin", latchedQoS);

  slam_T_map_robotSubscriber_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/slam/trajectory/T_map_robot", 1, std::bind(&TransformBroadcasterNode::slam_T_map_robotPoseCallback, this, std::placeholders::_1));
  global_T_enu_mapSubscriber_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/trajectory_fuser/trajectory/T_enu_map", 1,
      std::bind(&TransformBroadcasterNode::T_enu_mapPoseCallback, this, std::placeholders::_1));

  if (broadcastStaticTransformsIsEnabled_) {
    broadcastStaticTransforms();
  } else {
    logging::log(logging::EventSeverity::kDebug, "Static transform broadcasting is disabled by parameter 'broadcast_static_transforms'.");
  }
  publishCoordinateFrameOriginPoses();
}

void TransformBroadcasterNode::publishCoordinateFrameOriginPoses() {
  const slam::CoordinateFrames coordinateFrames = slam::CoordinateFramesManager::instance().coordinateFrames();
  const auto stamp = this->now();

  geometry_msgs::msg::PoseStamped T_map_origin;
  T_map_origin.header.stamp = stamp;
  T_map_origin.header.frame_id = coordinateFrames.mapFrameId_;
  T_map_origin.pose.orientation.w = 1.0;
  T_map_originPublisher_->publish(T_map_origin);

  geometry_msgs::msg::PoseStamped T_enu_origin;
  T_enu_origin.header.stamp = stamp;
  T_enu_origin.header.frame_id = coordinateFrames.enuFrameId_;
  T_enu_origin.pose.orientation.w = 1.0;
  T_enu_originPublisher_->publish(T_enu_origin);
}

void TransformBroadcasterNode::slam_T_map_robotPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
  const auto coordinateFrames = slam::CoordinateFramesManager::instance().coordinateFrames();
  const std::optional<slam::TransformSe3> transform = deserialize(*msg, coordinateFrames.baseFrameId_);
  if (!transform.has_value()) {
    logging::log(logging::EventSeverity::kWarning, "Ignoring invalid SLAM T_map_robot pose.");
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  latestT_map_robot_ = transform.value();
  tfBroadcaster_->sendTransform(convertToGeometryMsgsTransformStamped(latestT_map_robot_.value(), msg->header.stamp));
}

void TransformBroadcasterNode::T_enu_mapPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
  const auto coordinateFrames = slam::CoordinateFramesManager::instance().coordinateFrames();
  const std::optional<slam::TransformSe3> transform = deserialize(*msg, coordinateFrames.mapFrameId_);
  if (!transform.has_value()) {
    logging::log(logging::EventSeverity::kWarning, "Ignoring invalid global T_enu_map pose.");
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  latestT_enu_map_ = transform.value();
  tfBroadcaster_->sendTransform(convertToGeometryMsgsTransformStamped(latestT_enu_map_.value(), msg->header.stamp));
}

void TransformBroadcasterNode::broadcastStaticTransforms() {
  const slam::CoordinateFrames coordinateFrames = slam::CoordinateFramesManager::instance().coordinateFrames();

  std::vector<geometry_msgs::msg::TransformStamped> staticTransforms;
  staticTransforms.reserve(4U);
  const auto stamp = this->now();
  auto appendStaticIfFound = [&](const std::string& parentFrameId, const std::string& childFrameId) {
    if (parentFrameId == childFrameId) {
      return;
    }
    const auto transform = slam::CoordinateFramesManager::instance().lookupStaticTransform(parentFrameId, childFrameId);
    if (!transform.has_value()) {
      return;
    }

    geometry_msgs::msg::TransformStamped transformMsg;
    transformMsg.header.stamp = stamp;
    transformMsg.header.frame_id = transform->parentFrameId_;
    transformMsg.child_frame_id = transform->childFrameId_;
    transformMsg.transform.translation = convertToGeometryMsgsVector3(transform->translation_);
    transformMsg.transform.rotation = serialize(transform->rotation_);
    staticTransforms.push_back(std::move(transformMsg));
  };

  appendStaticIfFound(coordinateFrames.baseFrameId_, coordinateFrames.lidarFrameId_);
  appendStaticIfFound(coordinateFrames.baseFrameId_, coordinateFrames.imuFrameId_);
  appendStaticIfFound(coordinateFrames.baseFrameId_, coordinateFrames.estimationFrameId_);

  // Optional frames
  if (!coordinateFrames.gnss1FrameId_.empty()) {
    appendStaticIfFound(coordinateFrames.baseFrameId_, coordinateFrames.gnss1FrameId_);
  }
  if (!coordinateFrames.gnss2FrameId_.empty()) {
    appendStaticIfFound(coordinateFrames.baseFrameId_, coordinateFrames.gnss2FrameId_);
  }

  staticTfBroadcaster_->sendTransform(staticTransforms);
  logging::log(logging::EventSeverity::kInfo,
               "Broadcasted static transforms T_base_lidar, T_base_gnss1, T_base_gnss2 and T_base_imu when available.");
}

}  // namespace spatial_atlas::slam::ros2
