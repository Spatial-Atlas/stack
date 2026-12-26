#include "slam_ros2/SlamNode.hpp"

#include <chrono>
#include <cstddef>
#include <filesystem>
#include <optional>
#include <sstream>
#include <string>

#include <file_handling/FileErrorDescriptor.hpp>
#include <file_handling_ros2_msgs/msg/file_error_descriptor.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <logging/EventSink.hpp>
#include <logging/ScopedEventTimer.hpp>

#include <slam/kinematics/CoordinateFramesManager.hpp>

#include "slam_ros2/utilities/Ros2EventSinkBackend.hpp"
#include "slam_ros2/utilities/coordinate_frames_backend.hpp"
#include "slam_ros2/utilities/deserialization.hpp"
#include "slam_ros2/relocalization_initial_guess_retrieval.hpp"
#include "slam_ros2/utilities/serialization.hpp"
#include "slam_ros2/utilities/slam_config_utils.hpp"
#include "slam_ros2/utilities/visualization_utils.hpp"

namespace spatial_atlas::slam::ros2 {

SlamNode::SlamNode(const std::string& nodeName, const rclcpp::NodeOptions& options)
    : rclcpp::Node(nodeName, options),
      tfBuffer_(std::make_unique<tf2_ros::Buffer>(this->get_clock())),
      tfListener_(std::make_unique<tf2_ros::TransformListener>(*tfBuffer_)) {
  lidarCallbackGroup_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  imuCallbackGroup_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  fileIoCallbackGroup_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
}

bool SlamNode::readParameters() {
  if (!configureCoordinateFramesManager(*this, *tfBuffer_)) {
    RCLCPP_ERROR(this->get_logger(), "Failed to configure coordinate frame manager.");
    return false;
  }
  if (!configureEventSink(*this)) {
    logging::log(logging::EventSeverity::kError, "Failed to configure event sink.");
    return false;
  }

  auto sensorsConfiguration = loadSensorsConfiguration(*this, "sensors", SensorMask::kLidar | SensorMask::kImu);
  if (!sensorsConfiguration.has_value()) {
    logging::log(logging::EventSeverity::kError, "Failed to load required sensor configuration for online SLAM.");
    return false;
  }
  parameters_.sensors_ = std::move(*sensorsConfiguration);
  this->declare_parameter<double>("wait_for_message_timeout_seconds", std::chrono::duration<double>(parameters_.waitForMessageTimeout_).count());
  const auto waitForMessageTimeoutSeconds = this->get_parameter("wait_for_message_timeout_seconds").as_double();
  if (waitForMessageTimeoutSeconds <= 0.0) {
    logging::log(logging::EventSeverity::kError, "Invalid parameter 'wait_for_message_timeout_seconds': value must be > 0.");
    return false;
  }
  parameters_.waitForMessageTimeout_ =
      std::chrono::duration_cast<TimeDuration>(std::chrono::duration<double>(waitForMessageTimeoutSeconds));
  auto slamParameters = readSlamManagerParameters(*this);
  if (!slamParameters.has_value()) {
    return false;
  }
  auto deskewerParameters = readPointCloudDeskewerParameters(*this);
  if (!deskewerParameters.has_value()) {
    return false;
  }
  auto imuIntegratorParameters = readImuIntegratorParameters(*this);
  if (!imuIntegratorParameters.has_value()) {
    return false;
  }
  imuIntegratorParameters->gravityDirection_ = parameters_.sensors_.imu_->gravityDirection_;
  imuIntegratorParameters->gravityMagnitude_ = parameters_.sensors_.imu_->gravityMagnitude_;
  slamParameters->initialGuessImuTiltEstimatorParameters_.gravityDirection_ = parameters_.sensors_.imu_->gravityDirection_;
  slamParameters->initialGuessImuTiltEstimatorParameters_.gravityMagnitude_ = parameters_.sensors_.imu_->gravityMagnitude_;
  slamParameters->initialGuessImuTiltEstimatorParameters_.bodyFrameConvention_ = parameters_.sensors_.imu_->frameConvention_;
  auto localizerParameters = readPointCloudInertialLocalizerParameters(*this);
  if (!localizerParameters.has_value()) {
    return false;
  }
  auto localizationValidatorParameters = readLocalizationValidatorParameters(*this);
  if (!localizationValidatorParameters.has_value()) {
    return false;
  }
  auto relocalizerParameters = readRelocalizerParameters(*this);
  if (!relocalizerParameters.has_value()) {
    return false;
  }
  auto icpParameters = readPointToPlaneIcpParameters(*this);
  if (!icpParameters.has_value()) {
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
  this->declare_parameter<int>("trajectory.max_size", 50);
  const int trajectoryMaxSize = this->get_parameter("trajectory.max_size").as_int();
  if (trajectoryMaxSize <= 0) {
    logging::log(logging::EventSeverity::kError, "Invalid parameter 'trajectory.max_size': value must be > 0.");
    return false;
  }
  if (!slam_.configure(std::move(slamParameters.value()), std::move(deskewerParameters.value()), std::move(imuIntegratorParameters.value()),
                       std::move(icpParameters.value()), std::move(voxelHashMapParameters.value()),
                       std::move(mapNormalEstimatorParameters.value()), std::move(localizerParameters.value()),
                       std::move(localizationValidatorParameters.value()), std::move(relocalizerParameters.value()),
                       static_cast<std::size_t>(trajectoryMaxSize))) {
    logging::log(logging::EventSeverity::kError, "Failed to configure SlamManager.");
    return false;
  }

  return true;
}

void SlamNode::initPublishers() {
  rclcpp::QoS eventQos(1);
  eventQos.best_effort();
  eventQos.transient_local();

  const std::string nodeName{this->get_name()};
  // Processed point clouds
  deskewedPointCloudPublisher_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>(nodeName + "/sensors/deskewed_point_cloud", eventQos);
  filteredPointCloudPublisher_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>(nodeName + "/sensors/filtered_point_cloud", eventQos);
  registeredPointCloudPublisher_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>(nodeName + "/sensors/registered_point_cloud", eventQos);
  // Map
  rclcpp::QoS latchedQos(1);
  latchedQos.reliable();
  latchedQos.transient_local();
  mapPointCloudPublisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(nodeName + "/map/point_cloud", latchedQos);
  mapAabbPublisher_ = this->create_publisher<visualization_msgs::msg::Marker>(nodeName + "/map/axis_aligned_bounding_box", eventQos);
  mapOriginPosePublisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(nodeName + "/map/origin_pose", eventQos);

  // Estimates
  T_map_robot_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(nodeName + "/trajectory/T_map_robot", eventQos);
  TrajPoint_map_robotPublisher_ =
      this->create_publisher<kinematics_ros2_msgs::msg::TrajPoint>(nodeName + "/trajectory/TrajPoint_map_robot", eventQos);
  prev_TrajPoint_map_robotPublisher_ =
      this->create_publisher<kinematics_ros2_msgs::msg::TrajPoint>(nodeName + "/trajectory/prev_TrajPoint_map_robot", eventQos);
  propagated_TrajPoint_map_robotPublisher_ =
      this->create_publisher<kinematics_ros2_msgs::msg::TrajPoint>(nodeName + "/trajectory/propagated_TrajPoint_map_robot", eventQos);
  registered_TrajPoint_map_robotPublisher_ =
      this->create_publisher<kinematics_ros2_msgs::msg::TrajPoint>(nodeName + "/trajectory/registered_TrajPoint_map_robot", eventQos);

  // Trajectories
  T_enu_robotPathPublisher_ = this->create_publisher<nav_msgs::msg::Path>(nodeName + "/trajectory/path_T_map_robot", eventQos);
  pointCloudDeskewingPathPublisher_ =
      this->create_publisher<nav_msgs::msg::Path>(nodeName + "/point_cloud_deskewing/propagated_path", eventQos);
  relocalizationRegisteredPathPublisher_ =
      this->create_publisher<nav_msgs::msg::Path>(nodeName + "/trajectory/relocalization/path_registeredT_map_robot", eventQos);
  relocalizationInitialGuessesPathPublisher_ =
      this->create_publisher<nav_msgs::msg::Path>(nodeName + "/trajectory/relocalization/path_initialGuessT_map_robot", eventQos);

  // Status descriptors
  mapIoStatusPublisher_ = this->create_publisher<slam_ros2_msgs::msg::MapIoStatusStamped>("/slam/map_io_status", eventQos);
  executionStagePublisher_ = this->create_publisher<slam_ros2_msgs::msg::ExecutionStageStamped>("/slam/execution_stage", eventQos);
  localizationQualityPublisher_ =
      this->create_publisher<slam_ros2_msgs::msg::LocalizationQualityStamped>("/slam/localization_quality", eventQos);
  geodeticAnchorPublisher_ = this->create_publisher<slam_ros2_msgs::msg::GeodeticAnchorStamped>("/slam/geodetic_anchor", eventQos);

  rclcpp::QoS operationModeQos(1);
  operationModeQos.best_effort();
  operationModeQos.transient_local();
  operationModePublisher_ = this->create_publisher<slam_ros2_msgs::msg::OperationModeStamped>("/slam/operation_mode", operationModeQos);
  initialGuessPublisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/slam/trajectory/initialGuess_T_map_robot", eventQos);

  // Publishing timers
  const auto statusDescriptorsPublishPeriod = std::chrono::duration<double>(0.05);
  statusDescriptorsPublishTimer_ =
      this->create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(statusDescriptorsPublishPeriod),
                              std::bind(&SlamNode::publishStatusDescriptorsTimerCallback, this));
}

void SlamNode::initSubscribers() {
  const auto* lidarTransport = tryGetRos2TransportConfig(parameters_.sensors_.lidar_->transport_);
  const auto* imuTransport = tryGetRos2TransportConfig(parameters_.sensors_.imu_->transport_);
  if (lidarTransport == nullptr || imuTransport == nullptr) {
    logging::log(logging::EventSeverity::kError, "Failed to parse ROS2 transport for lidar or IMU.");
    return;
  }

  rclcpp::QoS lidarQos(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_sensor_data));
  lidarQos.best_effort();
  lidarQos.durability_volatile();
  lidarQos.keep_last(1);
  rclcpp::SubscriptionOptions lidarSubscriptionOptions;
  lidarSubscriptionOptions.callback_group = lidarCallbackGroup_;
  lidarPointCloudSubscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      lidarTransport->topic_, lidarQos, [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) { ingestPointCloudMsg(*msg); },
      lidarSubscriptionOptions);

  rclcpp::QoS imuQos(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_sensor_data));
  imuQos.best_effort();
  imuQos.durability_volatile();
  imuQos.keep_last(10);
  rclcpp::SubscriptionOptions imuSubscriptionOptions;
  imuSubscriptionOptions.callback_group = imuCallbackGroup_;
  imuSubscriber_ = this->create_subscription<sensor_msgs::msg::Imu>(
      imuTransport->topic_, imuQos, [this](const sensor_msgs::msg::Imu::SharedPtr msg) { ingestImuMsg(*msg); }, imuSubscriptionOptions);
}

void SlamNode::shutdownSubscribers() {
  lidarPointCloudSubscriber_.reset();
  imuSubscriber_.reset();
}

void SlamNode::initServices() {
  const auto servicesQos = rmw_qos_profile_services_default;
  switchOperationModeService_ = this->create_service<slam_ros2_msgs::srv::SwitchOperationMode>(
      "/slam/switch_operation_mode",
      std::bind(&SlamNode::switchOperationModeServiceCallback, this, std::placeholders::_1, std::placeholders::_2), servicesQos);
  getGeodeticAnchorService_ = this->create_service<slam_ros2_msgs::srv::GetGeodeticAnchor>(
      "/slam/get_geodetic_anchor",
      std::bind(&SlamNode::getGeodeticAnchorServiceCallback, this, std::placeholders::_1, std::placeholders::_2), servicesQos,
      fileIoCallbackGroup_);
  setGeodeticAnchorService_ = this->create_service<slam_ros2_msgs::srv::SetGeodeticAnchor>(
      "/slam/set_geodetic_anchor",
      std::bind(&SlamNode::setGeodeticAnchorServiceCallback, this, std::placeholders::_1, std::placeholders::_2), servicesQos,
      fileIoCallbackGroup_);
  resetService_ = this->create_service<std_srvs::srv::Trigger>(
      "/slam/reset", std::bind(&SlamNode::resetServiceCallback, this, std::placeholders::_1, std::placeholders::_2), servicesQos,
      fileIoCallbackGroup_);
  publishMapService_ = this->create_service<std_srvs::srv::Trigger>(
      "/slam/publish_map", std::bind(&SlamNode::publishMapServiceCallback, this, std::placeholders::_1, std::placeholders::_2), servicesQos,
      fileIoCallbackGroup_);
  loadMapFromFileService_ = this->create_service<file_handling_ros2_msgs::srv::LoadFile>(
      "/slam/load_map_from_file", std::bind(&SlamNode::loadMapFromFileServiceCallback, this, std::placeholders::_1, std::placeholders::_2),
      servicesQos, fileIoCallbackGroup_);
  saveMapToFileService_ = this->create_service<file_handling_ros2_msgs::srv::SaveFile>(
      "/slam/save_map_to_file", std::bind(&SlamNode::saveMapToFileServiceCallback, this, std::placeholders::_1, std::placeholders::_2),
      servicesQos, fileIoCallbackGroup_);
  relocalizeService_ = this->create_service<slam_ros2_msgs::srv::WorkflowRelocalize>(
      "/slam/relocalize", std::bind(&SlamNode::relocalizeServiceCallback, this, std::placeholders::_1, std::placeholders::_2), servicesQos);
}

std::optional<TrajPoint> SlamNode::ingestPointCloudMsg(const sensor_msgs::msg::PointCloud2& msg) {
  logging::ScopedEventSinkContext eventSinkContext(logging::EventSink::instance(), this->get_name());
  const std::string latencyEventId{"active_estimation"};
  logging::ScopedEventTimer processTimer(logging::EventSink::instance(), latencyEventId, "callback_point_cloud");

  auto deserializedPc = deserialize(msg);
  if (!deserializedPc.has_value()) {
    logging::log(logging::EventSeverity::kWarning, "Failed to deserialize PointCloud2 message.");
    return std::nullopt;
  }

  const auto processResult = slam_.processPointCloud(deserializedPc.value());

  // Publish results and flush event sink
  publishState(processResult);
  logging::EventSink::instance().flush(latencyEventId);

  // Return latest estimate
  const auto latestTrajPointOptional = slam_.state().accessTrajectory().fetchLatest();
  if (!latestTrajPointOptional.has_value()) {
    logging::log(logging::EventSeverity::kDebug, "No trajectory point available after processing point cloud.");
    return std::nullopt;
  }
  return latestTrajPointOptional.value();
}

void SlamNode::ingestImuMsg(const sensor_msgs::msg::Imu& msg) {
  logging::ScopedEventSinkContext eventSinkContext(logging::EventSink::instance(), this->get_name());
  const std::string latencyEventId{"active_estimation"};
  logging::ScopedEventTimer processTimer(logging::EventSink::instance(), latencyEventId, "callback_imu");

  auto deserializedImu = deserialize(msg);
  if (!deserializedImu.has_value()) {
    logging::log(logging::EventSeverity::kWarning, "Failed to deserialize IMU message.");
    return;
  }

  if (!slam_.processImu(deserializedImu.value())) {
    logging::log(logging::EventSeverity::kWarning, "Failed to process IMU measurement.");
  }

  logging::EventSink::instance().flush(latencyEventId);
}

void SlamNode::switchOperationModeServiceCallback(const std::shared_ptr<slam_ros2_msgs::srv::SwitchOperationMode::Request> request,
                                                  std::shared_ptr<slam_ros2_msgs::srv::SwitchOperationMode::Response> response) {
  const auto desiredOperationMode = deserialize(request->desired_operation_mode);
  if (!desiredOperationMode.has_value()) {
    response->success = false;
    response->message = "Invalid desired_operation_mode value.";
    return;
  }

  if (!slam_.setOperationMode(desiredOperationMode.value())) {
    response->success = false;
    response->message = "Failed to switch operation mode. Requested mode is currently unsupported.";
    return;
  }

  if (desiredOperationMode.value() == OperationMode::kInactive) {
    shutdownSubscribers();
  } else {
    initSubscribers();
  }

  response->success = true;
  response->message = "Operation mode switched to '" + convertToString(desiredOperationMode.value()) + "' successfully.";

  logging::log(logging::EventSeverity::kInfo, response->message);

  publishOperationMode();
}

void SlamNode::loadMapFromFileServiceCallback(const std::shared_ptr<file_handling_ros2_msgs::srv::LoadFile::Request> request,
                                              std::shared_ptr<file_handling_ros2_msgs::srv::LoadFile::Response> response) {
  if (!slam_.setOperationMode(slam::OperationMode::kInactive)) {
    response->message = "Failed to switch SLAM to INACTIVE before loading map.";
    response->success = false;
    response->file_error.code = file_handling_ros2_msgs::msg::FileErrorDescriptor::INTERNAL_ERROR;
    response->file_error.details = response->message;
    return;
  }
  publishOperationMode();

  const auto loadOutcome = slam_.loadMapFromFile(request->file_path);
  if (!loadOutcome.has_value()) {
    response->message = "Failed to load map from '" + request->file_path + "'.";
    response->success = false;
    response->file_error = serialize(loadOutcome.error());
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }

  response->success = true;
  response->message = "Map loaded successfully from '" + request->file_path + "'.";
  response->file_error.code = file_handling_ros2_msgs::msg::FileErrorDescriptor::OK;
  response->file_error.details = "";
  logging::log(logging::EventSeverity::kInfo, response->message);

  // Publish and latch the newly loaded map even when no subscriber is currently connected.
  publishMap();
  publishGeodeticAnchor();
}

void SlamNode::saveMapToFileServiceCallback(const std::shared_ptr<file_handling_ros2_msgs::srv::SaveFile::Request> request,
                                            std::shared_ptr<file_handling_ros2_msgs::srv::SaveFile::Response> response) {
  const auto saveOutcome = slam_.saveMapToFile(request->file_path);
  if (!saveOutcome.has_value()) {
    response->success = false;
    response->file_error = serialize(saveOutcome.error());
    response->message = "Failed to save map to '" + request->file_path + "'.";
    logging::log(logging::EventSeverity::kError, response->message);
    return;
  }

  response->success = true;
  response->message = "Map saved successfully to '" + request->file_path + "'.";
  response->file_error.code = file_handling_ros2_msgs::msg::FileErrorDescriptor::OK;
  response->file_error.details = "";
  logging::log(logging::EventSeverity::kInfo, response->message);
}

void SlamNode::resetServiceCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                    std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
  slam_.reset();
  response->success = true;
  response->message = "SLAM reset successfully.";
  logging::log(logging::EventSeverity::kInfo, response->message);
}

void SlamNode::publishMapServiceCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                         std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
  publishMap();
  response->success = true;
  response->message = "Map published successfully.";
  logging::log(logging::EventSeverity::kInfo, response->message);
}

void SlamNode::getGeodeticAnchorServiceCallback(const std::shared_ptr<slam_ros2_msgs::srv::GetGeodeticAnchor::Request> request,
                                                std::shared_ptr<slam_ros2_msgs::srv::GetGeodeticAnchor::Response> response) {
  const auto& map = slam_.state().accessMap();
  const auto& geodeticAnchor = map.geodeticAnchor();
  if (!geodeticAnchor.has_value()) {
    response->success = false;
    response->message = "Geodetic anchor is unavailable.";
    return;
  }

  response->success = true;
  response->message = "Geodetic anchor returned successfully.";
  response->geodetic_anchor = serialize(geodeticAnchor.value());
  logging::log(logging::EventSeverity::kInfo, response->message);
}

void SlamNode::setGeodeticAnchorServiceCallback(const std::shared_ptr<slam_ros2_msgs::srv::SetGeodeticAnchor::Request> request,
                                                std::shared_ptr<slam_ros2_msgs::srv::SetGeodeticAnchor::Response> response) {
  const auto geodeticAnchor = deserialize(request->geodetic_anchor);
  if (!geodeticAnchor.has_value()) {
    response->success = false;
    response->message = "Invalid geodetic_anchor.";
    return;
  }
  slam_.state().accessMap().setGeodeticAnchor(geodeticAnchor.value());
  response->success = true;
  response->message = "Geodetic anchor set successfully.";
  logging::log(logging::EventSeverity::kInfo, response->message);
  publishGeodeticAnchor();
}

void SlamNode::relocalizeServiceCallback(const std::shared_ptr<slam_ros2_msgs::srv::WorkflowRelocalize::Request> request,
                                         std::shared_ptr<slam_ros2_msgs::srv::WorkflowRelocalize::Response> response) {
  const auto* lidarTransport = tryGetRos2TransportConfig(parameters_.sensors_.lidar_->transport_);
  if (lidarTransport == nullptr) {
    response->success = false;
    response->message = "Failed to relocalize: invalid lidar transport configuration.";
    return;
  }

  const auto coordinateFrames = slam::CoordinateFramesManager::instance().coordinateFrames();
  const auto waitForPointCloudFn = generateLambdaForPointCloudRetrieval(this->shared_from_this(), lidarTransport->topic_, coordinateFrames,
                                                                        parameters_.waitForMessageTimeout_);
  if (!waitForPointCloudFn.has_value()) {
    response->success = false;
    response->message = waitForPointCloudFn.error();
    return;
  }

  const auto retrieveInitialGuessFn =
      generateLambdaForInitialGuessRetrieval(*request, this->shared_from_this(), coordinateFrames, parameters_.waitForMessageTimeout_);
  if (!retrieveInitialGuessFn.has_value()) {
    response->success = false;
    response->message = retrieveInitialGuessFn.error();
    return;
  }
  const auto relocalizeResult = slam_.relocalize(waitForPointCloudFn.value(), retrieveInitialGuessFn.value());

  // Publish results
  if (relocalizationRegisteredPathPublisher_->get_subscription_count() > 0) {
    relocalizationRegisteredPathPublisher_->publish(convertToNavMsgsPath(relocalizeResult.registeredTrajectory_));
  }
  if (relocalizationInitialGuessesPathPublisher_->get_subscription_count() > 0) {
    relocalizationInitialGuessesPathPublisher_->publish(convertToNavMsgsPath(relocalizeResult.initialGuessesTrajectory_));
  }

  if (relocalizeResult.quality_ != slam::behavior::LocalizationQuality::kOk) {
    response->success = false;
    response->message = relocalizeResult.statusMessage_;
    return;
  }
  if (relocalizeResult.acceptedInitialGuess_TrajP_map_robot_.has_value()) {
    initialGuessPublisher_->publish(convertToGeometryMsgsPoseStamped(relocalizeResult.acceptedInitialGuess_TrajP_map_robot_.value()));
  }

  response->success = true;
  response->message = relocalizeResult.statusMessage_;
}

void SlamNode::publishState(const slam::SlamManager::ProcessPointCloudResult& processResult) {
  auto& state = slam_.state();
  const auto latestTrajPointOptional = state.accessTrajectory().fetchLatest();
  if (!latestTrajPointOptional.has_value()) {
    logging::log(logging::EventSeverity::kDebug, "No trajectory point available for publishing.");
    return;
  }
  const auto& latestTrajPoint = latestTrajPointOptional.value();
  const slam::TransformSe3 T_map_robot{TrajPoint::convertToTransformSe3(latestTrajPoint)};

  if (processResult.pointCloudFilteringResult_.has_value()) {
    const auto& pointCloudFilteringResult = processResult.pointCloudFilteringResult_.value();
    publishPointCloud(pointCloudFilteringResult);
    if (pointCloudFilteringResult.filteredPointCloud_.has_value()) {
      publishRegisteredPointCloud(pointCloudFilteringResult.filteredPointCloud_.value(), T_map_robot);
    }
  }
  publishMapAttributes(state, latestTrajPoint.stamp_);
  publishTrajectory(state, latestTrajPoint);
  if (processResult.localizationResult_.has_value()) {
    publishLocalizationTrajectoryPoints(processResult.localizationResult_.value());
  }
  publishExecutionStage(processResult);
  publishLocalizationQuality(processResult);
}

void SlamNode::publishPointCloud(const slam::behavior::PointCloudInertialLocalizer::PointCloudFilterResult& pointCloudFilteringResult) {
  if (pointCloudFilteringResult.deskewedPointCloud_.has_value() && deskewedPointCloudPublisher_->get_subscription_count() > 0) {
    deskewedPointCloudPublisher_->publish(serialize(pointCloudFilteringResult.deskewedPointCloud_.value()));
  }

  if (pointCloudFilteringResult.pointCloudDeskewingTrajectory_.has_value() &&
      pointCloudDeskewingPathPublisher_->get_subscription_count() > 0) {
    pointCloudDeskewingPathPublisher_->publish(convertToNavMsgsPath(pointCloudFilteringResult.pointCloudDeskewingTrajectory_.value()));
  }

  if (pointCloudFilteringResult.filteredPointCloud_.has_value() && filteredPointCloudPublisher_->get_subscription_count() > 0) {
    filteredPointCloudPublisher_->publish(serialize(pointCloudFilteringResult.filteredPointCloud_.value()));
  }
}

void SlamNode::publishRegisteredPointCloud(const PointCloudStamped& filteredPointCloud, const slam::TransformSe3& T_map_robot) {
  if (registeredPointCloudPublisher_->get_subscription_count() == 0) {
    return;
  }

  const std::string& baseFrameId{slam::CoordinateFramesManager::instance().coordinateFrames().baseFrameId_};
  PointCloudStamped pointCloudInMapFrame{filteredPointCloud};
  const auto T_base_sensor = slam::CoordinateFramesManager::instance().lookupStaticTransform(baseFrameId, pointCloudInMapFrame.frameId_);
  if (!T_base_sensor.has_value()) {
    logging::log(logging::EventSeverity::kDebug,
                 "Publishing registered point cloud: Failed to lookup static transform between base and sensor frames.");
    return;
  }

  if (!pointCloudInMapFrame.multiplyOnTheLeft(T_base_sensor.value())) {
    logging::log(logging::EventSeverity::kWarning, "Publishing registered point cloud: Failed to transform point cloud to base frame.");
    return;
  }

  if (!pointCloudInMapFrame.multiplyOnTheLeft(T_map_robot)) {
    logging::log(logging::EventSeverity::kWarning, "Publishing registered point cloud: Failed to transform point cloud to map frame.");
    return;
  }

  registeredPointCloudPublisher_->publish(serialize(pointCloudInMapFrame));
}

void SlamNode::publishMap() {
  auto& state = slam_.state();
  publishMapPointCloud();

  const auto latestTrajPoint = state.accessTrajectory().fetchLatest();
  const auto stamp = latestTrajPoint.has_value() ? latestTrajPoint->stamp_ : logging::Clock::now();
  publishMapAttributes(state, stamp);
}

void SlamNode::publishMapPointCloud() {
  PointCloudStamped mapPointCloud{slam_.state().accessMap().renderAllPoints()};
  mapPointCloudPublisher_->publish(serialize(mapPointCloud));
}

void SlamNode::publishMapAttributes(slam::State& state, const slam::TimePoint& stamp) {
  publishMapOriginPose();

  if (mapAabbPublisher_->get_subscription_count() > 0 && state.accessMap().voxels().occupiedAabb_.has_value()) {
    mapAabbPublisher_->publish(buildMapAabbMarker(state.accessMap().voxels().occupiedAabb_.value(), stamp));
  }
}

// TODO filling the message is quite verbose
void SlamNode::publishMapOriginPose() {
  geometry_msgs::msg::PoseStamped mapOriginPose;
  mapOriginPose.header.stamp = this->now();
  mapOriginPose.header.frame_id = slam::CoordinateFramesManager::instance().coordinateFrames().mapFrameId_;
  mapOriginPose.pose.orientation.w = 1.0;
  mapOriginPosePublisher_->publish(mapOriginPose);
}

void SlamNode::publishTrajectory(slam::State& state, const TrajPoint& latestTrajPoint) {
  if (T_map_robot_publisher_->get_subscription_count() > 0) {
    T_map_robot_publisher_->publish(convertToGeometryMsgsPoseStamped(latestTrajPoint));
  }

  if (TrajPoint_map_robotPublisher_->get_subscription_count() > 0) {
    TrajPoint_map_robotPublisher_->publish(serialize(latestTrajPoint));
  }

  if (T_enu_robotPathPublisher_->get_subscription_count() > 0) {
    T_enu_robotPathPublisher_->publish(convertToNavMsgsPath(state.accessTrajectory()));
  }
}

// TODO we shouldn't need to pass the latest traj point or state here
void SlamNode::publishExecutionStage(const slam::SlamManager::ProcessPointCloudResult& processResult) {
  if (executionStagePublisher_->get_subscription_count() == 0) {
    return;
  }

  slam_ros2_msgs::msg::ExecutionStageStamped executionStageMsg;
  executionStageMsg.stamp = serialize(processResult.stamp_);
  executionStageMsg.data = serialize(processResult.executionStage_);
  executionStagePublisher_->publish(executionStageMsg);
}

// TODO we shouldn't need to pass the latest traj point or state here
void SlamNode::publishLocalizationQuality(const slam::SlamManager::ProcessPointCloudResult& processResult) {
  if (localizationQualityPublisher_->get_subscription_count() == 0 || !processResult.localizationResult_.has_value()) {
    return;
  }

  const auto& localizationResult = processResult.localizationResult_.value();
  slam_ros2_msgs::msg::LocalizationQualityStamped localizationQualityMsg;
  localizationQualityMsg.stamp = serialize(processResult.stamp_);
  localizationQualityMsg.data = serialize(localizationResult.quality_);
  localizationQualityPublisher_->publish(localizationQualityMsg);
}

void SlamNode::publishLocalizationTrajectoryPoints(const slam::behavior::LocalizationResult& localizationResult) {
  if (localizationResult.prev_TrajP_map_robot_.has_value() && prev_TrajPoint_map_robotPublisher_->get_subscription_count() > 0) {
    prev_TrajPoint_map_robotPublisher_->publish(serialize(localizationResult.prev_TrajP_map_robot_.value()));
  }
  if (localizationResult.propagated_TrajP_map_robot_.has_value() &&
      propagated_TrajPoint_map_robotPublisher_->get_subscription_count() > 0) {
    propagated_TrajPoint_map_robotPublisher_->publish(serialize(localizationResult.propagated_TrajP_map_robot_.value()));
  }
  if (localizationResult.registered_TrajP_map_robot_.has_value() &&
      registered_TrajPoint_map_robotPublisher_->get_subscription_count() > 0) {
    registered_TrajPoint_map_robotPublisher_->publish(serialize(localizationResult.registered_TrajP_map_robot_.value()));
  }
}

void SlamNode::publishStatusDescriptorsTimerCallback() {
  // TODO we re-publish status descriptors on every point cloud, because the logic for switching operation modes is currently only triggered
  // by a service call. Furthermore, when replaying data, it's likely that the first operation mode message will publish with a timestamp of
  // zero.
  publishOperationMode();

  publishMapIoStatus();
}

void SlamNode::publishOperationMode() {
  if (operationModePublisher_->get_subscription_count() == 0) {
    return;
  }

  slam_ros2_msgs::msg::OperationModeStamped operationModeMsg;
  operationModeMsg.stamp = this->now();
  operationModeMsg.data = serialize(slam_.operationMode());
  operationModePublisher_->publish(operationModeMsg);
}

void SlamNode::publishGeodeticAnchor() {
  if (geodeticAnchorPublisher_->get_subscription_count() == 0) {
    return;
  }

  slam_ros2_msgs::msg::GeodeticAnchorStamped geodeticAnchorStampedMsg;
  geodeticAnchorStampedMsg.stamp = this->now();

  const auto& geodeticAnchor = slam_.state().accessMap().geodeticAnchor();
  if (geodeticAnchor.has_value()) {
    geodeticAnchorStampedMsg.geodetic_anchor.push_back(serialize(geodeticAnchor.value()));
  }
  geodeticAnchorPublisher_->publish(geodeticAnchorStampedMsg);
}

void SlamNode::publishMapIoStatus() {
  if (mapIoStatusPublisher_->get_subscription_count() == 0) {
    return;
  }

  slam_ros2_msgs::msg::MapIoStatusStamped mapIoStatusMsg;
  mapIoStatusMsg.stamp = this->now();
  mapIoStatusMsg.data = serialize(slam_.mapIoStatus());
  mapIoStatusPublisher_->publish(mapIoStatusMsg);
}

}  // namespace spatial_atlas::slam::ros2
