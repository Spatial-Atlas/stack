#include "slam_ros2/TrajectoryFusionNode.hpp"

#include <chrono>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

#include <gps_msgs/msg/gps_status.hpp>
#include <logging/EventSink.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>

#include <slam/kinematics/CoordinateFramesManager.hpp>

#include "slam_ros2/utilities/Ros2EventSinkBackend.hpp"
#include "slam_ros2/utilities/coordinate_frames_backend.hpp"
#include "slam_ros2/utilities/deserialization.hpp"
#include "slam_ros2/utilities/serialization.hpp"
#include "slam_ros2/utilities/slam_config_utils.hpp"

namespace spatial_atlas::slam::ros2 {

TrajectoryFusionNode::TrajectoryFusionNode(const std::string& nodeName, const rclcpp::NodeOptions& options)
    : rclcpp::Node(nodeName, options),
      tfBuffer_(std::make_unique<tf2_ros::Buffer>(this->get_clock())),
      tfListener_(std::make_unique<tf2_ros::TransformListener>(*tfBuffer_)) {
}

bool TrajectoryFusionNode::readParameters() {
  if (!configureEventSink(*this)) {
    logging::log(logging::EventSeverity::kError, "Failed to configure event sink.");
    return false;
  }
  if (!configureCoordinateFramesManager(*this, *tfBuffer_)) {
    logging::log(logging::EventSeverity::kError, "Failed to configure coordinate frame manager.");
    return false;
  }

  auto sensorsConfiguration = loadSensorsConfiguration(*this, "sensors", SensorMask::kImu | SensorMask::kGnss);
  if (!sensorsConfiguration.has_value()) {
    logging::log(logging::EventSeverity::kError, "Failed to load required IMU and GNSS configuration for trajectory fusion.");
    return false;
  }
  auto trajectoryEstimatorParameters = readTrajectoryEstimatorFactorGraphsParameters(*this);
  if (!trajectoryEstimatorParameters.has_value()) {
    logging::log(logging::EventSeverity::kError, "Failed to read trajectory_estimator_factor_graphs parameters.");
    return false;
  }
  trajectoryEstimatorParameters->gravityDirection_ = sensorsConfiguration->imu_->gravityDirection_;
  trajectoryEstimatorParameters->gravityMagnitude_ = sensorsConfiguration->imu_->gravityMagnitude_;
  auto dualGnssAlignerParameters = readDualGnssAlignerParameters(*this);
  if (!dualGnssAlignerParameters.has_value()) {
    logging::log(logging::EventSeverity::kError, "Failed to read dual_gnss_aligner parameters.");
    return false;
  }
  auto trajectoryFusionParameters = readTrajectoryFusionParameters(*this);
  if (!trajectoryFusionParameters.has_value()) {
    logging::log(logging::EventSeverity::kError, "Failed to read trajectory_fusion parameters.");
    return false;
  }
  this->declare_parameter<int>("trajectory.max_size", 50);
  const int trajectoryMaxSize = this->get_parameter("trajectory.max_size").as_int();
  if (trajectoryMaxSize <= 0) {
    logging::log(logging::EventSeverity::kError, "Invalid parameter 'trajectory.max_size': value must be > 0.");
    return false;
  }

  const auto& sensors = sensorsConfiguration.value();
  if (!sensors.gnss_.has_value()) {
    logging::log(logging::EventSeverity::kError, "TrajectoryFusion requires GNSS configuration.");
    return false;
  }
  const auto& gnssSetup = sensors.gnss_.value();
  if (gnssSetup.mode_ != slam::sensors::GnssConfig::Mode::kDual) {
    logging::log(logging::EventSeverity::kError, "TrajectoryFusion only supports sensors.gnss.mode='dual'.");
    return false;
  }
  if (!gnssSetup.dualBaselineAxis_.has_value()) {
    logging::log(logging::EventSeverity::kError, "Invalid or missing parameter sensors.gnss.dual_baseline_axis for dual GNSS mode.");
    return false;
  }

  const auto coordinateFrames = slam::CoordinateFramesManager::instance().coordinateFrames();
  if (coordinateFrames.gnss1FrameId_.empty() || coordinateFrames.gnss2FrameId_.empty() || coordinateFrames.enuFrameId_.empty() ||
      coordinateFrames.utmFrameId_.empty()) {
    logging::log(logging::EventSeverity::kError,
                 "TrajectoryFusion requires configured GNSS frames: coordinate_frames.robot.gnss1, coordinate_frames.robot.gnss2, "
                 "coordinate_frames.inertial.enu and coordinate_frames.inertial.utm.");
    return false;
  }

  const auto* gnss1Transport = tryFindGnssRos2TransportConfig(gnssSetup, "gnss1");
  if (gnss1Transport == nullptr) {
    logging::log(logging::EventSeverity::kError, "Dual-GNSS mode requires sensors.gnss.transport.gnss1_topic.");
    return false;
  }
  const auto* gnss2Transport = tryFindGnssRos2TransportConfig(gnssSetup, "gnss2");
  if (gnss2Transport == nullptr) {
    logging::log(logging::EventSeverity::kError, "Dual-GNSS mode requires sensors.gnss.transport.gnss2_topic.");
    return false;
  }
  if (gnss1Transport->type_ != gnss2Transport->type_) {
    logging::log(logging::EventSeverity::kError,
                 "sensors.gnss.transport.gnss1_topic and sensors.gnss.transport.gnss2_topic must have the same msg_type "
                 "when using exact-time synchronization.");
    return false;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  if (!fuser_.configure(std::move(trajectoryFusionParameters.value()), std::move(sensorsConfiguration.value()),
                        std::move(trajectoryEstimatorParameters.value()), std::move(dualGnssAlignerParameters.value()),
                        static_cast<std::size_t>(trajectoryMaxSize))) {
    logging::log(logging::EventSeverity::kError, "Failed to configure TrajectoryFusion.");
    return false;
  }

  const auto& configuredSensors = fuser_.sensorsConfiguration();
  const auto* configuredImuTransport = tryGetRos2TransportConfig(configuredSensors.imu_->transport_);
  if (configuredImuTransport == nullptr) {
    logging::log(logging::EventSeverity::kError, "Failed to parse configured sensors.imu transport.");
    return false;
  }
  std::string configuredSensorsLogMessage = "Configured TrajectoryFusionNode with sensors.imu {topic='" + configuredImuTransport->topic_ +
                                            "', type='" + configuredImuTransport->type_ + "'}";
  const auto& configuredGnssSetup = configuredSensors.gnss_.value();
  const auto* configuredGnss1Transport = tryFindGnssRos2TransportConfig(configuredGnssSetup, "gnss1");
  const auto* configuredGnss2Transport = tryFindGnssRos2TransportConfig(configuredGnssSetup, "gnss2");
  if (configuredGnss1Transport == nullptr || configuredGnss2Transport == nullptr) {
    logging::log(logging::EventSeverity::kError, "Failed to parse configured sensors.gnss transport.");
    return false;
  }
  configuredSensorsLogMessage += ", sensors.gnss.mode='" + slam::sensors::convertToString(configuredGnssSetup.mode_) + "'";
  configuredSensorsLogMessage +=
      ", sensors.gnss.dual_baseline_axis='" + slam::sensors::convertToString(configuredGnssSetup.dualBaselineAxis_.value()) + "'";
  configuredSensorsLogMessage +=
      ", sensors.gnss.transport.gnss1 {topic='" + configuredGnss1Transport->topic_ + "', type='" + configuredGnss1Transport->type_ + "'}";
  configuredSensorsLogMessage +=
      ", sensors.gnss.transport.gnss2 {topic='" + configuredGnss2Transport->topic_ + "', type='" + configuredGnss2Transport->type_ + "'}";
  configuredSensorsLogMessage += ".";
  logging::log(logging::EventSeverity::kDebug, configuredSensorsLogMessage);
  return true;
}

void TrajectoryFusionNode::initPublishers() {
  rclcpp::QoS qos(1);
  qos.best_effort();
  qos.transient_local();

  const std::string nodeName{this->get_name()};
  T_enu_robotPosePublisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(nodeName + "/trajectory/T_enu_robot", qos);
  TrajPoint_enu_robotPublisher_ =
      this->create_publisher<kinematics_ros2_msgs::msg::TrajPoint>(nodeName + "/trajectory/TrajPoint_enu_robot", qos);
  T_enu_robotPathPublisher_ = this->create_publisher<nav_msgs::msg::Path>(nodeName + "/trajectory/path_T_enu_robot", qos);
  rawEnuGnss1PosePublisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(nodeName + "/sensor/gnss1/T_enu_robot", qos);
  rawEnuGnss2PosePublisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(nodeName + "/sensor/gnss2/T_enu_robot", qos);
  rawEnuGnss1PathPublisher_ = this->create_publisher<nav_msgs::msg::Path>(nodeName + "/sensor/gnss1/path_T_enu_gnss1_raw", qos);
  rawEnuGnss2PathPublisher_ = this->create_publisher<nav_msgs::msg::Path>(nodeName + "/sensor/gnss2/path_T_enu_gnss2_raw", qos);
  T_utm_robotPosePublisher_ = this->create_publisher<geodetic_ros2_msgs::msg::UtmPoseStamped>(nodeName + "/trajectory/T_utm_robot", qos);
  T_lla_robotPublisher_ = this->create_publisher<sensor_msgs::msg::NavSatFix>(nodeName + "/trajectory/T_lla_robot", qos);
  T_enu_mapPosePublisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(nodeName + "/trajectory/T_enu_map", qos);
  geodeticMetadataPublisher_ =
      this->create_publisher<geodetic_ros2_msgs::msg::GeodeticFrameMetadata>(nodeName + std::string("/geodesy/metadata"), qos);

  rclcpp::QoS modeQos(1);
  modeQos.best_effort();
  modeQos.transient_local();

  fusionAnchoringModePublisher_ =
      this->create_publisher<slam_ros2_msgs::msg::FusionAnchoringModeStamped>(nodeName + "/fusion_anchoring_mode", modeQos);
  fusionMasterPublisher_ = this->create_publisher<slam_ros2_msgs::msg::FusionMasterStamped>(nodeName + "/fusion_master", qos);
  operationModePublisher_ = this->create_publisher<slam_ros2_msgs::msg::GenericOperationModeStamped>(nodeName + "/operation_mode", modeQos);

  const auto statusDescriptorsPublishPeriod = std::chrono::duration<double>(0.05);
  statusDescriptorsPublishTimer_ =
      this->create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(statusDescriptorsPublishPeriod),
                              std::bind(&TrajectoryFusionNode::publishStatusDescriptorsTimerCallback, this));
}

void TrajectoryFusionNode::initServices() {
  getGeodeticAnchorService_ = this->create_service<slam_ros2_msgs::srv::GetGeodeticAnchor>(
      "/" + std::string(this->get_name()) + "/get_geodetic_anchor",
      std::bind(&TrajectoryFusionNode::getGeodeticAnchorServiceCallback, this, std::placeholders::_1, std::placeholders::_2));
  setGeodeticAnchorService_ = this->create_service<slam_ros2_msgs::srv::SetGeodeticAnchor>(
      "/" + std::string(this->get_name()) + "/set_geodetic_anchor",
      std::bind(&TrajectoryFusionNode::setGeodeticAnchorServiceCallback, this, std::placeholders::_1, std::placeholders::_2));
  switchFusionAnchoringModeService_ = this->create_service<slam_ros2_msgs::srv::SwitchFusionAnchoringMode>(
      "/" + std::string(this->get_name()) + "/switch_fusion_anchoring_mode",
      std::bind(&TrajectoryFusionNode::switchFusionAnchoringModeServiceCallback, this, std::placeholders::_1, std::placeholders::_2));
  switchOperationModeService_ = this->create_service<slam_ros2_msgs::srv::SwitchGenericOperationMode>(
      "/" + std::string(this->get_name()) + "/switch_operation_mode",
      std::bind(&TrajectoryFusionNode::switchOperationModeServiceCallback, this, std::placeholders::_1, std::placeholders::_2));
  resetService_ = this->create_service<std_srvs::srv::Trigger>(
      "/" + std::string(this->get_name()) + "/reset",
      std::bind(&TrajectoryFusionNode::resetServiceCallback, this, std::placeholders::_1, std::placeholders::_2));
}

void TrajectoryFusionNode::initSubscribers() {
  rclcpp::QoS sensorQos(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_sensor_data));
  sensorQos.best_effort();
  sensorQos.durability_volatile();
  sensorQos.keep_last(1);

  const auto& sensors = fuser_.sensorsConfiguration();
  if (!sensors.imu_.has_value()) {
    logging::log(logging::EventSeverity::kError, "TrajectoryFusion is missing IMU sensor configuration.");
    return;
  }

  // IMU
  const auto* imuTransport = tryGetRos2TransportConfig(sensors.imu_->transport_);
  if (imuTransport == nullptr) {
    logging::log(logging::EventSeverity::kError, "Failed to parse configured sensors.imu transport.");
    return;
  }

  imuSubscriber_ = this->create_subscription<sensor_msgs::msg::Imu>(
      imuTransport->topic_, sensorQos, [this](const sensor_msgs::msg::Imu::SharedPtr msg) { ingestImuMsg(*msg); });

  // SLAM
  slam_TrajPoint_map_robotSubscriber_ = this->create_subscription<kinematics_ros2_msgs::msg::TrajPoint>(
      "/slam/trajectory/TrajPoint_map_robot", sensorQos,
      [this](const kinematics_ros2_msgs::msg::TrajPoint::SharedPtr msg) { ingestSlamTrajPoint_map_robotMsg(*msg); });

  const auto* gnss1Transport = tryFindGnssRos2TransportConfig(sensors.gnss_.value(), "gnss1");
  const auto* gnss2Transport = tryFindGnssRos2TransportConfig(sensors.gnss_.value(), "gnss2");
  if (gnss1Transport == nullptr || gnss2Transport == nullptr) {
    logging::log(logging::EventSeverity::kError, "Failed to parse configured sensors.gnss transport for dual-GNSS synchronization.");
    return;
  }

  const auto gnssQosProfile = sensorQos.get_rmw_qos_profile();
  if (isNavSatFixTopicType(gnss1Transport->type_)) {
    logging::log(logging::EventSeverity::kWarning,
                 "Configured GNSS message type is NavSatFix. Current fix filtering accepts STATUS_GBAS_FIX, "
                 "but NavSatFix does not encode RTK float/fix quality. Prefer gps_msgs/GPSFix for explicit RTK quality-aware processing.");
    gnss1NavSatFixSubscriber_.subscribe(this, gnss1Transport->topic_, gnssQosProfile);
    gnss2NavSatFixSubscriber_.subscribe(this, gnss2Transport->topic_, gnssQosProfile);
    // TODO figure out if 10 is OK or too much?
    navSatFixSynchronizer_ = std::make_unique<message_filters::Synchronizer<NavSatFixSyncPolicy>>(
        NavSatFixSyncPolicy(10), gnss1NavSatFixSubscriber_, gnss2NavSatFixSubscriber_);
    navSatFixSynchronizer_->registerCallback(
        std::bind(&TrajectoryFusionNode::synchronizedGnssNavSatFixCallback, this, std::placeholders::_1, std::placeholders::_2));
  } else if (isGpsFixTopicType(gnss1Transport->type_)) {
    gnss1GpsFixSubscriber_.subscribe(this, gnss1Transport->topic_, gnssQosProfile);
    gnss2GpsFixSubscriber_.subscribe(this, gnss2Transport->topic_, gnssQosProfile);
    gpsFixSynchronizer_ = std::make_unique<message_filters::Synchronizer<GpsFixSyncPolicy>>(GpsFixSyncPolicy(10), gnss1GpsFixSubscriber_,
                                                                                            gnss2GpsFixSubscriber_);
    gpsFixSynchronizer_->registerCallback(
        std::bind(&TrajectoryFusionNode::synchronizedGnssGpsFixCallback, this, std::placeholders::_1, std::placeholders::_2));
  } else {
    logging::log(logging::EventSeverity::kError,
                 "Unsupported GNSS message type for synchronized subscription: '" + gnss1Transport->type_ + "'.");
    return;
  }
}

void TrajectoryFusionNode::shutdownSubscribers() {
  imuSubscriber_.reset();
  slam_TrajPoint_map_robotSubscriber_.reset();
  gnss1NavSatFixSubscriber_.unsubscribe();
  gnss2NavSatFixSubscriber_.unsubscribe();
  gnss1GpsFixSubscriber_.unsubscribe();
  gnss2GpsFixSubscriber_.unsubscribe();
  navSatFixSynchronizer_.reset();
  gpsFixSynchronizer_.reset();
}

void TrajectoryFusionNode::ingestSynchronizedGnssNavSatFixMsgs(const sensor_msgs::msg::NavSatFix& gnss1Msg,
                                                               const sensor_msgs::msg::NavSatFix& gnss2Msg) {
  logging::ScopedEventSinkContext eventSinkContext(logging::EventSink::instance(), this->get_name());
  if (gnss1Msg.status.status == sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX ||
      gnss2Msg.status.status == sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX) {
    logging::log(logging::EventSeverity::kWarning, "One synchronized NavSatFix measurement has no fix. Skipping dual-GNSS update.");
    return;
  }

  const auto gnss1Measurement = deserialize(gnss1Msg);
  const auto gnss2Measurement = deserialize(gnss2Msg);
  if (!gnss1Measurement.has_value() || !gnss2Measurement.has_value()) {
    logging::log(logging::EventSeverity::kWarning, "Failed to convert synchronized NavSatFix measurements to GnssLlaStamped.");
    return;
  }
  processDualGnssMeasurement(gnss1Measurement.value(), gnss2Measurement.value());
}

void TrajectoryFusionNode::ingestSynchronizedGnssGpsFixMsgs(const gps_msgs::msg::GPSFix& gnss1Msg, const gps_msgs::msg::GPSFix& gnss2Msg) {
  logging::ScopedEventSinkContext eventSinkContext(logging::EventSink::instance(), this->get_name());
  if (gnss1Msg.status.status == gps_msgs::msg::GPSStatus::STATUS_NO_FIX ||
      gnss2Msg.status.status == gps_msgs::msg::GPSStatus::STATUS_NO_FIX) {
    logging::log(logging::EventSeverity::kWarning, "One synchronized GPSFix measurement has no fix. Skipping dual-GNSS update.");
    return;
  }

  const auto gnss1Measurement = deserialize(gnss1Msg);
  const auto gnss2Measurement = deserialize(gnss2Msg);
  if (!gnss1Measurement.has_value() || !gnss2Measurement.has_value()) {
    logging::log(logging::EventSeverity::kWarning, "Failed to convert synchronized GPSFix measurements to GnssLlaStamped.");
    return;
  }
  processDualGnssMeasurement(gnss1Measurement.value(), gnss2Measurement.value());
}

void TrajectoryFusionNode::synchronizedGnssNavSatFixCallback(const sensor_msgs::msg::NavSatFix::ConstSharedPtr& gnss1Msg,
                                                             const sensor_msgs::msg::NavSatFix::ConstSharedPtr& gnss2Msg) {
  ingestSynchronizedGnssNavSatFixMsgs(*gnss1Msg, *gnss2Msg);
}

void TrajectoryFusionNode::synchronizedGnssGpsFixCallback(const gps_msgs::msg::GPSFix::ConstSharedPtr& gnss1Msg,
                                                          const gps_msgs::msg::GPSFix::ConstSharedPtr& gnss2Msg) {
  ingestSynchronizedGnssGpsFixMsgs(*gnss1Msg, *gnss2Msg);
}

void TrajectoryFusionNode::processDualGnssMeasurement(const slam::GnssLlaStamped& gnss1Measurement,
                                                      const slam::GnssLlaStamped& gnss2Measurement) {
  std::lock_guard<std::mutex> lock(mutex_);

  // Process data
  const auto estimateResult = fuser_.processDualGnssMeasurement(gnss1Measurement, gnss2Measurement);

  // Publish results
  if (estimateResult.rawMeasurement_T_enu_gnss1_.has_value()) {
    publishRawEnuGnss1Pose(estimateResult.rawMeasurement_T_enu_gnss1_.value());
    publishRawEnuGnss1Path(estimateResult.rawMeasurement_T_enu_gnss1_.value());
  }
  if (estimateResult.rawMeasurement_T_enu_gnss2_.has_value()) {
    publishRawEnuGnss2Pose(estimateResult.rawMeasurement_T_enu_gnss2_.value());
    publishRawEnuGnss2Path(estimateResult.rawMeasurement_T_enu_gnss2_.value());
  }

  const auto geodeticAnchor = fuser_.geodeticAnchor();
  if (geodeticAnchor.has_value()) {
    publishGeodeticMetadata(geodeticAnchor->geodeticFrameMetadata_);
  }

  if (estimateResult.TrajPoint_enu_base_.has_value() && geodeticAnchor.has_value()) {
    const slam::TransformSe3 T_enu_robot{TrajPoint::convertToTransformSe3(estimateResult.TrajPoint_enu_base_.value())};
    publish_T_enu_robotPose(T_enu_robot, estimateResult.TrajPoint_enu_base_->stamp_, geodeticAnchor->geodeticFrameMetadata_);
  }

  logging::EventSink::instance().flush("active_estimation");
}

void TrajectoryFusionNode::ingestImuMsg(const sensor_msgs::msg::Imu& msg) {
  logging::ScopedEventSinkContext eventSinkContext(logging::EventSink::instance(), this->get_name());
  auto imuMeasurement = deserialize(msg);
  if (!imuMeasurement.has_value()) {
    logging::log(logging::EventSeverity::kWarning, "Failed to deserialize IMU message.");
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  if (!fuser_.processImuMeasurement(std::move(imuMeasurement.value()))) {
    logging::log(logging::EventSeverity::kWarning, "Failed to process IMU message.");
  }
  logging::EventSink::instance().flush("active_estimation");
}

void TrajectoryFusionNode::ingestSlamTrajPoint_map_robotMsg(const kinematics_ros2_msgs::msg::TrajPoint& msg) {
  logging::ScopedEventSinkContext eventSinkContext(logging::EventSink::instance(), this->get_name());
  const auto slamTrajPoint_map_robot = deserialize(msg);
  if (!slamTrajPoint_map_robot.has_value()) {
    logging::log(logging::EventSeverity::kWarning, "Received invalid SLAM TrajPoint_map_robot. Ignoring measurement.");
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  // TODO transform should be estimated after fusion of GNSS
  const auto T_enu_map = fuser_.estimate_T_enu_mapTransform(slamTrajPoint_map_robot.value());
  if (T_enu_map.has_value()) {
    publish_T_enu_mapPose(T_enu_map.value(), slamTrajPoint_map_robot->stamp_);
  }

  const auto estimateResult = fuser_.processSlamTrajPoint_map_robot(slamTrajPoint_map_robot.value());
  if (!estimateResult.success_) {
    logging::log(logging::EventSeverity::kDebug, "Skipped processing SLAM TrajPoint_map_robot into TrajPoint_enu_robot for fusion.");
    return;
  }

  // Publish values
  const auto geodeticAnchor = fuser_.geodeticAnchor();
  if (geodeticAnchor.has_value()) {
    if (estimateResult.TrajPoint_enu_base_.has_value()) {
      const slam::TransformSe3 T_enu_robot{TrajPoint::convertToTransformSe3(estimateResult.TrajPoint_enu_base_.value())};
      publish_T_enu_robotPose(T_enu_robot, estimateResult.TrajPoint_enu_base_->stamp_, geodeticAnchor->geodeticFrameMetadata_);
    }
  }

  logging::EventSink::instance().flush("active_estimation");
}

void TrajectoryFusionNode::publishStatusDescriptorsTimerCallback() {
  publishFusionAnchoringMode();
  publishFusionMaster();
  publishOperationMode();
}

void TrajectoryFusionNode::publishFusionAnchoringMode() {
  if (fusionAnchoringModePublisher_->get_subscription_count() == 0) {
    return;
  }

  slam_ros2_msgs::msg::FusionAnchoringModeStamped modeMsg;
  modeMsg.stamp = this->now();
  modeMsg.data = serialize(fuser_.fusionAnchoringMode());
  fusionAnchoringModePublisher_->publish(modeMsg);
}

void TrajectoryFusionNode::publishFusionMaster() {
  if (fusionMasterPublisher_->get_subscription_count() == 0) {
    return;
  }

  slam_ros2_msgs::msg::FusionMasterStamped fusionMasterMsg;
  fusionMasterMsg.stamp = this->now();
  fusionMasterMsg.data = serialize(fuser_.fusionMaster());
  fusionMasterPublisher_->publish(fusionMasterMsg);
}

void TrajectoryFusionNode::publishOperationMode() {
  if (operationModePublisher_->get_subscription_count() == 0) {
    return;
  }

  slam_ros2_msgs::msg::GenericOperationModeStamped modeMsg;
  modeMsg.stamp = this->now();
  modeMsg.data = serialize(fuser_.operationMode());
  operationModePublisher_->publish(modeMsg);
}

void TrajectoryFusionNode::switchFusionAnchoringModeServiceCallback(
    const std::shared_ptr<slam_ros2_msgs::srv::SwitchFusionAnchoringMode::Request> request,
    std::shared_ptr<slam_ros2_msgs::srv::SwitchFusionAnchoringMode::Response> response) {
  const auto desiredFusionAnchoringMode = deserialize(request->desired_fusion_anchoring_mode);
  if (!desiredFusionAnchoringMode.has_value()) {
    response->success = false;
    response->message = "Invalid desired_fusion_anchoring_mode value.";
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  if (!fuser_.setFusionAnchoringMode(desiredFusionAnchoringMode.value())) {
    response->success = false;
    response->message = "Failed to switch fusion anchoring mode.";
    return;
  }

  response->success = true;
  response->message = "Fusion anchoring mode switched to '" + convertToString(desiredFusionAnchoringMode.value()) + "'.";
  logging::log(logging::EventSeverity::kInfo, response->message);
  publishFusionAnchoringMode();
}

void TrajectoryFusionNode::switchOperationModeServiceCallback(
    const std::shared_ptr<slam_ros2_msgs::srv::SwitchGenericOperationMode::Request> request,
    std::shared_ptr<slam_ros2_msgs::srv::SwitchGenericOperationMode::Response> response) {
  const auto desiredOperationMode = deserialize(request->desired_operation_mode);
  if (!desiredOperationMode.has_value()) {
    response->success = false;
    response->message = "Invalid desired_operation_mode value.";
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  if (!fuser_.setOperationMode(desiredOperationMode.value())) {
    response->success = false;
    response->message = "Failed to switch operation mode.";
    return;
  }

  if (desiredOperationMode.value() == GenericOperationMode::kInactive) {
    shutdownSubscribers();
  } else {
    initSubscribers();
  }

  response->success = true;
  response->message = "Operation mode switched to '" + convertToString(desiredOperationMode.value()) + "' successfully.";
  logging::log(logging::EventSeverity::kInfo, response->message);

  publishOperationMode();
}

void TrajectoryFusionNode::getGeodeticAnchorServiceCallback(const std::shared_ptr<slam_ros2_msgs::srv::GetGeodeticAnchor::Request> request,
                                                            std::shared_ptr<slam_ros2_msgs::srv::GetGeodeticAnchor::Response> response) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto geodeticAnchor = fuser_.geodeticAnchor();
  if (!geodeticAnchor.has_value()) {
    response->success = false;
    response->message = "Geodetic anchor is unavailable.";
    return;
  }
  if (!geodeticAnchor->T_enu_map_.has_value()) {
    response->success = false;
    response->message = "Geodetic anchor transform is unavailable.";
    return;
  }
  response->geodetic_anchor = serialize(geodeticAnchor.value());
  response->success = true;
  response->message = "Geodetic anchor returned successfully.";
  logging::log(logging::EventSeverity::kDebug, response->message);
}

void TrajectoryFusionNode::setGeodeticAnchorServiceCallback(const std::shared_ptr<slam_ros2_msgs::srv::SetGeodeticAnchor::Request> request,
                                                            std::shared_ptr<slam_ros2_msgs::srv::SetGeodeticAnchor::Response> response) {
  const auto geodeticAnchor = deserialize(request->geodetic_anchor);
  if (!geodeticAnchor.has_value()) {
    response->success = false;
    response->message = "Invalid geodetic_anchor.";
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  fuser_.reset();

  if (!fuser_.setGeodeticAnchor(geodeticAnchor.value())) {
    response->success = false;
    response->message = "Failed to set geodetic anchor.";
    return;
  }

  response->success = true;
  response->message = "Geodetic anchor set successfully.";
  logging::log(logging::EventSeverity::kInfo, response->message);

  publish_T_enu_mapPose(geodeticAnchor->T_enu_map_.value(), deserialize(this->now()));
  publishGeodeticMetadata(geodeticAnchor->geodeticFrameMetadata_);
}

void TrajectoryFusionNode::resetServiceCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                                std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
  std::lock_guard<std::mutex> lock(mutex_);
  fuser_.reset();
  response->success = true;
  response->message = "Trajectory fusion reset successfully.";

  logging::log(logging::EventSeverity::kInfo, response->message);

  // Publish status descriptors
  publishFusionAnchoringMode();
  publishFusionMaster();
  publishOperationMode();
}

void TrajectoryFusionNode::publish_T_enu_robotPose(const slam::TransformSe3& T_enu_robot, const slam::TimePoint& stamp,
                                                   const slam::GeodeticFrameMetadata& geodeticFrameMetadata) {
  const auto t_enu_robot{T_enu_robot.translation_.cast<slam::GeoFloatingPointType>()};
  const auto coordinateFrames{slam::CoordinateFramesManager::instance().coordinateFrames()};

  const TrajPoint TrajPoint_enu_robot{TrajPoint::convertFromTransformSe3(stamp, T_enu_robot)};
  if (T_enu_robotPosePublisher_->get_subscription_count() > 0) {
    T_enu_robotPosePublisher_->publish(convertToGeometryMsgsPoseStamped(TrajPoint_enu_robot));
  }
  if (TrajPoint_enu_robotPublisher_->get_subscription_count() > 0) {
    TrajPoint_enu_robotPublisher_->publish(serialize(TrajPoint_enu_robot));
  }
  if (T_enu_robotPathPublisher_->get_subscription_count() > 0) {
    T_enu_robotPathPublisher_->publish(convertToNavMsgsPath(fuser_.trajectory()));
  }

  if (T_lla_robotPublisher_->get_subscription_count() > 0) {
    const auto llaRobotCoordinate =
        slam::gnss::convertEnuToLlaGnssMeasurement(t_enu_robot, geodeticFrameMetadata, coordinateFrames.enuFrameId_, stamp);
    if (!llaRobotCoordinate.has_value()) {
      logging::log(logging::EventSeverity::kWarning, "Failed to convert T_enu_robot estimate to LLA coordinates.");
    } else {
      T_lla_robotPublisher_->publish(convertToSensorMsgsNavSatFix(llaRobotCoordinate.value()));
    }
  }

  if (T_utm_robotPosePublisher_->get_subscription_count() > 0) {
    const auto p_utm_robot{slam::gnss::convertEnuToUtm(t_enu_robot, geodeticFrameMetadata, coordinateFrames.enuFrameId_)};
    if (!p_utm_robot.has_value()) {
      logging::log(logging::EventSeverity::kWarning, "Failed to convert T_enu_robot estimate to UTM coordinates.");
      return;
    }

    const slam::GnssPoseUtm T_utm_robot(stamp, coordinateFrames.utmFrameId_, T_enu_robot.childFrameId_, p_utm_robot.value(),
                                        T_enu_robot.rotation_);
    const geodetic_ros2_msgs::msg::UtmPoseStamped utmRobotPose = convertToGeodeticRosMsgsUtmPoseStamped(T_utm_robot);
    T_utm_robotPosePublisher_->publish(utmRobotPose);
  }
}

void TrajectoryFusionNode::publish_T_enu_mapPose(const slam::TransformSe3& T_enu_map, const slam::TimePoint& stamp) {
  if (T_enu_mapPosePublisher_->get_subscription_count() == 0) {
    return;
  }

  const TrajPoint TrajPoint_enu_map{TrajPoint::convertFromTransformSe3(stamp, T_enu_map)};
  T_enu_mapPosePublisher_->publish(convertToGeometryMsgsPoseStamped(TrajPoint_enu_map));
}

void TrajectoryFusionNode::publishRawEnuGnss1Pose(const slam::GnssEnuStamped& gnss1Measurement) {
  if (rawEnuGnss1PosePublisher_->get_subscription_count() == 0) {
    return;
  }
  rawEnuGnss1PosePublisher_->publish(convertToGeometryMsgsPoseStamped(gnss1Measurement));
}

void TrajectoryFusionNode::publishRawEnuGnss2Pose(const slam::GnssEnuStamped& gnss2Measurement) {
  if (rawEnuGnss2PosePublisher_->get_subscription_count() == 0) {
    return;
  }
  rawEnuGnss2PosePublisher_->publish(convertToGeometryMsgsPoseStamped(gnss2Measurement));
}

void TrajectoryFusionNode::publishRawEnuGnss1Path(const slam::GnssEnuStamped& gnss1Measurement) {
  appendToNavMsgsPath(gnss1Measurement, rawEnuGnss1Path_);

  if (rawEnuGnss1PathPublisher_->get_subscription_count() == 0) {
    return;
  }
  rawEnuGnss1PathPublisher_->publish(rawEnuGnss1Path_);
}

void TrajectoryFusionNode::publishRawEnuGnss2Path(const slam::GnssEnuStamped& gnss2Measurement) {
  appendToNavMsgsPath(gnss2Measurement, rawEnuGnss2Path_);

  if (rawEnuGnss2PathPublisher_->get_subscription_count() == 0) {
    return;
  }
  rawEnuGnss2PathPublisher_->publish(rawEnuGnss2Path_);
}

void TrajectoryFusionNode::publishGeodeticMetadata(const slam::GeodeticFrameMetadata& geodeticFrameMetadata) {
  const auto metadataMsg = serialize(geodeticFrameMetadata);
  if (metadataMsg.crs.empty() || metadataMsg.datum.empty() || metadataMsg.vertical_datum.empty()) {
    logging::log(logging::EventSeverity::kWarning, "Geodetic metadata publication is missing CRS/datum information.");
  }
  geodeticMetadataPublisher_->publish(metadataMsg);
}

}  // namespace spatial_atlas::slam::ros2
