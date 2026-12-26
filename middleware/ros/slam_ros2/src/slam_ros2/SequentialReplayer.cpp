#include "slam_ros2/SequentialReplayer.hpp"

#include <chrono>
#include <iomanip>
#include <map>
#include <sstream>
#include <string>
#include <thread>

#include <logging/EventSink.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/exceptions/exceptions.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/serialization.hpp>

#include <rosbag2_cpp/readers/sequential_reader.hpp>

#include "slam_ros2/utilities/Ros2EventSinkBackend.hpp"
#include "slam_ros2/utilities/SensorConfiguration.hpp"
#include "slam_ros2/utilities/coordinate_frames_backend.hpp"
#include "slam_ros2/utilities/deserialization.hpp"
#include "slam_ros2/utilities/rosbag_utilities.hpp"
#include "slam_ros2/utilities/serialization.hpp"

namespace spatial_atlas::slam::ros2 {

rcutils_time_point_value_t extractMsgStamp(const rosbag2_storage::SerializedBagMessage& bagMessage) {
  // ROS bag message timestamp field changed across distros:
  // - Jazzy: recv_timestamp
  // - Humble: time_stamp
  // We switch the field based on the ROS_DISTRO environment variable set by CMake.
#if defined(ROS_DISTRO_JAZZY)
  // Jazzy path.
  return bagMessage.recv_timestamp;
#else
  // Humble path.
  return bagMessage.time_stamp;
#endif
}

SequentialReplayer::SequentialReplayer(const std::string& nodeName) : rclcpp::Node(nodeName), nodeExecutor_(rclcpp::ExecutorOptions(), 4U) {
}

SensorPublisherMap SequentialReplayer::initSensorTopicPublishers(const TopicTypeMap& topicTypeMap) {
  rclcpp::QoS sensorQos(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_sensor_data));
  sensorQos.keep_last(1);
  sensorQos.best_effort();
  sensorQos.durability_volatile();

  SensorPublisherMap sensorTopicPublishers;
  for (const auto& [topic, type] : topicTypeMap) {
    sensorTopicPublishers.emplace(topic, this->create_generic_publisher(topic, type, sensorQos));
  }
  return sensorTopicPublishers;
}

bool SequentialReplayer::readParameters() {
  if (!configureEventSink(*this)) {
    logging::log(logging::EventSeverity::kError, "Failed to configure event sink.");
    return false;
  }

  const std::string gnssModeParameterKey{"sensors.gnss.mode"};
  this->declare_parameter<std::string>(gnssModeParameterKey, "");
  std::string gnssMode;
  if (!this->get_parameter(gnssModeParameterKey, gnssMode)) {
    logging::log(logging::EventSeverity::kError, "Failed to read parameter '" + gnssModeParameterKey + "'.");
    return false;
  }
  if (!gnssMode.empty() && gnssMode != "dual") {
    logging::log(logging::EventSeverity::kWarning,
                 "Trajectory fusion requires sensors.gnss.mode='dual'. Trajectory fusion will be disabled for this replay.");
  }

  // TODO fix, very ugly loading and passing struct.
  const SensorMask sensorMask =
      (gnssMode == "dual") ? (SensorMask::kLidar | SensorMask::kImu | SensorMask::kGnss) : (SensorMask::kLidar | SensorMask::kImu);
  auto sensorsConfiguration = loadSensorsConfiguration(*this, "sensors", sensorMask);
  if (!sensorsConfiguration.has_value()) {
    logging::log(logging::EventSeverity::kError, "Failed to load required sensor configuration for offline SLAM.");
    return false;
  }
  parameters_.sensors_ = std::move(sensorsConfiguration.value());

  this->declare_parameter<std::string>("dataset_path");
  if (!this->get_parameter("dataset_path", parameters_.datasetPath_) || parameters_.datasetPath_.empty()) {
    logging::log(logging::EventSeverity::kError, "Failed to read required parameter 'dataset_path'.");
    return false;
  }

  this->declare_parameter<std::string>("clock_topic", parameters_.clockTopic_);
  if (!this->get_parameter("clock_topic", parameters_.clockTopic_) || parameters_.clockTopic_.empty()) {
    logging::log(logging::EventSeverity::kError, "Failed to read parameter 'clockTopic'.");
    return false;
  }

  // TODO Encapsulate node creation and appending
  // SLAM
  {
    rclcpp::NodeOptions nodeOptions;
    const std::string nodeName{"slam"};
    nodeOptions.arguments({"--ros-args", "-r", "__node:=" + nodeName});
    slamNode_ = std::make_shared<SlamNode>(nodeName, nodeOptions);
    if (!slamNode_->readParameters()) {
      logging::log(logging::EventSeverity::kError, "Failed to read parameters. Shutting down.");
      return false;
    }
    slamNode_->initPublishers();
    slamNode_->initServices();
    nodeExecutor_.add_node(slamNode_);
  }

  // Trajectory fuser
  {
    rclcpp::NodeOptions nodeOptions;
    const std::string nodeName{"trajectory_fuser"};
    nodeOptions.arguments({"--ros-args", "-r", "__node:=" + nodeName});
    trajectoryFusionNode_ = std::make_shared<TrajectoryFusionNode>(nodeName, nodeOptions);
    if (parameters_.sensors_.gnss_.has_value()) {
      if (!trajectoryFusionNode_->readParameters()) {
        logging::log(logging::EventSeverity::kError, "Failed to read parameters. Shutting down.");
        return false;
      }
      trajectoryFusionNode_->initPublishers();
      trajectoryFusionNode_->initServices();
      nodeExecutor_.add_node(trajectoryFusionNode_);
    } else {
      logging::log(logging::EventSeverity::kInfo,
                   "No dual GNSS configuration loaded. Trajectory fusion node is created but not configured for this replay.");
    }
  }

  // Orchestrator
  {
    rclcpp::NodeOptions nodeOptions;
    const std::string nodeName{"orchestrator"};
    nodeOptions.arguments({"--ros-args", "-r", "__node:=" + nodeName});
    orchestratorNode_ = std::make_shared<OrchestratorNode>(nodeName, nodeOptions);
    if (!orchestratorNode_->readParameters()) {
      logging::log(logging::EventSeverity::kError, "Failed to read parameters. Shutting down.");
      return false;
    }
    orchestratorNode_->initTransport();
    nodeExecutor_.add_node(orchestratorNode_);
  }

  if (!configureEventSink(*this)) {
    logging::log(logging::EventSeverity::kError, "Failed to configure event sink.");
    return false;
  }

  clockPublisher_ = this->create_publisher<rosgraph_msgs::msg::Clock>(parameters_.clockTopic_, rclcpp::ClockQoS());

  return true;
}

bool SequentialReplayer::run() {
  // Validate topics
  TopicVector topicNames{extractTopicNames(parameters_.sensors_)};
  if (!validateTopicsInRosbag(parameters_.datasetPath_, topicNames)) {
    logging::log(logging::EventSeverity::kError, "Dataset is missing required topics.");
    return false;
  }

  // Open bag
  rosbag2_cpp::readers::SequentialReader rosbagReader;
  try {
    rosbag2_storage::StorageOptions storageOptions;
    storageOptions.uri = parameters_.datasetPath_;
    storageOptions.storage_id = "mcap";
    rosbag2_cpp::ConverterOptions converterOptions;
    converterOptions.input_serialization_format = "";
    converterOptions.output_serialization_format = "";
    rosbagReader.open(storageOptions, converterOptions);
  } catch (...) {
    logging::log(logging::EventSeverity::kError, "Failed to open dataset: '" + parameters_.datasetPath_ + "'");
    return false;
  }

  const auto [bagStartTime, bagEndTime] = extractBagTimeRange(parameters_.datasetPath_, topicNames);
  const rclcpp::Duration bagDuration{bagEndTime - bagStartTime};
  const auto wallTimeStart{std::chrono::steady_clock::now()};

  // Prepare topic type map for deserialization
  const auto* lidarTransport = tryGetRos2TransportConfig(parameters_.sensors_.lidar_->transport_);
  const auto* imuTransport = tryGetRos2TransportConfig(parameters_.sensors_.imu_->transport_);
  if (lidarTransport == nullptr || imuTransport == nullptr) {
    logging::log(logging::EventSeverity::kError, "Failed to parse ROS2 transport for lidar or IMU.");
    return false;
  }

  TopicTypeMap topicTypeMap{
      {lidarTransport->topic_, lidarTransport->type_},
      {imuTransport->topic_, imuTransport->type_},
  };
  Ros2TransportConfig* configuredGnss1Transport{nullptr};
  Ros2TransportConfig* configuredGnss2Transport{nullptr};
  if (parameters_.sensors_.gnss_.has_value()) {
    configuredGnss1Transport = tryFindGnssRos2TransportConfig(parameters_.sensors_.gnss_.value(), "gnss1");
    configuredGnss2Transport = tryFindGnssRos2TransportConfig(parameters_.sensors_.gnss_.value(), "gnss2");
    topicTypeMap.insert({configuredGnss1Transport->topic_, configuredGnss1Transport->type_});
    topicTypeMap.insert({configuredGnss2Transport->topic_, configuredGnss2Transport->type_});
  }
  auto sensorTopicPublishers = initSensorTopicPublishers(topicTypeMap);

  // Spin executor continuously in a background thread so timers/services can progress
  // even while replay callbacks are busy.
  std::thread executorThread([this]() { nodeExecutor_.spin(); });

  // Iterate through the dataset
  sensor_msgs::msg::PointCloud2::SharedPtr prevPointCloudMsg;
  DualGnssMsgPair dualGnssMsgPair;
  while (rosbagReader.has_next()) {
    auto msg = rosbagReader.read_next();
    const rcutils_time_point_value_t msgStamp{extractMsgStamp(*msg)};

    clockPublisher_->publish(buildClockMessageFromNanoseconds(msgStamp));

    const std::string& topicName{msg->topic_name};
    const auto topicTypeIt = topicTypeMap.find(topicName);
    if (topicTypeIt == topicTypeMap.end()) {
      continue;
    }

    const std::string& typeName{topicTypeIt->second};
    rclcpp::SerializedMessage serializedMsg(*msg->serialized_data);
    sensorTopicPublishers.at(topicName)->publish(serializedMsg);

    // PointCloud2
    if (isPointCloud2TopicType(typeName)) {
      auto newPointCloudMsg = std::make_shared<sensor_msgs::msg::PointCloud2>();
      rclcpp::Serialization<sensor_msgs::msg::PointCloud2> serializer;
      serializer.deserialize_message(&serializedMsg, newPointCloudMsg.get());

      if (prevPointCloudMsg != nullptr) {
        const auto slamTrajPoint_map_robot = slamNode_->ingestPointCloudMsg(*prevPointCloudMsg);
        if (slamTrajPoint_map_robot.has_value() && trajectoryFusionNode_ != nullptr) {
          trajectoryFusionNode_->ingestSlamTrajPoint_map_robotMsg(serialize(slamTrajPoint_map_robot.value()));
        }
      }
      prevPointCloudMsg = newPointCloudMsg;

      const std::chrono::duration<double> elapsedWallTime = std::chrono::steady_clock::now() - wallTimeStart;
      const double elapsedBagTime{(msgStamp - bagStartTime.nanoseconds()) * 1e-9};
      const double processingRate{elapsedBagTime / elapsedWallTime.count()};
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(3) << "Elapsed wall time: " << elapsedWallTime.count()
          << " seconds, Elapsed bag time: " << elapsedBagTime << " / " << bagDuration.seconds()
          << " seconds. Processing rate = " << processingRate;
      logging::log(logging::EventSeverity::kInfo, oss.str());
    }
    // IMU
    else if (isImuTopicType(typeName)) {
      auto imuMsg = std::make_shared<sensor_msgs::msg::Imu>();
      rclcpp::Serialization<sensor_msgs::msg::Imu> serializer;
      serializer.deserialize_message(&serializedMsg, imuMsg.get());

      slamNode_->ingestImuMsg(*imuMsg);
      if (trajectoryFusionNode_ != nullptr) {
        trajectoryFusionNode_->ingestImuMsg(*imuMsg);
      }
    }
    // GNSS (NavSatFix)
    else if (isNavSatFixTopicType(typeName)) {
      auto gnssMsg = std::make_shared<sensor_msgs::msg::NavSatFix>();
      rclcpp::Serialization<sensor_msgs::msg::NavSatFix> serializer;
      serializer.deserialize_message(&serializedMsg, gnssMsg.get());

      if (configuredGnss1Transport == nullptr || configuredGnss2Transport == nullptr || trajectoryFusionNode_ == nullptr) {
        continue;
      }

      // Handle dual GNSS if applicable
      if (topicName == configuredGnss1Transport->topic_) {
        dualGnssMsgPair.gnss1Msg_ = gnssMsg;
      } else if (topicName == configuredGnss2Transport->topic_) {
        dualGnssMsgPair.gnss2Msg_ = gnssMsg;
      }

      // If both GNSS messages are available, process them together
      if (dualGnssMsgPair.readyForProcessing()) {
        trajectoryFusionNode_->ingestSynchronizedGnssNavSatFixMsgs(*dualGnssMsgPair.gnss1Msg_, *dualGnssMsgPair.gnss2Msg_);

        // Reset handles after processing
        dualGnssMsgPair.gnss1Msg_.reset();
        dualGnssMsgPair.gnss2Msg_.reset();
      }
    }

    if (!rclcpp::ok()) {
      logging::log(logging::EventSeverity::kDebug, "ROS is shutting down. Stopping SequentialReplayer.");
      break;
    }
  }

  nodeExecutor_.cancel();
  if (executorThread.joinable()) {
    executorThread.join();
  }

  // TODO process last point cloud if it exists.

  return true;
}

}  // namespace spatial_atlas::slam::ros2
