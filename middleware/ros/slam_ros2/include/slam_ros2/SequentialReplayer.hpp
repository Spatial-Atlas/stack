#pragma once

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>

#include <rclcpp/executors.hpp>
#include <rclcpp/generic_publisher.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>

#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include "slam_ros2/utilities/SensorConfiguration.hpp"

#include "slam_ros2/OrchestratorNode.hpp"
#include "slam_ros2/SlamNode.hpp"
#include "slam_ros2/TrajectoryFusionNode.hpp"

namespace spatial_atlas::slam::ros2 {

using SensorPublisherMap = std::unordered_map<std::string, rclcpp::GenericPublisher::SharedPtr>;
using TopicTypeMap = std::map<std::string, std::string>;

struct DualGnssMsgPair {
  sensor_msgs::msg::NavSatFix::ConstSharedPtr gnss1Msg_;
  sensor_msgs::msg::NavSatFix::ConstSharedPtr gnss2Msg_;

  bool readyForProcessing() const {
    return gnss1Msg_ && gnss2Msg_ && gnss1Msg_->header.stamp == gnss2Msg_->header.stamp;
  }
};

class SequentialReplayer : public rclcpp::Node {
 public:
  struct Parameters {
    std::string datasetPath_;
    std::string clockTopic_{"/clock"};

    // TODO this config duplicates the internal config from the nodes.
    // TODO Should sensor config be a global object?
    SensorsConfiguration sensors_;
  };

  SequentialReplayer(const std::string& nodeName);

  bool readParameters();

  // Assumes that parameters have already been read.
  bool run();

 private:
  SensorPublisherMap initSensorTopicPublishers(const TopicTypeMap& topicTypeMap);

  Parameters parameters_;

  rclcpp::executors::MultiThreadedExecutor nodeExecutor_;

  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clockPublisher_;

  std::shared_ptr<SlamNode> slamNode_;
  std::shared_ptr<TrajectoryFusionNode> trajectoryFusionNode_;
  std::shared_ptr<OrchestratorNode> orchestratorNode_;
};

}  // namespace spatial_atlas::slam::ros2
