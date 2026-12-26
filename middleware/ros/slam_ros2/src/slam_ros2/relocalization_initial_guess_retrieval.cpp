#include "slam_ros2/relocalization_initial_guess_retrieval.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/wait_for_message.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <slam/enumerations/InitialGuessMethod.hpp>
#include <slam/kinematics/CoordinateFramesManager.hpp>

#include "slam_ros2/utilities/deserialization.hpp"

namespace spatial_atlas::slam::ros2 {

static tl::expected<Relocalizer::RetrieveInitialGuessFn, std::string> generateLambdaForT_map_robotRetrievalFromGnss(
    const std::shared_ptr<rclcpp::Node>& node, const CoordinateFrames& coordinateFrames, const TimeDuration waitForMessageTimeout) {

  return Relocalizer::RetrieveInitialGuessFn{[node, coordinateFrames,
                                              waitForMessageTimeout](const Map& map) -> tl::expected<TransformSe3, std::string> {
    const auto& geodeticAnchor = map.geodeticAnchor();
    if (!geodeticAnchor.has_value() || !geodeticAnchor->T_enu_map_.has_value()) {
      return tl::make_unexpected("Failed to relocalize: loaded map does not provide T_enu_map geodetic anchor.");
    }

    geometry_msgs::msg::PoseStamped T_enu_robotMsg;
    if (!rclcpp::wait_for_message(T_enu_robotMsg, node, "/trajectory_fuser/trajectory/T_enu_robot", waitForMessageTimeout,
                                  rclcpp::SensorDataQoS())) {
      return tl::make_unexpected("Timed out waiting for /trajectory_fuser/trajectory/T_enu_robot.");
    }

    const auto T_enu_robot = deserialize(T_enu_robotMsg, coordinateFrames.baseFrameId_);
    if (!T_enu_robot.has_value()) {
      return tl::make_unexpected("Failed to relocalize: invalid /trajectory_fuser/trajectory/T_enu_robot message.");
    }

    return geodeticAnchor->T_enu_map_.value().inverse() * T_enu_robot.value();
  }};
}

static tl::expected<Relocalizer::RetrieveInitialGuessFn, std::string> generateLambdaForT_map_robotRetrievalFromManualPose(
    const slam_ros2_msgs::srv::WorkflowRelocalize::Request& request, const CoordinateFrames& coordinateFrames) {
  const auto initialGuess_T_map_robot = deserialize(request.manual_initial_guess, coordinateFrames.baseFrameId_);
  if (!initialGuess_T_map_robot.has_value()) {
    return tl::make_unexpected("Failed to relocalize: could not deserialize manual initial guess.");
  }
  if (initialGuess_T_map_robot->parentFrameId_ != coordinateFrames.mapFrameId_) {
    return tl::make_unexpected("Failed to relocalize: manual initial guess must be expressed in map frame '" +
                               coordinateFrames.mapFrameId_ + "'.");
  }

  return Relocalizer::RetrieveInitialGuessFn{
      [initialGuess_T_map_robot = initialGuess_T_map_robot.value()](const Map&) -> tl::expected<TransformSe3, std::string> {
        return initialGuess_T_map_robot;
      }};
}

tl::expected<Relocalizer::RetrieveInitialGuessFn, std::string> generateLambdaForInitialGuessRetrieval(
    const slam_ros2_msgs::srv::WorkflowRelocalize::Request& request, const std::shared_ptr<rclcpp::Node>& node,
    const CoordinateFrames& coordinateFrames, const TimeDuration waitForMessageTimeout) {
  const auto initialGuessMethod = deserialize(request.initial_guess_method);
  if (!initialGuessMethod.has_value()) {
    return tl::make_unexpected("Unsupported initial guess method for workflow relocalize.");
  }

  switch (initialGuessMethod.value()) {
    case InitialGuessMethod::kGnss:
      return generateLambdaForT_map_robotRetrievalFromGnss(node, coordinateFrames, waitForMessageTimeout);
    case InitialGuessMethod::kManualPose:
      return generateLambdaForT_map_robotRetrievalFromManualPose(request, coordinateFrames);
    default:
      return tl::make_unexpected("Unsupported initial guess method for workflow relocalize. Supported methods are GNSS and ManualPose.");
  }
}

tl::expected<Relocalizer::WaitForPointCloudFn, std::string> generateLambdaForPointCloudRetrieval(
    const std::shared_ptr<rclcpp::Node>& node, const std::string& pointCloudTopic, const CoordinateFrames& coordinateFrames,
    const TimeDuration waitForMessageTimeout) {

  return Relocalizer::WaitForPointCloudFn{
      [node, pointCloudTopic, coordinateFrames, waitForMessageTimeout]() -> tl::expected<PointCloudStamped, std::string> {
        sensor_msgs::msg::PointCloud2 lidarMessage;
        if (!rclcpp::wait_for_message(lidarMessage, node, pointCloudTopic, waitForMessageTimeout, rclcpp::SensorDataQoS())) {
          return tl::make_unexpected("Timed out while waiting for lidar point cloud (topic '" + pointCloudTopic + "').");
        }

        auto pointCloudInBaseFrame = deserialize(lidarMessage);
        if (!pointCloudInBaseFrame.has_value()) {
          return tl::make_unexpected("Failed to deserialize lidar point cloud sample.");
        }

        if (pointCloudInBaseFrame.value().frameId_ != coordinateFrames.baseFrameId_) {
          const auto T_base_sensor =
              CoordinateFramesManager::instance().lookupStaticTransform(coordinateFrames.baseFrameId_, pointCloudInBaseFrame.value().frameId_);
          if (!T_base_sensor.has_value()) {
            return tl::make_unexpected("Failed to relocalize: no static transform found from point cloud frame to base frame.");
          }
          if (!pointCloudInBaseFrame.value().multiplyOnTheLeft(T_base_sensor.value())) {
            return tl::make_unexpected("Failed to relocalize: could not transform point cloud to base frame.");
          }
        }

        return pointCloudInBaseFrame.value();
      }};
}

}  // namespace spatial_atlas::slam::ros2
