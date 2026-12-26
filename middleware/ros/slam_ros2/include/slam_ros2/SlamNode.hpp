#pragma once

#include <chrono>
#include <memory>
#include <optional>

#include <rclcpp/callback_group.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/service.hpp>
#include <rclcpp/subscription.hpp>

#include <file_handling_ros2_msgs/srv/load_file.hpp>
#include <file_handling_ros2_msgs/srv/save_file.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <kinematics_ros2_msgs/msg/traj_point.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <slam_ros2_msgs/msg/execution_stage_stamped.hpp>
#include <slam_ros2_msgs/msg/geodetic_anchor_stamped.hpp>
#include <slam_ros2_msgs/msg/localization_quality_stamped.hpp>
#include <slam_ros2_msgs/msg/map_io_status_stamped.hpp>
#include <slam_ros2_msgs/msg/operation_mode_stamped.hpp>
#include <slam_ros2_msgs/srv/get_geodetic_anchor.hpp>
#include <slam_ros2_msgs/srv/set_geodetic_anchor.hpp>
#include <slam_ros2_msgs/srv/switch_operation_mode.hpp>
#include <slam_ros2_msgs/srv/workflow_relocalize.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <slam/SlamManager.hpp>

#include "slam_ros2/utilities/SensorConfiguration.hpp"

namespace spatial_atlas::slam::ros2 {

class SlamNode : public rclcpp::Node {
 public:
  struct Parameters {
    SensorsConfiguration sensors_;
    TimeDuration waitForMessageTimeout_{std::chrono::seconds(5)};
  };

  SlamNode(const std::string& nodeName, const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

  bool readParameters();

  void initPublishers();
  void initSubscribers();
  void shutdownSubscribers();
  void initServices();

  std::optional<TrajPoint> ingestPointCloudMsg(const sensor_msgs::msg::PointCloud2& msg);
  void ingestImuMsg(const sensor_msgs::msg::Imu& msg);

  void switchOperationModeServiceCallback(const std::shared_ptr<slam_ros2_msgs::srv::SwitchOperationMode::Request> request,
                                          std::shared_ptr<slam_ros2_msgs::srv::SwitchOperationMode::Response> response);
  void loadMapFromFileServiceCallback(const std::shared_ptr<file_handling_ros2_msgs::srv::LoadFile::Request> request,
                                      std::shared_ptr<file_handling_ros2_msgs::srv::LoadFile::Response> response);
  void saveMapToFileServiceCallback(const std::shared_ptr<file_handling_ros2_msgs::srv::SaveFile::Request> request,
                                    std::shared_ptr<file_handling_ros2_msgs::srv::SaveFile::Response> response);
  void resetServiceCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                            std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void publishMapServiceCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                 std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void getGeodeticAnchorServiceCallback(const std::shared_ptr<slam_ros2_msgs::srv::GetGeodeticAnchor::Request> request,
                                        std::shared_ptr<slam_ros2_msgs::srv::GetGeodeticAnchor::Response> response);
  void setGeodeticAnchorServiceCallback(const std::shared_ptr<slam_ros2_msgs::srv::SetGeodeticAnchor::Request> request,
                                        std::shared_ptr<slam_ros2_msgs::srv::SetGeodeticAnchor::Response> response);
  void relocalizeServiceCallback(const std::shared_ptr<slam_ros2_msgs::srv::WorkflowRelocalize::Request> request,
                                 std::shared_ptr<slam_ros2_msgs::srv::WorkflowRelocalize::Response> response);

  void publishState(const slam::SlamManager::ProcessPointCloudResult& processResult);
  void publishPointCloud(const slam::behavior::PointCloudInertialLocalizer::PointCloudFilterResult& pointCloudFilteringResult);
  void publishRegisteredPointCloud(const PointCloudStamped& filteredPointCloud, const slam::TransformSe3& T_map_robot);
  void publishMap();
  void publishMapPointCloud();
  void publishMapAttributes(slam::State& state, const slam::TimePoint& stamp);
  void publishMapOriginPose();
  void publishTrajectory(slam::State& state, const TrajPoint& latestTrajPoint);
  void publishLocalizationTrajectoryPoints(const slam::behavior::LocalizationResult& localizationResult);
  void publishExecutionStage(const slam::SlamManager::ProcessPointCloudResult& processResult);
  void publishLocalizationQuality(const slam::SlamManager::ProcessPointCloudResult& processResult);
  void publishOperationMode();
  void publishGeodeticAnchor();
  void publishMapIoStatus();
  void publishStatusDescriptorsTimerCallback();

 private:
  Parameters parameters_;

  // SLAM manager.
  slam::SlamManager slam_;

  // ROS2 publishers.
  /// Processed point clouds
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr deskewedPointCloudPublisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr filteredPointCloudPublisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr registeredPointCloudPublisher_;
  /// Map
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr mapPointCloudPublisher_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr mapAabbPublisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr mapOriginPosePublisher_;
  /// Estimates
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr T_map_robot_publisher_;
  rclcpp::Publisher<kinematics_ros2_msgs::msg::TrajPoint>::SharedPtr TrajPoint_map_robotPublisher_;
  rclcpp::Publisher<kinematics_ros2_msgs::msg::TrajPoint>::SharedPtr prev_TrajPoint_map_robotPublisher_;
  rclcpp::Publisher<kinematics_ros2_msgs::msg::TrajPoint>::SharedPtr propagated_TrajPoint_map_robotPublisher_;
  rclcpp::Publisher<kinematics_ros2_msgs::msg::TrajPoint>::SharedPtr registered_TrajPoint_map_robotPublisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr T_enu_robotPathPublisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pointCloudDeskewingPathPublisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr relocalizationRegisteredPathPublisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr relocalizationInitialGuessesPathPublisher_;
  /// Status descriptors
  rclcpp::TimerBase::SharedPtr statusDescriptorsPublishTimer_;
  rclcpp::Publisher<slam_ros2_msgs::msg::ExecutionStageStamped>::SharedPtr executionStagePublisher_;
  rclcpp::Publisher<slam_ros2_msgs::msg::LocalizationQualityStamped>::SharedPtr localizationQualityPublisher_;
  rclcpp::Publisher<slam_ros2_msgs::msg::OperationModeStamped>::SharedPtr operationModePublisher_;
  rclcpp::Publisher<slam_ros2_msgs::msg::MapIoStatusStamped>::SharedPtr mapIoStatusPublisher_;
  rclcpp::Publisher<slam_ros2_msgs::msg::GeodeticAnchorStamped>::SharedPtr geodeticAnchorPublisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr initialGuessPublisher_;

  // ROS2 subscribers.
  rclcpp::CallbackGroup::SharedPtr lidarCallbackGroup_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidarPointCloudSubscriber_;
  rclcpp::CallbackGroup::SharedPtr imuCallbackGroup_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imuSubscriber_;

  // ROS2 services.
  rclcpp::Service<slam_ros2_msgs::srv::SwitchOperationMode>::SharedPtr switchOperationModeService_;
  rclcpp::Service<slam_ros2_msgs::srv::GetGeodeticAnchor>::SharedPtr getGeodeticAnchorService_;
  rclcpp::Service<slam_ros2_msgs::srv::SetGeodeticAnchor>::SharedPtr setGeodeticAnchorService_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resetService_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr publishMapService_;
  rclcpp::CallbackGroup::SharedPtr fileIoCallbackGroup_;
  rclcpp::Service<file_handling_ros2_msgs::srv::LoadFile>::SharedPtr loadMapFromFileService_;
  rclcpp::Service<file_handling_ros2_msgs::srv::SaveFile>::SharedPtr saveMapToFileService_;
  rclcpp::Service<slam_ros2_msgs::srv::WorkflowRelocalize>::SharedPtr relocalizeService_;

  // ROS2 Tf.
  std::unique_ptr<tf2_ros::Buffer> tfBuffer_;
  std::unique_ptr<tf2_ros::TransformListener> tfListener_;
};

}  // namespace spatial_atlas::slam::ros2
