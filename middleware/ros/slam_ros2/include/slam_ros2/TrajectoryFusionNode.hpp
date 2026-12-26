#pragma once

#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/service.hpp>
#include <rclcpp/subscription.hpp>

#include <message_filters/subscriber.hpp>
#include <message_filters/sync_policies/exact_time.hpp>
#include <message_filters/synchronizer.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <geodetic_ros2_msgs/msg/geodetic_frame_metadata.hpp>
#include <geodetic_ros2_msgs/msg/utm_pose_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <gps_msgs/msg/gps_fix.hpp>
#include <kinematics_ros2_msgs/msg/traj_point.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <slam_ros2_msgs/msg/fusion_anchoring_mode_stamped.hpp>
#include <slam_ros2_msgs/msg/fusion_master_stamped.hpp>
#include <slam_ros2_msgs/msg/generic_operation_mode_stamped.hpp>
#include <slam_ros2_msgs/srv/get_geodetic_anchor.hpp>
#include <slam_ros2_msgs/srv/set_geodetic_anchor.hpp>
#include <slam_ros2_msgs/srv/switch_fusion_anchoring_mode.hpp>
#include <slam_ros2_msgs/srv/switch_generic_operation_mode.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <slam/TrajectoryFusion.hpp>

#include "slam_ros2/utilities/SensorConfiguration.hpp"

namespace spatial_atlas::slam::ros2 {

class TrajectoryFusionNode : public rclcpp::Node {
 public:
  explicit TrajectoryFusionNode(const std::string& nodeName, const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

  bool readParameters();

  void initPublishers();
  void initSubscribers();
  void shutdownSubscribers();
  void initServices();

  /* Ingest methods (ROS message types) */
  void ingestSynchronizedGnssNavSatFixMsgs(const sensor_msgs::msg::NavSatFix& gnss1Msg, const sensor_msgs::msg::NavSatFix& gnss2Msg);
  void ingestSynchronizedGnssGpsFixMsgs(const gps_msgs::msg::GPSFix& gnss1Msg, const gps_msgs::msg::GPSFix& gnss2Msg);
  void ingestImuMsg(const sensor_msgs::msg::Imu& msg);
  void ingestSlamTrajPoint_map_robotMsg(const kinematics_ros2_msgs::msg::TrajPoint& msg);

  /* Dual GNSS */
  void synchronizedGnssNavSatFixCallback(const sensor_msgs::msg::NavSatFix::ConstSharedPtr& gnss1Msg,
                                         const sensor_msgs::msg::NavSatFix::ConstSharedPtr& gnss2Msg);
  void synchronizedGnssGpsFixCallback(const gps_msgs::msg::GPSFix::ConstSharedPtr& gnss1Msg,
                                      const gps_msgs::msg::GPSFix::ConstSharedPtr& gnss2Msg);
  void switchFusionAnchoringModeServiceCallback(const std::shared_ptr<slam_ros2_msgs::srv::SwitchFusionAnchoringMode::Request> request,
                                                std::shared_ptr<slam_ros2_msgs::srv::SwitchFusionAnchoringMode::Response> response);
  void switchOperationModeServiceCallback(const std::shared_ptr<slam_ros2_msgs::srv::SwitchGenericOperationMode::Request> request,
                                          std::shared_ptr<slam_ros2_msgs::srv::SwitchGenericOperationMode::Response> response);
  void getGeodeticAnchorServiceCallback(const std::shared_ptr<slam_ros2_msgs::srv::GetGeodeticAnchor::Request> request,
                                        std::shared_ptr<slam_ros2_msgs::srv::GetGeodeticAnchor::Response> response);
  void setGeodeticAnchorServiceCallback(const std::shared_ptr<slam_ros2_msgs::srv::SetGeodeticAnchor::Request> request,
                                        std::shared_ptr<slam_ros2_msgs::srv::SetGeodeticAnchor::Response> response);
  void resetServiceCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                            std::shared_ptr<std_srvs::srv::Trigger::Response> response);

 private:
  /* Dual GNSS */
  void processDualGnssMeasurement(const slam::GnssLlaStamped& gnss1Measurement, const slam::GnssLlaStamped& gnss2Measurement);

  /* Publishing */
  void publishStatusDescriptorsTimerCallback();
  void publishFusionAnchoringMode();
  void publishFusionMaster();
  void publishOperationMode();
  void publish_T_enu_robotPose(const slam::TransformSe3& T_enu_robot, const slam::TimePoint& stamp,
                               const slam::GeodeticFrameMetadata& geodeticFrameMetadata);
  void publish_T_enu_mapPose(const slam::TransformSe3& T_enu_map, const slam::TimePoint& stamp);
  void publishRawEnuGnss1Pose(const slam::GnssEnuStamped& gnss1Measurement);
  void publishRawEnuGnss2Pose(const slam::GnssEnuStamped& gnss2Measurement);
  void publishRawEnuGnss1Path(const slam::GnssEnuStamped& gnss1Measurement);
  void publishRawEnuGnss2Path(const slam::GnssEnuStamped& gnss2Measurement);
  void publishGeodeticMetadata(const slam::GeodeticFrameMetadata& geodeticFrameMetadata);

  mutable std::mutex mutex_;
  TrajectoryFusion fuser_;

  // Trajectory
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr T_enu_robotPosePublisher_;
  rclcpp::Publisher<kinematics_ros2_msgs::msg::TrajPoint>::SharedPtr TrajPoint_enu_robotPublisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr T_enu_robotPathPublisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr rawEnuGnss1PosePublisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr rawEnuGnss2PosePublisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr rawEnuGnss1PathPublisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr rawEnuGnss2PathPublisher_;
  rclcpp::Publisher<geodetic_ros2_msgs::msg::UtmPoseStamped>::SharedPtr T_utm_robotPosePublisher_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr T_lla_robotPublisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr T_enu_mapPosePublisher_;
  rclcpp::Publisher<geodetic_ros2_msgs::msg::GeodeticFrameMetadata>::SharedPtr geodeticMetadataPublisher_;
  // Status descriptors
  rclcpp::TimerBase::SharedPtr statusDescriptorsPublishTimer_;
  rclcpp::Publisher<slam_ros2_msgs::msg::FusionAnchoringModeStamped>::SharedPtr fusionAnchoringModePublisher_;
  rclcpp::Publisher<slam_ros2_msgs::msg::FusionMasterStamped>::SharedPtr fusionMasterPublisher_;
  rclcpp::Publisher<slam_ros2_msgs::msg::GenericOperationModeStamped>::SharedPtr operationModePublisher_;

  nav_msgs::msg::Path rawEnuGnss1Path_;
  nav_msgs::msg::Path rawEnuGnss2Path_;

  // Subscribers
  /// Sensors
  //// IMU
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imuSubscriber_;

  //// GNSS
  message_filters::Subscriber<sensor_msgs::msg::NavSatFix> gnss1NavSatFixSubscriber_;
  message_filters::Subscriber<sensor_msgs::msg::NavSatFix> gnss2NavSatFixSubscriber_;
  message_filters::Subscriber<gps_msgs::msg::GPSFix> gnss1GpsFixSubscriber_;
  message_filters::Subscriber<gps_msgs::msg::GPSFix> gnss2GpsFixSubscriber_;
  using NavSatFixSyncPolicy = message_filters::sync_policies::ExactTime<sensor_msgs::msg::NavSatFix, sensor_msgs::msg::NavSatFix>;
  using GpsFixSyncPolicy = message_filters::sync_policies::ExactTime<gps_msgs::msg::GPSFix, gps_msgs::msg::GPSFix>;
  std::unique_ptr<message_filters::Synchronizer<NavSatFixSyncPolicy>> navSatFixSynchronizer_;
  std::unique_ptr<message_filters::Synchronizer<GpsFixSyncPolicy>> gpsFixSynchronizer_;

  /// External estimates
  //// SLAM
  rclcpp::Subscription<kinematics_ros2_msgs::msg::TrajPoint>::SharedPtr slam_TrajPoint_map_robotSubscriber_;
  rclcpp::Service<slam_ros2_msgs::srv::SwitchFusionAnchoringMode>::SharedPtr switchFusionAnchoringModeService_;
  rclcpp::Service<slam_ros2_msgs::srv::SwitchGenericOperationMode>::SharedPtr switchOperationModeService_;
  rclcpp::Service<slam_ros2_msgs::srv::GetGeodeticAnchor>::SharedPtr getGeodeticAnchorService_;
  rclcpp::Service<slam_ros2_msgs::srv::SetGeodeticAnchor>::SharedPtr setGeodeticAnchorService_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resetService_;

  std::unique_ptr<tf2_ros::Buffer> tfBuffer_;
  std::unique_ptr<tf2_ros::TransformListener> tfListener_;
};

}  // namespace spatial_atlas::slam::ros2
