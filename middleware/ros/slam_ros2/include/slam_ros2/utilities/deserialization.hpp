#pragma once

#include <optional>
#include <string>

#include <file_handling/FileErrorDescriptor.hpp>
#include <kinematics_cpp/TrajPoint.hpp>

#include <file_handling_ros2_msgs/msg/file_error_descriptor.hpp>
#include <geodetic_ros2_msgs/msg/geodetic_frame_metadata.hpp>
#include <geodetic_ros2_msgs/msg/utm_pose_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <gps_msgs/msg/gps_fix.hpp>
#include <kinematics_ros2_msgs/msg/traj_point.hpp>
#include <rclcpp/time.hpp>

#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <slam_ros2_msgs/msg/fusion_anchoring_mode.hpp>
#include <slam_ros2_msgs/msg/generic_operation_mode.hpp>
#include <slam_ros2_msgs/msg/geodetic_anchor.hpp>
#include <slam_ros2_msgs/msg/initial_guess_method.hpp>
#include <slam_ros2_msgs/msg/operation_mode.hpp>

#include <sensors/GeodeticFrameMetadata.hpp>
#include <sensors/GnssLlaStamped.hpp>
#include <sensors/GnssPoseUtm.hpp>
#include <sensors/ImuStamped.hpp>
#include <sensors/PointCloudStamped.hpp>

#include <slam/data_structures/typedefs.hpp>
#include <slam/data_structures/GeodeticAnchor.hpp>
#include <slam/enumerations/OperationMode.hpp>
#include <slam/enumerations/FusionAnchoringMode.hpp>
#include <slam/enumerations/GenericOperationMode.hpp>
#include <slam/enumerations/InitialGuessMethod.hpp>

namespace spatial_atlas::slam::ros2 {

slam::TimePoint deserialize(const rclcpp::Time& rosTime);

slam::TransformSe3 deserialize(const geometry_msgs::msg::TransformStamped& transformMsg);

std::optional<slam::TransformSe3> deserialize(const geometry_msgs::msg::PoseStamped& poseMsg, const std::string& childFrameId);

std::optional<slam::GnssPoseUtm> deserialize(const geodetic_ros2_msgs::msg::UtmPoseStamped& utmPoseMsg);

std::optional<TrajPoint> deserialize(const kinematics_ros2_msgs::msg::TrajPoint& trajPointMsg);

std::optional<slam::ImuStamped> deserialize(const sensor_msgs::msg::Imu& imuMsg);

std::optional<slam::GnssLlaStamped> deserialize(const sensor_msgs::msg::NavSatFix& gnssMsg);

std::optional<slam::GnssLlaStamped> deserialize(const gps_msgs::msg::GPSFix& gnssMsg);

std::optional<slam::GeodeticFrameMetadata> deserialize(const geodetic_ros2_msgs::msg::GeodeticFrameMetadata& metadataMsg);

std::optional<slam::GeodeticAnchor> deserialize(const slam_ros2_msgs::msg::GeodeticAnchor& geodeticAnchorMsg);

std::optional<PointCloudStamped> deserialize(const sensor_msgs::msg::PointCloud2& pcMsg);

std::optional<slam::OperationMode> deserialize(const slam_ros2_msgs::msg::OperationMode& operationModeMsg);
std::optional<slam::FusionAnchoringMode> deserialize(const slam_ros2_msgs::msg::FusionAnchoringMode& anchoringModeMsg);
std::optional<slam::GenericOperationMode> deserialize(const slam_ros2_msgs::msg::GenericOperationMode& operationModeMsg);
std::optional<slam::InitialGuessMethod> deserialize(const slam_ros2_msgs::msg::InitialGuessMethod& initialGuessMethodMsg);

file_handling::FileErrorDescriptor deserialize(const file_handling_ros2_msgs::msg::FileErrorDescriptor& fileErrorMsg);

}  // namespace spatial_atlas::slam::ros2
