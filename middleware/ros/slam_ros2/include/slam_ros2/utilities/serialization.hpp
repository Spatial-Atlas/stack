#pragma once

#include <chrono>
#include <string>

#include <file_handling/FileErrorDescriptor.hpp>
#include <logging/EventSink.hpp>

#include <kinematics_cpp/TrajPoint.hpp>
#include <kinematics_cpp/Trajectory.hpp>

#include <builtin_interfaces/msg/duration.hpp>
#include <rclcpp/time.hpp>

#include <sensors/GeodeticFrameMetadata.hpp>
#include <sensors/GnssEnuStamped.hpp>
#include <sensors/GnssLlaStamped.hpp>
#include <sensors/GnssPoseUtm.hpp>
#include <sensors/PointCloudStamped.hpp>

#include <slam/enumerations/LocalizationQuality.hpp>
#include <slam/data_structures/typedefs.hpp>
#include <slam/data_structures/GeodeticAnchor.hpp>
#include <slam/enumerations/ExecutionStage.hpp>
#include <slam/enumerations/FusionAnchoringMode.hpp>
#include <slam/enumerations/FusionMaster.hpp>
#include <slam/enumerations/GenericOperationMode.hpp>
#include <slam/enumerations/MapIoStatus.hpp>
#include <slam/enumerations/OperationMode.hpp>
#include <slam/enumerations/InitialGuessMethod.hpp>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <file_handling_ros2_msgs/msg/file_error_descriptor.hpp>
#include <geodetic_ros2_msgs/msg/geodetic_frame_metadata.hpp>
#include <geodetic_ros2_msgs/msg/gnss_lla_position.hpp>
#include <geodetic_ros2_msgs/msg/utm_pose_stamped.hpp>
#include <kinematics_ros2_msgs/msg/traj_point.hpp>
#include <logging_ros2_msgs/msg/latency_aggregate.hpp>
#include <logging_ros2_msgs/msg/latency_measurement.hpp>
#include <slam_ros2_msgs/msg/execution_stage.hpp>
#include <slam_ros2_msgs/msg/fusion_anchoring_mode.hpp>
#include <slam_ros2_msgs/msg/fusion_master.hpp>
#include <slam_ros2_msgs/msg/generic_operation_mode.hpp>
#include <slam_ros2_msgs/msg/initial_guess_method.hpp>
#include <slam_ros2_msgs/msg/localization_quality.hpp>
#include <slam_ros2_msgs/msg/geodetic_anchor.hpp>
#include <slam_ros2_msgs/msg/operation_mode.hpp>
#include <slam_ros2_msgs/msg/map_io_status.hpp>

namespace spatial_atlas::slam::ros2 {

rclcpp::Time serialize(const slam::TimePoint& timePoint);
rosgraph_msgs::msg::Clock buildClockMessageFromNanoseconds(int64_t stampNanoseconds);

geometry_msgs::msg::Vector3 convertToGeometryMsgsVector3(const slam::Vector3& vector);

geometry_msgs::msg::Point serialize(const slam::Vector3& vector);
geometry_msgs::msg::Point serialize(const slam::GeoVector3& vector);

geometry_msgs::msg::Quaternion serialize(const slam::Quaternion& rotation);
geometry_msgs::msg::Quaternion serialize(const slam::GeoQuaternion& rotation);

geometry_msgs::msg::TransformStamped convertToGeometryMsgsTransformStamped(const slam::TransformSe3& transform, const rclcpp::Time& stamp);
geometry_msgs::msg::PoseStamped convertToGeometryMsgsPoseStamped(const slam::TransformSe3& transform, const rclcpp::Time& stamp);

geometry_msgs::msg::PoseStamped convertToGeometryMsgsPoseStamped(const TrajPoint& trajPoint);
kinematics_ros2_msgs::msg::TrajPoint serialize(const TrajPoint& trajPoint);

geometry_msgs::msg::PoseStamped convertToGeometryMsgsPoseStamped(const slam::GnssEnuStamped& gnssMeasurement);
geodetic_ros2_msgs::msg::GnssLlaPosition convertToGeodeticRosMsgsGnssLlaPosition(const slam::GnssLlaPosition& llaPosition);
geodetic_ros2_msgs::msg::UtmPoseStamped convertToGeodeticRosMsgsUtmPoseStamped(const slam::GnssPoseUtm& gnssPoseUtm);
sensor_msgs::msg::NavSatFix convertToSensorMsgsNavSatFix(const slam::GnssLlaStamped& llaGnssMeasurement);

geodetic_ros2_msgs::msg::GeodeticFrameMetadata serialize(const slam::GeodeticFrameMetadata& geodeticFrameMetadata);

slam_ros2_msgs::msg::GeodeticAnchor serialize(const slam::GeodeticAnchor& geodeticAnchor);

nav_msgs::msg::Path convertToNavMsgsPath(const Trajectory& trajectory);

void appendToNavMsgsPath(const slam::GnssEnuStamped& gnssMeasurement, nav_msgs::msg::Path& path);

sensor_msgs::msg::PointCloud2 serialize(const PointCloudStamped& pointCloud);

logging_ros2_msgs::msg::LatencyMeasurement serialize(const slam::LatencyMeasurement& event);

logging_ros2_msgs::msg::LatencyAggregate serialize(const std::string& identifier, const std::vector<slam::LatencyMeasurement>& events);

slam_ros2_msgs::msg::ExecutionStage serialize(slam::ExecutionStage stage);
slam_ros2_msgs::msg::FusionAnchoringMode serialize(slam::FusionAnchoringMode fusionAnchoringMode);
slam_ros2_msgs::msg::FusionMaster serialize(slam::FusionMaster fusionMaster);
slam_ros2_msgs::msg::GenericOperationMode serialize(slam::GenericOperationMode operationMode);
slam_ros2_msgs::msg::InitialGuessMethod serialize(slam::InitialGuessMethod method);

slam_ros2_msgs::msg::LocalizationQuality serialize(slam::behavior::LocalizationQuality quality);

slam_ros2_msgs::msg::OperationMode serialize(slam::OperationMode operationMode);

slam_ros2_msgs::msg::MapIoStatus serialize(slam::MapIoStatus mapIoStatus);

file_handling_ros2_msgs::msg::FileErrorDescriptor serialize(const file_handling::FileErrorDescriptor& fileError);

}  // namespace spatial_atlas::slam::ros2
