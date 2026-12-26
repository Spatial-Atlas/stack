#include "slam_ros2/utilities/serialization.hpp"

#include <cstdint>

#include <logging/typedefs.hpp>

#include <rclcpp/duration.hpp>

#include <pointmatcher_ros/serialization.h>

namespace spatial_atlas::slam::ros2 {

uint8_t serialize(const slam::GnssUtmHemisphere hemisphere) {
  switch (hemisphere) {
    case slam::GnssUtmHemisphere::kNorth:
      return geodetic_ros2_msgs::msg::UtmPosition::HEMISPHERE_NORTH;
    case slam::GnssUtmHemisphere::kSouth:
      return geodetic_ros2_msgs::msg::UtmPosition::HEMISPHERE_SOUTH;
  }
  return geodetic_ros2_msgs::msg::UtmPosition::HEMISPHERE_NORTH;
}

rclcpp::Time serialize(const logging::TimePoint& timePoint) {
  const logging::TimePoint::duration durationSinceEpoch{timePoint.time_since_epoch()};
  return rclcpp::Time(std::chrono::duration_cast<std::chrono::nanoseconds>(durationSinceEpoch).count());
}

rosgraph_msgs::msg::Clock buildClockMessageFromNanoseconds(const int64_t stampNanoseconds) {
  const rclcpp::Time stamp{stampNanoseconds, RCL_ROS_TIME};
  rosgraph_msgs::msg::Clock clockMsg;
  clockMsg.clock = stamp;
  return clockMsg;
}

geometry_msgs::msg::Vector3 convertToGeometryMsgsVector3(const slam::Vector3& vector) {
  geometry_msgs::msg::Vector3 rosVector;
  rosVector.x = vector.x();
  rosVector.y = vector.y();
  rosVector.z = vector.z();
  return rosVector;
}

geometry_msgs::msg::Point serialize(const slam::Vector3& vector) {
  geometry_msgs::msg::Point rosPoint;
  rosPoint.x = vector.x();
  rosPoint.y = vector.y();
  rosPoint.z = vector.z();
  return rosPoint;
}

geometry_msgs::msg::Point serialize(const slam::GeoVector3& vector) {
  geometry_msgs::msg::Point rosPoint;
  rosPoint.x = vector.x();
  rosPoint.y = vector.y();
  rosPoint.z = vector.z();
  return rosPoint;
}

geometry_msgs::msg::Quaternion serialize(const slam::Quaternion& rotation) {
  geometry_msgs::msg::Quaternion rosQuat;
  rosQuat.x = rotation.x();
  rosQuat.y = rotation.y();
  rosQuat.z = rotation.z();
  rosQuat.w = rotation.w();
  return rosQuat;
}

geometry_msgs::msg::Quaternion serialize(const slam::GeoQuaternion& rotation) {
  geometry_msgs::msg::Quaternion rosQuat;
  rosQuat.x = rotation.x();
  rosQuat.y = rotation.y();
  rosQuat.z = rotation.z();
  rosQuat.w = rotation.w();
  return rosQuat;
}

geometry_msgs::msg::TransformStamped convertToGeometryMsgsTransformStamped(const slam::TransformSe3& transform, const rclcpp::Time& stamp) {
  geometry_msgs::msg::TransformStamped transformMsg;
  transformMsg.header.stamp = stamp;
  transformMsg.header.frame_id = transform.parentFrameId_;
  transformMsg.child_frame_id = transform.childFrameId_;
  transformMsg.transform.translation = convertToGeometryMsgsVector3(transform.translation_);
  transformMsg.transform.rotation = serialize(transform.rotation_);
  return transformMsg;
}

geometry_msgs::msg::PoseStamped convertToGeometryMsgsPoseStamped(const slam::TransformSe3& transform, const rclcpp::Time& stamp) {
  geometry_msgs::msg::PoseStamped rosMsg;
  rosMsg.header.frame_id = transform.parentFrameId_;
  rosMsg.header.stamp = stamp;
  rosMsg.pose.position = serialize(transform.translation_);
  rosMsg.pose.orientation = serialize(transform.rotation_);
  return rosMsg;
}

geometry_msgs::msg::PoseStamped convertToGeometryMsgsPoseStamped(const TrajPoint& trajPoint) {
  geometry_msgs::msg::PoseStamped rosMsg;
  rosMsg.header.frame_id = trajPoint.parentFrameId_;
  rosMsg.header.stamp = serialize(trajPoint.stamp_);
  rosMsg.pose.position = serialize(trajPoint.translation_);
  rosMsg.pose.orientation = serialize(trajPoint.rotation_);
  return rosMsg;
}

kinematics_ros2_msgs::msg::TrajPoint serialize(const TrajPoint& trajPoint) {
  kinematics_ros2_msgs::msg::TrajPoint rosMsg;
  rosMsg.stamp = serialize(trajPoint.stamp_);
  rosMsg.parent_frame_id = trajPoint.parentFrameId_;
  rosMsg.child_frame_id = trajPoint.childFrameId_;
  rosMsg.position = convertToGeometryMsgsVector3(trajPoint.translation_);
  rosMsg.orientation = serialize(trajPoint.rotation_);
  rosMsg.linear_velocity = convertToGeometryMsgsVector3(trajPoint.linearVelocity_);
  rosMsg.angular_velocity = convertToGeometryMsgsVector3(trajPoint.angularVelocity_);
  rosMsg.accelerometer_bias = convertToGeometryMsgsVector3(trajPoint.accelerometerBias_);
  rosMsg.gyroscope_bias = convertToGeometryMsgsVector3(trajPoint.gyroscopeBias_);
  return rosMsg;
}

geometry_msgs::msg::PoseStamped convertToGeometryMsgsPoseStamped(const slam::GnssEnuStamped& gnssMeasurement) {
  geometry_msgs::msg::PoseStamped rosMsg;
  rosMsg.header.frame_id = gnssMeasurement.frameId_;
  rosMsg.header.stamp = serialize(gnssMeasurement.stamp_);
  rosMsg.pose.position = serialize(gnssMeasurement.t_enu_gnss_);
  rosMsg.pose.orientation.w = 1.0;
  rosMsg.pose.orientation.x = 0.0;
  rosMsg.pose.orientation.y = 0.0;
  rosMsg.pose.orientation.z = 0.0;
  return rosMsg;
}

geodetic_ros2_msgs::msg::GnssLlaPosition convertToGeodeticRosMsgsGnssLlaPosition(const slam::GnssLlaPosition& llaPosition) {
  geodetic_ros2_msgs::msg::GnssLlaPosition rosMsg;
  rosMsg.latitude_deg = llaPosition.latitudeDeg_;
  rosMsg.longitude_deg = llaPosition.longitudeDeg_;
  rosMsg.altitude_m = llaPosition.altitudeMeters_;
  return rosMsg;
}

geodetic_ros2_msgs::msg::UtmPoseStamped convertToGeodeticRosMsgsUtmPoseStamped(const slam::GnssPoseUtm& gnssPoseUtm) {
  geodetic_ros2_msgs::msg::UtmPoseStamped rosMsg;
  rosMsg.stamp = serialize(gnssPoseUtm.stamp_);
  rosMsg.parent_frame_id = gnssPoseUtm.parentFrameId_;
  rosMsg.child_frame_id = gnssPoseUtm.childFrameId_;
  rosMsg.utm_position.zone = gnssPoseUtm.utmPosition_.zone_;
  rosMsg.utm_position.hemisphere = serialize(gnssPoseUtm.utmPosition_.hemisphere_);
  rosMsg.utm_position.easting_m = gnssPoseUtm.utmPosition_.eastingMeters_;
  rosMsg.utm_position.northing_m = gnssPoseUtm.utmPosition_.northingMeters_;
  rosMsg.utm_position.altitude_m = gnssPoseUtm.utmPosition_.altitudeMeters_;
  rosMsg.orientation.w = gnssPoseUtm.orientation_.w();
  rosMsg.orientation.x = gnssPoseUtm.orientation_.x();
  rosMsg.orientation.y = gnssPoseUtm.orientation_.y();
  rosMsg.orientation.z = gnssPoseUtm.orientation_.z();
  return rosMsg;
}

sensor_msgs::msg::NavSatFix convertToSensorMsgsNavSatFix(const slam::GnssLlaStamped& llaGnssMeasurement) {
  sensor_msgs::msg::NavSatFix rosMsg;
  rosMsg.header.frame_id = llaGnssMeasurement.frameId_;
  rosMsg.header.stamp = serialize(llaGnssMeasurement.stamp_);
  rosMsg.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
  rosMsg.status.service = 0;
  rosMsg.latitude = llaGnssMeasurement.position_.latitudeDeg_;
  rosMsg.longitude = llaGnssMeasurement.position_.longitudeDeg_;
  rosMsg.altitude = llaGnssMeasurement.position_.altitudeMeters_;
  rosMsg.position_covariance.fill(0.0);
  rosMsg.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
  return rosMsg;
}

geodetic_ros2_msgs::msg::GeodeticFrameMetadata serialize(const slam::GeodeticFrameMetadata& geodeticFrameMetadata) {
  geodetic_ros2_msgs::msg::GeodeticFrameMetadata metadataMsg;
  metadataMsg.stamp = serialize(geodeticFrameMetadata.stamp_);
  metadataMsg.t_lla_enu = convertToGeodeticRosMsgsGnssLlaPosition(geodeticFrameMetadata.T_lla_enu_);
  metadataMsg.crs = geodeticFrameMetadata.crs_;
  metadataMsg.datum = geodeticFrameMetadata.datum_;
  metadataMsg.vertical_datum = geodeticFrameMetadata.verticalDatum_;

  return metadataMsg;
}

slam_ros2_msgs::msg::GeodeticAnchor serialize(const slam::GeodeticAnchor& geodeticAnchor) {
  slam_ros2_msgs::msg::GeodeticAnchor geodeticAnchorMsg;
  geodeticAnchorMsg.geodetic_frame_metadata = serialize(geodeticAnchor.geodeticFrameMetadata_);
  if (!geodeticAnchor.T_enu_map_.has_value()) {
    return geodeticAnchorMsg;
  }
  geodeticAnchorMsg.t_enu_map =
      convertToGeometryMsgsTransformStamped(geodeticAnchor.T_enu_map_.value(), serialize(geodeticAnchor.geodeticFrameMetadata_.stamp_));
  return geodeticAnchorMsg;
}

nav_msgs::msg::Path convertToNavMsgsPath(const Trajectory& trajectory) {
  nav_msgs::msg::Path rosMsg;
  const auto& points = trajectory.points();
  if (points.empty()) {
    return rosMsg;
  }

  rosMsg.header.frame_id = points.back().parentFrameId_;
  rosMsg.header.stamp = serialize(points.back().stamp_);
  rosMsg.poses.reserve(points.size());
  for (const auto& point : points) {
    rosMsg.poses.push_back(convertToGeometryMsgsPoseStamped(point));
  }

  return rosMsg;
}

void appendToNavMsgsPath(const slam::GnssEnuStamped& gnssMeasurement, nav_msgs::msg::Path& path) {
  const auto pose = convertToGeometryMsgsPoseStamped(gnssMeasurement);
  path.header.frame_id = pose.header.frame_id;
  path.header.stamp = pose.header.stamp;
  path.poses.push_back(pose);
}

sensor_msgs::msg::PointCloud2 serialize(const PointCloudStamped& pointCloud) {
  const rclcpp::Time stamp{serialize(pointCloud.stamp_)};
  return pointmatcher_ros::pointMatcherCloudToRosMsg<float>(pointCloud.points_, pointCloud.frameId_, stamp);
}

logging_ros2_msgs::msg::LatencyMeasurement serialize(const slam::LatencyMeasurement& event) {
  logging_ros2_msgs::msg::LatencyMeasurement rosMsg;
  rosMsg.identifier = event.identifier_;
  // Convert duration to milliseconds as double
  rosMsg.value_ms = std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(event.value_).count();
  return rosMsg;
}

logging_ros2_msgs::msg::LatencyAggregate serialize(const std::string& identifier, const std::vector<slam::LatencyMeasurement>& events) {
  logging_ros2_msgs::msg::LatencyAggregate rosMsg;
  // TODO Latency measurements rely on a 'real' clock, and stamp the message with the current time.
  // Is this the right approach?
  rosMsg.stamp = serialize(std::chrono::system_clock::now());
  rosMsg.identifier = identifier;
  rosMsg.events.reserve(events.size());
  for (const auto& event : events) {
    rosMsg.events.push_back(serialize(event));
  }
  return rosMsg;
}

slam_ros2_msgs::msg::ExecutionStage serialize(const slam::ExecutionStage stage) {
  slam_ros2_msgs::msg::ExecutionStage rosMsg;
  switch (stage) {
    case slam::ExecutionStage::kUninitialized:
      rosMsg.value = slam_ros2_msgs::msg::ExecutionStage::UNINITIALIZED;
      break;
    case slam::ExecutionStage::kSearchingInitialGuess:
      rosMsg.value = slam_ros2_msgs::msg::ExecutionStage::SEARCHING_INITIAL_GUESS;
      break;
    case slam::ExecutionStage::kBootstrapMap:
      rosMsg.value = slam_ros2_msgs::msg::ExecutionStage::BOOTSTRAP_MAP;
      break;
    case slam::ExecutionStage::kActiveEstimation:
      rosMsg.value = slam_ros2_msgs::msg::ExecutionStage::ACTIVE_ESTIMATION;
      break;
    default:
      rosMsg.value = slam_ros2_msgs::msg::ExecutionStage::UNINITIALIZED;
      break;
  }
  return rosMsg;
}

slam_ros2_msgs::msg::FusionAnchoringMode serialize(const slam::FusionAnchoringMode fusionAnchoringMode) {
  slam_ros2_msgs::msg::FusionAnchoringMode rosMsg;
  switch (fusionAnchoringMode) {
    case slam::FusionAnchoringMode::kAutoAnchor:
      rosMsg.value = slam_ros2_msgs::msg::FusionAnchoringMode::AUTO_ANCHOR;
      break;
    case slam::FusionAnchoringMode::kExternalAnchor:
      rosMsg.value = slam_ros2_msgs::msg::FusionAnchoringMode::EXTERNAL_ANCHOR;
      break;
    default:
      rosMsg.value = slam_ros2_msgs::msg::FusionAnchoringMode::AUTO_ANCHOR;
      break;
  }
  return rosMsg;
}

slam_ros2_msgs::msg::FusionMaster serialize(const slam::FusionMaster fusionMaster) {
  slam_ros2_msgs::msg::FusionMaster rosMsg;
  switch (fusionMaster) {
    case slam::FusionMaster::kGnss:
      rosMsg.value = slam_ros2_msgs::msg::FusionMaster::GNSS;
      break;
    case slam::FusionMaster::kSlam:
      rosMsg.value = slam_ros2_msgs::msg::FusionMaster::SLAM;
      break;
    case slam::FusionMaster::kNone:
    default:
      rosMsg.value = slam_ros2_msgs::msg::FusionMaster::NONE;
      break;
  }
  return rosMsg;
}

slam_ros2_msgs::msg::GenericOperationMode serialize(const slam::GenericOperationMode operationMode) {
  slam_ros2_msgs::msg::GenericOperationMode rosMsg;
  switch (operationMode) {
    case slam::GenericOperationMode::kInactive:
      rosMsg.value = slam_ros2_msgs::msg::GenericOperationMode::INACTIVE;
      break;
    case slam::GenericOperationMode::kActive:
      rosMsg.value = slam_ros2_msgs::msg::GenericOperationMode::ACTIVE;
      break;
    default:
      rosMsg.value = slam_ros2_msgs::msg::GenericOperationMode::INACTIVE;
      break;
  }
  return rosMsg;
}

slam_ros2_msgs::msg::InitialGuessMethod serialize(const slam::InitialGuessMethod method) {
  slam_ros2_msgs::msg::InitialGuessMethod rosMsg;
  switch (method) {
    case slam::InitialGuessMethod::kNone:
      rosMsg.value = slam_ros2_msgs::msg::InitialGuessMethod::NONE;
      break;
    case slam::InitialGuessMethod::kIdentityTransform:
      rosMsg.value = slam_ros2_msgs::msg::InitialGuessMethod::IDENTITY_TRANSFORM;
      break;
    case slam::InitialGuessMethod::kIdentityTransformWithAhrsTilt:
      rosMsg.value = slam_ros2_msgs::msg::InitialGuessMethod::IDENTITY_TRANSFORM_WITH_AHRS_TILT;
      break;
    case slam::InitialGuessMethod::kIdentityTransformWithImuTilt:
      rosMsg.value = slam_ros2_msgs::msg::InitialGuessMethod::IDENTITY_TRANSFORM_WITH_IMU_TILT;
      break;
    case slam::InitialGuessMethod::kLastState:
      rosMsg.value = slam_ros2_msgs::msg::InitialGuessMethod::LAST_STATE;
      break;
    case slam::InitialGuessMethod::kManualPose:
      rosMsg.value = slam_ros2_msgs::msg::InitialGuessMethod::MANUAL_POSE;
      break;
    case slam::InitialGuessMethod::kGnss:
      rosMsg.value = slam_ros2_msgs::msg::InitialGuessMethod::GNSS;
      break;
    case slam::InitialGuessMethod::kVisualPlaceRecognition:
      rosMsg.value = slam_ros2_msgs::msg::InitialGuessMethod::VISUAL_PLACE_RECOGNITION;
      break;
    case slam::InitialGuessMethod::kPointCloudPlaceRecognition:
      rosMsg.value = slam_ros2_msgs::msg::InitialGuessMethod::POINT_CLOUD_PLACE_RECOGNITION;
      break;
    default:
      rosMsg.value = slam_ros2_msgs::msg::InitialGuessMethod::NONE;
      break;
  }
  return rosMsg;
}

slam_ros2_msgs::msg::LocalizationQuality serialize(const slam::behavior::LocalizationQuality quality) {
  slam_ros2_msgs::msg::LocalizationQuality rosMsg;
  switch (quality) {
    case slam::behavior::LocalizationQuality::kOk:
      rosMsg.value = slam_ros2_msgs::msg::LocalizationQuality::OK;
      break;
    case slam::behavior::LocalizationQuality::kDegradedScarceFeatures:
      rosMsg.value = slam_ros2_msgs::msg::LocalizationQuality::DEGRADED_SCARCE_FEATURES;
      break;
    case slam::behavior::LocalizationQuality::kDegradedSmallJump:
      rosMsg.value = slam_ros2_msgs::msg::LocalizationQuality::DEGRADED_SMALL_JUMP;
      break;
    case slam::behavior::LocalizationQuality::kRejectedRegistrationDivergence:
      rosMsg.value = slam_ros2_msgs::msg::LocalizationQuality::REJECTED_REGISTRATION_DIVERGENCE;
      break;
    case slam::behavior::LocalizationQuality::kRejectedLargeJump:
      rosMsg.value = slam_ros2_msgs::msg::LocalizationQuality::REJECTED_LARGE_JUMP;
      break;
    case slam::behavior::LocalizationQuality::kRejectedLargeVelocity:
      rosMsg.value = slam_ros2_msgs::msg::LocalizationQuality::REJECTED_LARGE_VELOCITY;
      break;
    case slam::behavior::LocalizationQuality::kRejectedUninitialized:
      rosMsg.value = slam_ros2_msgs::msg::LocalizationQuality::REJECTED_UNINITIALIZED;
      break;
    default:
      rosMsg.value = slam_ros2_msgs::msg::LocalizationQuality::REJECTED_UNINITIALIZED;
      break;
  }
  return rosMsg;
}

slam_ros2_msgs::msg::OperationMode serialize(const slam::OperationMode operationMode) {
  slam_ros2_msgs::msg::OperationMode rosMsg;
  switch (operationMode) {
    case slam::OperationMode::kInactive:
      rosMsg.value = slam_ros2_msgs::msg::OperationMode::INACTIVE;
      break;
    case slam::OperationMode::kLocalization:
      rosMsg.value = slam_ros2_msgs::msg::OperationMode::LOCALIZATION;
      break;
    case slam::OperationMode::kLocalizationAndMapping:
      rosMsg.value = slam_ros2_msgs::msg::OperationMode::LOCALIZATION_AND_MAPPING;
      break;
    case slam::OperationMode::kLocalizationMappingAndLoopClosure:
      rosMsg.value = slam_ros2_msgs::msg::OperationMode::LOCALIZATION_MAPPING_AND_LOOP_CLOSURE;
      break;
    default:
      rosMsg.value = slam_ros2_msgs::msg::OperationMode::INACTIVE;
      break;
  }
  return rosMsg;
}

slam_ros2_msgs::msg::MapIoStatus serialize(const slam::MapIoStatus mapIoStatus) {
  slam_ros2_msgs::msg::MapIoStatus rosMsg;
  switch (mapIoStatus) {
    case slam::MapIoStatus::kIdle:
      rosMsg.value = slam_ros2_msgs::msg::MapIoStatus::IDLE;
      break;
    case slam::MapIoStatus::kLoadingFromFile:
      rosMsg.value = slam_ros2_msgs::msg::MapIoStatus::LOADING_FROM_FILE;
      break;
    case slam::MapIoStatus::kSavingToFile:
      rosMsg.value = slam_ros2_msgs::msg::MapIoStatus::SAVING_TO_FILE;
      break;
    case slam::MapIoStatus::kOutOfCorePaging:
      rosMsg.value = slam_ros2_msgs::msg::MapIoStatus::OUT_OF_CORE_PAGING;
      break;
    default:
      rosMsg.value = slam_ros2_msgs::msg::MapIoStatus::IDLE;
      break;
  }
  return rosMsg;
}

file_handling_ros2_msgs::msg::FileErrorDescriptor serialize(const file_handling::FileErrorDescriptor& fileError) {
  file_handling_ros2_msgs::msg::FileErrorDescriptor rosMsg;
  switch (fileError.code_) {
    case file_handling::FileErrorDescriptor::Code::kOk:
      rosMsg.code = file_handling_ros2_msgs::msg::FileErrorDescriptor::OK;
      break;
    case file_handling::FileErrorDescriptor::Code::kInvalidRequest:
      rosMsg.code = file_handling_ros2_msgs::msg::FileErrorDescriptor::INVALID_REQUEST;
      break;
    case file_handling::FileErrorDescriptor::Code::kFileNotFound:
      rosMsg.code = file_handling_ros2_msgs::msg::FileErrorDescriptor::FILE_NOT_FOUND;
      break;
    case file_handling::FileErrorDescriptor::Code::kPermissionDenied:
      rosMsg.code = file_handling_ros2_msgs::msg::FileErrorDescriptor::PERMISSION_DENIED;
      break;
    case file_handling::FileErrorDescriptor::Code::kPathIsNotAFile:
      rosMsg.code = file_handling_ros2_msgs::msg::FileErrorDescriptor::PATH_IS_NOT_A_FILE;
      break;
    case file_handling::FileErrorDescriptor::Code::kMissingExtension:
      rosMsg.code = file_handling_ros2_msgs::msg::FileErrorDescriptor::MISSING_EXTENSION;
      break;
    case file_handling::FileErrorDescriptor::Code::kUnsupportedExtension:
      rosMsg.code = file_handling_ros2_msgs::msg::FileErrorDescriptor::UNSUPPORTED_EXTENSION;
      break;
    case file_handling::FileErrorDescriptor::Code::kFileReadError:
      rosMsg.code = file_handling_ros2_msgs::msg::FileErrorDescriptor::FILE_READ_ERROR;
      break;
    case file_handling::FileErrorDescriptor::Code::kMalformedFileContent:
      rosMsg.code = file_handling_ros2_msgs::msg::FileErrorDescriptor::MALFORMED_FILE_CONTENT;
      break;
    case file_handling::FileErrorDescriptor::Code::kInternalError:
      rosMsg.code = file_handling_ros2_msgs::msg::FileErrorDescriptor::INTERNAL_ERROR;
      break;
    default:
      rosMsg.code = file_handling_ros2_msgs::msg::FileErrorDescriptor::INTERNAL_ERROR;
      break;
  }
  rosMsg.details = fileError.details_;
  return rosMsg;
}

}  // namespace spatial_atlas::slam::ros2
