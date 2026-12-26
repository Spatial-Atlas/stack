#include "slam_ros2/utilities/deserialization.hpp"

#include <cmath>
#include <cstdint>
#include <limits>

#include <gps_msgs/msg/gps_status.hpp>
#include <logging/EventSink.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>

#include <pointmatcher_ros/RosPointCloud2Deserializer.h>

#include <slam/data_structures/typedefs.hpp>
#include <slam/gnss/gnss_utilities.hpp>

namespace spatial_atlas::slam::ros2 {

file_handling::FileErrorDescriptor deserialize(const file_handling_ros2_msgs::msg::FileErrorDescriptor& fileErrorMsg) {
  file_handling::FileErrorDescriptor::Code code = file_handling::FileErrorDescriptor::Code::kInternalError;
  switch (fileErrorMsg.code) {
    case file_handling_ros2_msgs::msg::FileErrorDescriptor::OK:
      code = file_handling::FileErrorDescriptor::Code::kOk;
      break;
    case file_handling_ros2_msgs::msg::FileErrorDescriptor::INVALID_REQUEST:
      code = file_handling::FileErrorDescriptor::Code::kInvalidRequest;
      break;
    case file_handling_ros2_msgs::msg::FileErrorDescriptor::FILE_NOT_FOUND:
      code = file_handling::FileErrorDescriptor::Code::kFileNotFound;
      break;
    case file_handling_ros2_msgs::msg::FileErrorDescriptor::PERMISSION_DENIED:
      code = file_handling::FileErrorDescriptor::Code::kPermissionDenied;
      break;
    case file_handling_ros2_msgs::msg::FileErrorDescriptor::PATH_IS_NOT_A_FILE:
      code = file_handling::FileErrorDescriptor::Code::kPathIsNotAFile;
      break;
    case file_handling_ros2_msgs::msg::FileErrorDescriptor::MISSING_EXTENSION:
      code = file_handling::FileErrorDescriptor::Code::kMissingExtension;
      break;
    case file_handling_ros2_msgs::msg::FileErrorDescriptor::UNSUPPORTED_EXTENSION:
      code = file_handling::FileErrorDescriptor::Code::kUnsupportedExtension;
      break;
    case file_handling_ros2_msgs::msg::FileErrorDescriptor::FILE_READ_ERROR:
      code = file_handling::FileErrorDescriptor::Code::kFileReadError;
      break;
    case file_handling_ros2_msgs::msg::FileErrorDescriptor::MALFORMED_FILE_CONTENT:
      code = file_handling::FileErrorDescriptor::Code::kMalformedFileContent;
      break;
    case file_handling_ros2_msgs::msg::FileErrorDescriptor::INTERNAL_ERROR:
      code = file_handling::FileErrorDescriptor::Code::kInternalError;
      break;
    default:
      break;
  }

  return file_handling::FileErrorDescriptor{
      .code_ = code,
      .details_ = fileErrorMsg.details,
  };
}

std::optional<slam::GnssUtmHemisphere> deserializeUtmHemisphere(const uint8_t hemisphere) {
  if (hemisphere == geodetic_ros2_msgs::msg::UtmPosition::HEMISPHERE_NORTH) {
    return slam::GnssUtmHemisphere::kNorth;
  }
  if (hemisphere == geodetic_ros2_msgs::msg::UtmPosition::HEMISPHERE_SOUTH) {
    return slam::GnssUtmHemisphere::kSouth;
  }
  return std::nullopt;
}

slam::GnssFixType decodeGnssFixType(const sensor_msgs::msg::NavSatFix& gnssMsg) {
  switch (gnssMsg.status.status) {
    case sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX:
      return slam::GnssFixType::kNoFix;
    case sensor_msgs::msg::NavSatStatus::STATUS_FIX:
      return slam::GnssFixType::kFix;
    case sensor_msgs::msg::NavSatStatus::STATUS_SBAS_FIX:
      return slam::GnssFixType::kSbasFix;
    case sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX:
      return slam::GnssFixType::kGbasFix;
    default:
      return slam::GnssFixType::kUnknown;
  }
}

slam::GnssFixType decodeGnssFixType(const gps_msgs::msg::GPSFix& gnssMsg) {
  switch (gnssMsg.status.status) {
    case gps_msgs::msg::GPSStatus::STATUS_NO_FIX:
      return slam::GnssFixType::kNoFix;
    case gps_msgs::msg::GPSStatus::STATUS_FIX:
      return slam::GnssFixType::kFix;
    case gps_msgs::msg::GPSStatus::STATUS_SBAS_FIX:
      return slam::GnssFixType::kSbasFix;
    case gps_msgs::msg::GPSStatus::STATUS_GBAS_FIX:
      return slam::GnssFixType::kGbasFix;
    case gps_msgs::msg::GPSStatus::STATUS_DGPS_FIX:
      return slam::GnssFixType::kDgpsFix;
    case gps_msgs::msg::GPSStatus::STATUS_RTK_FLOAT:
      return slam::GnssFixType::kRtkFloat;
    case gps_msgs::msg::GPSStatus::STATUS_RTK_FIX:
      return slam::GnssFixType::kRtkFix;
    default:
      return slam::GnssFixType::kUnknown;
  }
}

slam::TimePoint deserialize(const rclcpp::Time& rosTime) {
  return slam::TimePoint(std::chrono::nanoseconds(rosTime.nanoseconds()));
}

slam::TransformSe3 deserialize(const geometry_msgs::msg::TransformStamped& transformMsg) {
  const slam::Vector3 translation(transformMsg.transform.translation.x, transformMsg.transform.translation.y,
                                  transformMsg.transform.translation.z);
  const slam::Quaternion rotation(transformMsg.transform.rotation.w, transformMsg.transform.rotation.x, transformMsg.transform.rotation.y,
                                  transformMsg.transform.rotation.z);

  return slam::TransformSe3(transformMsg.header.frame_id, transformMsg.child_frame_id, translation, rotation.normalized());
}

std::optional<slam::TransformSe3> deserialize(const geometry_msgs::msg::PoseStamped& poseMsg, const std::string& childFrameId) {
  if (poseMsg.header.frame_id.empty() || childFrameId.empty()) {
    logging::log(logging::EventSeverity::kWarning, "PoseStamped message has an empty parent or child frame ID.");
    return std::nullopt;
  }

  const slam::Vector3 translation(poseMsg.pose.position.x, poseMsg.pose.position.y, poseMsg.pose.position.z);
  const slam::Quaternion rotation(poseMsg.pose.orientation.w, poseMsg.pose.orientation.x, poseMsg.pose.orientation.y,
                                  poseMsg.pose.orientation.z);
  const auto rotationSquaredNorm = rotation.squaredNorm();
  if (!translation.allFinite() || !rotation.coeffs().allFinite() || !std::isfinite(rotationSquaredNorm) ||
      rotationSquaredNorm <= std::numeric_limits<slam::FloatingPointType>::epsilon()) {
    logging::log(logging::EventSeverity::kWarning, "PoseStamped message contains an invalid position or orientation.");
    return std::nullopt;
  }

  return slam::TransformSe3(poseMsg.header.frame_id, childFrameId, translation, rotation);
}

std::optional<slam::GnssPoseUtm> deserialize(const geodetic_ros2_msgs::msg::UtmPoseStamped& utmPoseMsg) {
  if (utmPoseMsg.parent_frame_id.empty() || utmPoseMsg.child_frame_id.empty()) {
    logging::log(logging::EventSeverity::kWarning, "UTM pose message has empty parent_frame_id or child_frame_id.");
    return std::nullopt;
  }
  if (!std::isfinite(utmPoseMsg.utm_position.easting_m) || !std::isfinite(utmPoseMsg.utm_position.northing_m) ||
      !std::isfinite(utmPoseMsg.utm_position.altitude_m)) {
    logging::log(logging::EventSeverity::kWarning, "UTM pose message has non-finite easting/northing/altitude.");
    return std::nullopt;
  }
  const auto hemisphere = deserializeUtmHemisphere(utmPoseMsg.utm_position.hemisphere);
  if (!hemisphere.has_value()) {
    logging::log(logging::EventSeverity::kWarning, "UTM pose message has invalid hemisphere enum value.");
    return std::nullopt;
  }

  slam::Quaternion rotation(utmPoseMsg.orientation.w, utmPoseMsg.orientation.x, utmPoseMsg.orientation.y, utmPoseMsg.orientation.z);
  static constexpr slam::FloatingPointType kMinimumQuaternionNorm{1e-6F};
  const slam::FloatingPointType quaternionNorm{rotation.norm()};
  if (!std::isfinite(quaternionNorm) || quaternionNorm < kMinimumQuaternionNorm) {
    logging::log(logging::EventSeverity::kWarning, "UTM pose message has invalid orientation quaternion.");
    return std::nullopt;
  }
  rotation.normalize();

  const slam::GnssUtmPosition p_utm_robot{
      .zone_ = utmPoseMsg.utm_position.zone,
      .hemisphere_ = hemisphere.value(),
      .eastingMeters_ = utmPoseMsg.utm_position.easting_m,
      .northingMeters_ = utmPoseMsg.utm_position.northing_m,
      .altitudeMeters_ = utmPoseMsg.utm_position.altitude_m,
  };
  return slam::GnssPoseUtm(deserialize(utmPoseMsg.stamp), utmPoseMsg.parent_frame_id, utmPoseMsg.child_frame_id, p_utm_robot, rotation);
}

std::optional<TrajPoint> deserialize(const kinematics_ros2_msgs::msg::TrajPoint& trajPointMsg) {
  if (trajPointMsg.parent_frame_id.empty() || trajPointMsg.child_frame_id.empty()) {
    logging::log(logging::EventSeverity::kWarning, "TrajPoint message has empty parent_frame_id or child_frame_id.");
    return std::nullopt;
  }

  slam::Quaternion rotation(trajPointMsg.orientation.w, trajPointMsg.orientation.x, trajPointMsg.orientation.y, trajPointMsg.orientation.z);
  static constexpr slam::FloatingPointType kMinimumQuaternionNorm{1e-6F};
  const slam::FloatingPointType quaternionNorm{rotation.norm()};
  if (!std::isfinite(quaternionNorm) || quaternionNorm < kMinimumQuaternionNorm) {
    logging::log(logging::EventSeverity::kWarning, "TrajPoint message has invalid orientation quaternion.");
    return std::nullopt;
  }
  rotation.normalize();

  const slam::Vector3 translation(trajPointMsg.position.x, trajPointMsg.position.y, trajPointMsg.position.z);
  const slam::Vector3 linearVelocity(trajPointMsg.linear_velocity.x, trajPointMsg.linear_velocity.y, trajPointMsg.linear_velocity.z);
  const slam::Vector3 angularVelocity(trajPointMsg.angular_velocity.x, trajPointMsg.angular_velocity.y, trajPointMsg.angular_velocity.z);
  const slam::Vector3 accelerometerBias(trajPointMsg.accelerometer_bias.x, trajPointMsg.accelerometer_bias.y,
                                        trajPointMsg.accelerometer_bias.z);
  const slam::Vector3 gyroscopeBias(trajPointMsg.gyroscope_bias.x, trajPointMsg.gyroscope_bias.y, trajPointMsg.gyroscope_bias.z);

  return TrajPoint(deserialize(trajPointMsg.stamp), trajPointMsg.parent_frame_id, trajPointMsg.child_frame_id, translation, rotation,
                   linearVelocity, angularVelocity, accelerometerBias, gyroscopeBias);
}

std::optional<slam::ImuStamped> deserialize(const sensor_msgs::msg::Imu& imuMsg) {
  try {
    slam::TimePoint stamp{deserialize(imuMsg.header.stamp)};
    std::string frameId{imuMsg.header.frame_id};
    slam::Vector3 acceleration(imuMsg.linear_acceleration.x, imuMsg.linear_acceleration.y, imuMsg.linear_acceleration.z);
    slam::Vector3 angularVelocity(imuMsg.angular_velocity.x, imuMsg.angular_velocity.y, imuMsg.angular_velocity.z);
    slam::Quaternion orientation(imuMsg.orientation.w, imuMsg.orientation.x, imuMsg.orientation.y, imuMsg.orientation.z);

    static constexpr slam::FloatingPointType kMinimumQuaternionNorm{1e-6F};
    const slam::FloatingPointType quaternionNorm{orientation.norm()};
    if (!std::isfinite(quaternionNorm) || quaternionNorm < kMinimumQuaternionNorm) {
      orientation = slam::Quaternion(slam::ImuStamped::kNaN_, slam::ImuStamped::kNaN_, slam::ImuStamped::kNaN_, slam::ImuStamped::kNaN_);
      // logging::log(logging::EventSeverity::kDebug, "IMU message contains invalid orientation quaternion. Replacing with NaN
      // quaternion.");
    } else {
      orientation.normalize();
    }

    return slam::ImuStamped(std::move(stamp), std::move(frameId), std::move(acceleration), std::move(angularVelocity),
                            std::move(orientation));
  } catch (const std::exception& e) {
    logging::log(logging::EventSeverity::kWarning, "Failed to deserialize IMU message: " + std::string(e.what()));
    return std::nullopt;
  }
}

std::optional<slam::GnssLlaStamped> deserialize(const sensor_msgs::msg::NavSatFix& gnssMsg) {
  if (!std::isfinite(gnssMsg.latitude) || !std::isfinite(gnssMsg.longitude) || !std::isfinite(gnssMsg.altitude)) {
    logging::log(logging::EventSeverity::kWarning, "GNSS message contains non-finite latitude/longitude/altitude. Message is invalid.");
    return std::nullopt;
  }

  if (gnssMsg.header.frame_id.empty()) {
    logging::log(logging::EventSeverity::kWarning, "GNSS message has empty frame_id. Message is invalid.");
    return std::nullopt;
  }

  const slam::GnssFixType fixType = decodeGnssFixType(gnssMsg);
  if (fixType == slam::GnssFixType::kUnknown) {
    logging::log(logging::EventSeverity::kWarning, "GNSS NavSatFix message has unsupported/unknown fix status. Message is invalid.");
    return std::nullopt;
  }

  slam::GeoCovarianceMatrix positionCovariance{slam::GeoCovarianceMatrix::Identity()};
  if (gnssMsg.position_covariance_type != sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN) {
    positionCovariance << gnssMsg.position_covariance[0],  // NOLINT
        gnssMsg.position_covariance[1],                    // NOLINT
        gnssMsg.position_covariance[2],                    // NOLINT
        gnssMsg.position_covariance[3],                    // NOLINT
        gnssMsg.position_covariance[4],                    // NOLINT
        gnssMsg.position_covariance[5],                    // NOLINT
        gnssMsg.position_covariance[6],                    // NOLINT
        gnssMsg.position_covariance[7],                    // NOLINT
        gnssMsg.position_covariance[8];                    // NOLINT
  }

  return slam::GnssLlaStamped(deserialize(gnssMsg.header.stamp), gnssMsg.header.frame_id, gnssMsg.latitude, gnssMsg.longitude,
                              gnssMsg.altitude, fixType, positionCovariance);
}

std::optional<slam::GnssLlaStamped> deserialize(const gps_msgs::msg::GPSFix& gnssMsg) {
  if (!std::isfinite(gnssMsg.latitude) || !std::isfinite(gnssMsg.longitude) || !std::isfinite(gnssMsg.altitude)) {
    logging::log(logging::EventSeverity::kWarning, "GNSS message contains non-finite latitude/longitude/altitude. Message is invalid.");
    return std::nullopt;
  }

  if (gnssMsg.header.frame_id.empty()) {
    logging::log(logging::EventSeverity::kWarning, "GNSS message has empty frame_id. Message is invalid.");
    return std::nullopt;
  }

  const slam::GnssFixType fixType = decodeGnssFixType(gnssMsg);
  if (fixType == slam::GnssFixType::kUnknown) {
    logging::log(logging::EventSeverity::kWarning, "GNSS GPSFix message has unsupported/unknown fix status. Message is invalid.");
    return std::nullopt;
  }

  slam::GeoCovarianceMatrix positionCovariance{slam::GeoCovarianceMatrix::Identity()};
  if (gnssMsg.position_covariance_type != gps_msgs::msg::GPSFix::COVARIANCE_TYPE_UNKNOWN) {
    positionCovariance << gnssMsg.position_covariance[0],  // NOLINT
        gnssMsg.position_covariance[1],                    // NOLINT
        gnssMsg.position_covariance[2],                    // NOLINT
        gnssMsg.position_covariance[3],                    // NOLINT
        gnssMsg.position_covariance[4],                    // NOLINT
        gnssMsg.position_covariance[5],                    // NOLINT
        gnssMsg.position_covariance[6],                    // NOLINT
        gnssMsg.position_covariance[7],                    // NOLINT
        gnssMsg.position_covariance[8];                    // NOLINT
  }

  return slam::GnssLlaStamped(deserialize(gnssMsg.header.stamp), gnssMsg.header.frame_id, gnssMsg.latitude, gnssMsg.longitude,
                              gnssMsg.altitude, fixType, positionCovariance);
}

std::optional<slam::GeodeticFrameMetadata> deserialize(const geodetic_ros2_msgs::msg::GeodeticFrameMetadata& metadataMsg) {
  if (metadataMsg.crs.empty()) {
    logging::log(logging::EventSeverity::kWarning, "Geodetic metadata message has empty CRS. Message is invalid.");
    return std::nullopt;
  }
  if (metadataMsg.datum.empty()) {
    logging::log(logging::EventSeverity::kWarning, "Geodetic metadata message has empty datum. Message is invalid.");
    return std::nullopt;
  }
  if (metadataMsg.vertical_datum.empty()) {
    logging::log(logging::EventSeverity::kWarning, "Geodetic metadata message has empty vertical datum. Message is invalid.");
    return std::nullopt;
  }

  if (!std::isfinite(metadataMsg.t_lla_enu.latitude_deg) || !std::isfinite(metadataMsg.t_lla_enu.longitude_deg) ||
      !std::isfinite(metadataMsg.t_lla_enu.altitude_m)) {
    logging::log(logging::EventSeverity::kWarning, "Geodetic metadata message contains non-finite ENU origin coordinates.");
    return std::nullopt;
  }

  const slam::GnssLlaStamped llaGnssAtEnuOrigin(deserialize(metadataMsg.stamp), "enu", metadataMsg.t_lla_enu.latitude_deg,
                                                metadataMsg.t_lla_enu.longitude_deg, metadataMsg.t_lla_enu.altitude_m,
                                                slam::GnssFixType::kFix);
  slam::GeodeticFrameMetadata geodeticFrameMetadata = slam::gnss::initializeGeodeticFrameMetadata(llaGnssAtEnuOrigin);
  return geodeticFrameMetadata;
}

std::optional<slam::GeodeticAnchor> deserialize(const slam_ros2_msgs::msg::GeodeticAnchor& geodeticAnchorMsg) {
  const auto geodeticFrameMetadata = deserialize(geodeticAnchorMsg.geodetic_frame_metadata);
  if (!geodeticFrameMetadata.has_value()) {
    logging::log(logging::EventSeverity::kWarning, "GeodeticAnchor message contains invalid geodetic_frame_metadata.");
    return std::nullopt;
  }
  const auto T_enu_map = deserialize(geodeticAnchorMsg.t_enu_map);

  return slam::GeodeticAnchor{
      .geodeticFrameMetadata_ = geodeticFrameMetadata.value(),
      .T_enu_map_ = T_enu_map,
  };
}

std::optional<PointCloudStamped> deserialize(const sensor_msgs::msg::PointCloud2& pointCloudMsg) {
  try {
    slam::TimePoint stamp{deserialize(pointCloudMsg.header.stamp)};
    std::string frameId{pointCloudMsg.header.frame_id};
    slam::DataPoints pointCloud{pointmatcher_ros::RosPointCloud2Deserializer<slam::FloatingPointType>::deserialize(pointCloudMsg)};

    return PointCloudStamped(std::move(stamp), std::move(frameId), std::move(pointCloud));
  } catch (const std::exception& e) {
    logging::log(logging::EventSeverity::kWarning, "Failed to deserialize PointCloud2 message: " + std::string(e.what()));
    return std::nullopt;
  }
}

std::optional<slam::OperationMode> deserialize(const slam_ros2_msgs::msg::OperationMode& operationModeMsg) {
  switch (operationModeMsg.value) {
    case slam_ros2_msgs::msg::OperationMode::INACTIVE:
      return slam::OperationMode::kInactive;
    case slam_ros2_msgs::msg::OperationMode::LOCALIZATION:
      return slam::OperationMode::kLocalization;
    case slam_ros2_msgs::msg::OperationMode::LOCALIZATION_AND_MAPPING:
      return slam::OperationMode::kLocalizationAndMapping;
    case slam_ros2_msgs::msg::OperationMode::LOCALIZATION_MAPPING_AND_LOOP_CLOSURE:
      return slam::OperationMode::kLocalizationMappingAndLoopClosure;
    default:
      return std::nullopt;
  }
}

std::optional<slam::FusionAnchoringMode> deserialize(const slam_ros2_msgs::msg::FusionAnchoringMode& anchoringModeMsg) {
  switch (anchoringModeMsg.value) {
    case slam_ros2_msgs::msg::FusionAnchoringMode::AUTO_ANCHOR:
      return slam::FusionAnchoringMode::kAutoAnchor;
    case slam_ros2_msgs::msg::FusionAnchoringMode::EXTERNAL_ANCHOR:
      return slam::FusionAnchoringMode::kExternalAnchor;
    default:
      return std::nullopt;
  }
}

std::optional<slam::GenericOperationMode> deserialize(const slam_ros2_msgs::msg::GenericOperationMode& operationModeMsg) {
  switch (operationModeMsg.value) {
    case slam_ros2_msgs::msg::GenericOperationMode::INACTIVE:
      return slam::GenericOperationMode::kInactive;
    case slam_ros2_msgs::msg::GenericOperationMode::ACTIVE:
      return slam::GenericOperationMode::kActive;
    default:
      return std::nullopt;
  }
}

std::optional<slam::InitialGuessMethod> deserialize(const slam_ros2_msgs::msg::InitialGuessMethod& initialGuessMethodMsg) {
  switch (initialGuessMethodMsg.value) {
    case slam_ros2_msgs::msg::InitialGuessMethod::NONE:
      return slam::InitialGuessMethod::kNone;
    case slam_ros2_msgs::msg::InitialGuessMethod::IDENTITY_TRANSFORM:
      return slam::InitialGuessMethod::kIdentityTransform;
    case slam_ros2_msgs::msg::InitialGuessMethod::IDENTITY_TRANSFORM_WITH_AHRS_TILT:
      return slam::InitialGuessMethod::kIdentityTransformWithAhrsTilt;
    case slam_ros2_msgs::msg::InitialGuessMethod::IDENTITY_TRANSFORM_WITH_IMU_TILT:
      return slam::InitialGuessMethod::kIdentityTransformWithImuTilt;
    case slam_ros2_msgs::msg::InitialGuessMethod::LAST_STATE:
      return slam::InitialGuessMethod::kLastState;
    case slam_ros2_msgs::msg::InitialGuessMethod::MANUAL_POSE:
      return slam::InitialGuessMethod::kManualPose;
    case slam_ros2_msgs::msg::InitialGuessMethod::GNSS:
      return slam::InitialGuessMethod::kGnss;
    case slam_ros2_msgs::msg::InitialGuessMethod::VISUAL_PLACE_RECOGNITION:
      return slam::InitialGuessMethod::kVisualPlaceRecognition;
    case slam_ros2_msgs::msg::InitialGuessMethod::POINT_CLOUD_PLACE_RECOGNITION:
      return slam::InitialGuessMethod::kPointCloudPlaceRecognition;
    default:
      return std::nullopt;
  }
}

}  // namespace spatial_atlas::slam::ros2
