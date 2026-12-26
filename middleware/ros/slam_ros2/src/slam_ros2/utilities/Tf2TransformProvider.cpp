#include "slam_ros2/utilities/Tf2TransformProvider.hpp"

#include <chrono>
#include <string>
#include <vector>

#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <logging/EventSink.hpp>

#include "slam_ros2/utilities/deserialization.hpp"

namespace spatial_atlas::slam::ros2 {

std::optional<slam::FrameTransformTable> Tf2TransformProvider::fetchTransforms(const slam::CoordinateFrames& coordinateFrames,
                                                                               const tf2_ros::Buffer& tfBuffer) const {
  slam::FrameTransformTable staticTransformTable;
  std::vector<std::string> robotFrameIds{coordinateFrames.imuFrameId_, coordinateFrames.lidarFrameId_, coordinateFrames.baseFrameId_,
                                         coordinateFrames.estimationFrameId_};
  if (!coordinateFrames.gnss1FrameId_.empty()) {
    robotFrameIds.push_back(coordinateFrames.gnss1FrameId_);
  }
  if (!coordinateFrames.gnss2FrameId_.empty()) {
    robotFrameIds.push_back(coordinateFrames.gnss2FrameId_);
  }
  for (const auto& parentFrameId : robotFrameIds) {
    for (const auto& childFrameId : robotFrameIds) {
      if (parentFrameId == childFrameId) {
        continue;
      }

      const auto transform = lookupFromTf(tfBuffer, parentFrameId, childFrameId, std::nullopt);
      if (!transform.has_value()) {
        continue;
      }
      staticTransformTable.insert_or_assign(slam::TransformSe3::buildTransformSymbol(parentFrameId, childFrameId), transform.value());
      const slam::TransformSe3 inverse = transform->inverse();
      staticTransformTable.insert_or_assign(slam::TransformSe3::buildTransformSymbol(childFrameId, parentFrameId), inverse);
    }
  }
  return staticTransformTable;
}

std::optional<slam::TransformSe3> Tf2TransformProvider::lookupFromTf(const tf2_ros::Buffer& tfBuffer, const std::string& parentFrameId,
                                                                     const std::string& childFrameId,
                                                                     const std::optional<slam::TimePoint>& stamp) {
  int64_t queryStampNanoseconds{0};
  if (stamp.has_value()) {
    queryStampNanoseconds = std::chrono::duration_cast<std::chrono::nanoseconds>(stamp->time_since_epoch()).count();
  }
  const tf2::TimePoint queryStamp{std::chrono::nanoseconds(queryStampNanoseconds)};

  try {
    const geometry_msgs::msg::TransformStamped tf{tfBuffer.lookupTransform(parentFrameId, childFrameId, queryStamp)};
    return deserialize(tf);
  } catch (const tf2::TransformException& exception) {
    logging::log(logging::EventSeverity::kWarning, "Failed tf2 lookup for '" + parentFrameId + "' <- '" + childFrameId + "' at " +
                                                       std::to_string(queryStampNanoseconds) + "ns: " + std::string(exception.what()));
    return std::nullopt;
  }
}

}  // namespace spatial_atlas::slam::ros2
