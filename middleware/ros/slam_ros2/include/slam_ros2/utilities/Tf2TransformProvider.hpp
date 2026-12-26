#pragma once

#include <optional>
#include <string>

#include <tf2_ros/buffer.h>

#include <slam/kinematics/CoordinateFramesManager.hpp>

namespace spatial_atlas::slam::ros2 {

class Tf2TransformProvider final {
 public:
  std::optional<slam::FrameTransformTable> fetchTransforms(const slam::CoordinateFrames& coordinateFrames,
                                                           const tf2_ros::Buffer& tfBuffer) const;

 private:
  static std::optional<slam::TransformSe3> lookupFromTf(const tf2_ros::Buffer& tfBuffer, const std::string& parentFrameId,
                                                        const std::string& childFrameId, const std::optional<slam::TimePoint>& stamp);
};

}  // namespace spatial_atlas::slam::ros2
