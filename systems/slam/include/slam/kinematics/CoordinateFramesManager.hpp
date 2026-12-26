#pragma once

#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "slam/data_structures/typedefs.hpp"

namespace spatial_atlas::slam {

using FrameTransformTable = std::unordered_map<std::string, TransformSe3>;

struct CoordinateFrames {
  // Robot
  std::string imuFrameId_{"imu"};
  std::string lidarFrameId_{"lidar"};
  std::string baseFrameId_{"base"};
  std::string gnss1FrameId_;
  std::string gnss2FrameId_;
  std::string estimationFrameId_{"estimation"};

  // Inertial
  std::string odometryFrameId_{"odom"};
  std::string mapFrameId_{"map"};
  std::string enuFrameId_;
  std::string utmFrameId_;
};

class CoordinateFramesManager {
 public:
  static CoordinateFramesManager& instance();

  const FrameTransformTable& setStaticTransformTable(const CoordinateFrames& coordinateFrames,
                                                     const FrameTransformTable& staticTransformTable);
  void clear();

  std::optional<TransformSe3> lookupStaticTransform(const std::string& parentFrameId, const std::string& childFrameId) const;

  CoordinateFrames coordinateFrames() const;

 private:
  mutable std::mutex mutex_;
  CoordinateFrames coordinateFrames_;
  FrameTransformTable staticTransformTable_;
};

}  // namespace spatial_atlas::slam
