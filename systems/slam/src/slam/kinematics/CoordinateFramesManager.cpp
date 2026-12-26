#include "slam/kinematics/CoordinateFramesManager.hpp"

#include <queue>
#include <stdexcept>
#include <unordered_set>

namespace spatial_atlas::slam {

CoordinateFramesManager& CoordinateFramesManager::instance() {
  static CoordinateFramesManager instance;
  return instance;
}

const FrameTransformTable& CoordinateFramesManager::setStaticTransformTable(const CoordinateFrames& coordinateFrames,
                                                                            const FrameTransformTable& staticTransformTable) {
  std::lock_guard<std::mutex> lock(mutex_);

  coordinateFrames_ = coordinateFrames;
  staticTransformTable_.clear();
  for (const auto& transformEntry : staticTransformTable) {
    const TransformSe3& transform = transformEntry.second;
    staticTransformTable_.insert_or_assign(TransformSe3::buildTransformSymbol(transform.parentFrameId_, transform.childFrameId_),
                                           transform);
    staticTransformTable_.insert_or_assign(TransformSe3::buildTransformSymbol(transform.childFrameId_, transform.parentFrameId_),
                                           transform.inverse());
  }

  return staticTransformTable_;
}

std::optional<TransformSe3> CoordinateFramesManager::lookupStaticTransform(const std::string& parentFrameId,
                                                                           const std::string& childFrameId) const {
  std::lock_guard<std::mutex> lock(mutex_);

  if (parentFrameId == childFrameId) {
    return TransformSe3(parentFrameId, childFrameId, Vector3::Zero(), Quaternion::Identity());
  }

  const auto directIt = staticTransformTable_.find(TransformSe3::buildTransformSymbol(parentFrameId, childFrameId));
  if (directIt != staticTransformTable_.end()) {
    return directIt->second;
  }

  // If the transform is not found directly, perform a breadth-first search to find a path from parentFrameId to childFrameId.
  // TODO use a graph library, perform a shortest path search, and compute based on it.
  std::vector<std::string> searchableFrameIds{
      coordinateFrames_.imuFrameId_,  coordinateFrames_.lidarFrameId_,    coordinateFrames_.baseFrameId_,
      coordinateFrames_.baseFrameId_, coordinateFrames_.odometryFrameId_, coordinateFrames_.mapFrameId_,
  };
  if (!coordinateFrames_.gnss1FrameId_.empty()) {
    searchableFrameIds.push_back(coordinateFrames_.gnss1FrameId_);
  }
  if (!coordinateFrames_.gnss2FrameId_.empty()) {
    searchableFrameIds.push_back(coordinateFrames_.gnss2FrameId_);
  }
  if (!coordinateFrames_.enuFrameId_.empty()) {
    searchableFrameIds.push_back(coordinateFrames_.enuFrameId_);
  }
  if (!coordinateFrames_.utmFrameId_.empty()) {
    searchableFrameIds.push_back(coordinateFrames_.utmFrameId_);
  }
  std::queue<TransformSe3> queue;
  queue.emplace(parentFrameId, parentFrameId, Vector3::Zero(), Quaternion::Identity());

  std::unordered_set<std::string> visited;
  visited.insert(parentFrameId);

  while (!queue.empty()) {
    const TransformSe3 currentTransform = queue.front();
    queue.pop();
    const std::string& currentFrameId = currentTransform.childFrameId_;

    for (const auto& nextFrameId : searchableFrameIds) {
      if (nextFrameId == currentFrameId || visited.count(nextFrameId) > 0U) {
        continue;
      }

      const auto edgeIt = staticTransformTable_.find(TransformSe3::buildTransformSymbol(currentFrameId, nextFrameId));
      if (edgeIt == staticTransformTable_.end()) {
        continue;
      }

      const TransformSe3 composedTransform = currentTransform * edgeIt->second;
      if (nextFrameId == childFrameId) {
        return composedTransform;
      }

      visited.insert(nextFrameId);
      queue.push(composedTransform);
    }
  }

  return std::nullopt;
}

CoordinateFrames CoordinateFramesManager::coordinateFrames() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return coordinateFrames_;
}

void CoordinateFramesManager::clear() {
  std::lock_guard<std::mutex> lock(mutex_);
  staticTransformTable_.clear();
  coordinateFrames_ = CoordinateFrames();
}

}  // namespace spatial_atlas::slam
