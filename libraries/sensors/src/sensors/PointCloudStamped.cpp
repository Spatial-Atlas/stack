#include "sensors/PointCloudStamped.hpp"

#include <sstream>

#include <logging/EventSink.hpp>
#include <logging/typedefs.hpp>

namespace spatial_atlas::sensors {

bool PointCloudStamped::concatenate(const PointCloudStamped& other) {
  if (frameId_ != other.frameId_) {
    std::ostringstream oss;
    oss << "Frame ID mismatch: this point cloud frame (" << frameId_ << ") does not match other point cloud frame (" << other.frameId_
        << ")";
    logging::log(EventSeverity::kWarning, oss.str());
    return false;
  }

  try {
    points_.concatenate(other.points_);
  } catch (const std::runtime_error& e) {
    logging::log(EventSeverity::kWarning, "Concatenation error: " + std::string(e.what()));
    return false;
  }

  // deallocate index grid, as we assume that concatenation breaks point cloud ordering
  if (points_.isOrganized()) {
    points_.deallocateIndexGrid();
  }

  return true;
}

bool PointCloudStamped::multiplyOnTheLeft(const TransformSe3& transform) {
  if (frameId_ != transform.childFrameId_) {
    std::ostringstream oss;
    oss << "Frame ID mismatch: Point cloud frame (" << frameId_ << ") does not match transform target frame (" << transform.childFrameId_
        << ")";
    logging::log(EventSeverity::kWarning, oss.str());
    return false;
  }

  if (frameId_ == transform.parentFrameId_) {
    logging::log(EventSeverity::kDebug, "Transform parent frame (" + transform.parentFrameId_ +
                                            ") is the same as the point cloud frame. No transformation applied.");
    return true;
  }

  // Convert transform to homogeneous transformation matrix
  const HomogeneousTransformationMatrix matrixTransform{TransformSe3::convertToHomogeneousTransformationMatrix(transform)};

  // Early return if the transformation is identity, as this is a common case and avoids unnecessary computations
  if (matrixTransform == HomogeneousTransformationMatrix::Identity()) {
    frameId_ = transform.parentFrameId_;
    logging::log(EventSeverity::kDebug, "Homogeneous transformation matrix is identity. No transformation applied.");
    return true;
  }

  // Apply transformation to each point in the point cloud
  Pm::RigidBodyTransformation rigidTransformation;

  if (!rigidTransformation.checkParameters(matrixTransform)) {
    {
      std::ostringstream oss;
      oss << "Invalid transformation parameters:\n" << matrixTransform;
      logging::log(EventSeverity::kWarning, oss.str());
    }
    {
      std::ostringstream oss;
      oss << "Original values: " << transform;
      logging::log(EventSeverity::kWarning, oss.str());
    }
    return false;
  }

  try {
    rigidTransformation.inPlaceCompute(matrixTransform, points_);
  } catch (const std::runtime_error& e) {
    logging::log(EventSeverity::kWarning, "Transformation error: " + std::string(e.what()));
    return false;
  }

  frameId_ = transform.parentFrameId_;

  return true;
}

PointCloudStamped::PointCloudStamped(TimePoint stamp, std::string frameId, DataPoints points)
    : stamp_(std::move(stamp)), frameId_(std::move(frameId)), points_(std::move(points)) {
}

std::ostream& operator<<(std::ostream& stream, const PointCloudStamped& pointCloud) {
  stream << "PointCloudStamped(stamp: " << logging::convertToString(pointCloud.stamp_)  // NOLINT
         << "\n Frame ID: " << pointCloud.frameId_                                      // NOLINT
         << "\n Point cloud size: " << pointCloud.points_.getNbPoints()                 // NOLINT
         << ")";                                                                        // NOLINT
  return stream;
}

}  // namespace spatial_atlas::sensors
