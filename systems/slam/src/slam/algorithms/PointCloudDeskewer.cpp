#include "slam/algorithms/PointCloudDeskewer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <numeric>
#include <vector>

#include <logging/EventSink.hpp>

#include <kinematics_cpp/TrajPoint.hpp>

namespace spatial_atlas::slam::algorithms {

TimePoint addSecondsToTimePoint(const TimePoint& base, const FloatingPointType seconds) {
  const auto durationSeconds = std::chrono::duration<double>(seconds);
  const auto durationNanoseconds = std::chrono::duration_cast<std::chrono::nanoseconds>(durationSeconds);
  return base + durationNanoseconds;
}

void transformPointToScanBegin(DataPoints& pointCloud, const DataPoints::Index pointIndex, const TrajPoint& TrajP_scanBegin_point) {
  // Convert point from robot frame at point timestamp to scan-begin frame:
  // p_scanBegin = R_scanBegin_point * p_point + t_scanBegin_point
  const Matrix33 R_scanBegin_point{TrajP_scanBegin_point.rotation_.toRotationMatrix()};
  const Vector3& t_scanBegin_point{TrajP_scanBegin_point.translation_};
  pointCloud.features.block(0, pointIndex, 3, 1) = R_scanBegin_point * pointCloud.features.block(0, pointIndex, 3, 1) + t_scanBegin_point;
}

bool PointCloudDeskewer::configure(Parameters parameters, ImuForwardIntegrator::Parameters imuIntegratorParameters) {
  if (parameters.minNumberOfImuSamples_ == 0U) {
    logging::log(EventSeverity::kWarning, "Failed to configure PointCloudDeskewer: minNumberOfImuSamples must be > 0.");
    return false;
  }

  if (!imuForwardIntegrator_.configure(imuIntegratorParameters)) {
    logging::log(EventSeverity::kWarning, "Failed to configure IMU forward integrator for point cloud deskewing.");
    return false;
  }

  parameters_ = std::move(parameters);
  return true;
}

void PointCloudDeskewer::sortPointCloudByTimeInPlace(PointCloudStamped& pointCloud) const {
  auto& cloud = pointCloud.points_;
  const DataPoints::Index pointCount{cloud.getNbPoints()};

  // Deallocate index grid if present.
  if (cloud.isOrganized()) {
    cloud.deallocateIndexGrid();
  }

  // Create an array of indices.
  std::vector<DataPoints::Index> sortedIndices(static_cast<std::size_t>(pointCount));
  std::iota(sortedIndices.begin(), sortedIndices.end(), static_cast<DataPoints::Index>(0));

  // Sort indices by time.
  const auto descriptorView = cloud.getDescriptorViewByName(parameters_.timeDescriptorName_);
  std::stable_sort(sortedIndices.begin(), sortedIndices.end(), [&](const DataPoints::Index lhs, const DataPoints::Index rhs) {
    return descriptorView(0, lhs) < descriptorView(0, rhs);
  });

  // Swap points based on sorted indices.
  Pm::Matrix sortedFeatures(cloud.features.rows(), pointCount);
  Pm::Matrix sortedDescriptors(cloud.descriptors.rows(), pointCount);
  for (DataPoints::Index i = 0; i < pointCount; ++i) {
    const auto sourceIndex = sortedIndices[static_cast<std::size_t>(i)];
    sortedFeatures.col(i) = cloud.features.col(sourceIndex);
    sortedDescriptors.col(i) = cloud.descriptors.col(sourceIndex);
  }

  cloud.features.swap(sortedFeatures);
  cloud.descriptors.swap(sortedDescriptors);
}

std::optional<Trajectory> PointCloudDeskewer::deskewInPlace(const ImuBuffer& imuBuffer, PointCloudStamped& pointCloud) const {
  Trajectory propagationTrajectory;

  if (!pointCloud.points_.descriptorExists(parameters_.timeDescriptorName_, 1)) {
    logging::log(EventSeverity::kWarning,
                 "Descriptor '" + parameters_.timeDescriptorName_ + "' does not exist or does not have the required dimension of 1.");
    return std::nullopt;
  }

  const DataPoints::Index pointCount{pointCloud.points_.getNbPoints()};
  if (pointCount == 0) {
    logging::log(EventSeverity::kDebug, "Skipping point cloud deskew: point cloud is empty.");
    return std::nullopt;
  }

  // Sort points by time ahead of deskewing.
  sortPointCloudByTimeInPlace(pointCloud);

  // Compute scan begin and end times from point timestamps.
  // Points are expected to be sorted by time, so the first and last point timestamps are used.
  auto timeView = pointCloud.points_.getDescriptorViewByName(parameters_.timeDescriptorName_);
  const FloatingPointType firstPointRelativeTimeSeconds{timeView(0, 0)};
  const FloatingPointType lastPointRelativeTimeSeconds{timeView(0, pointCount - 1)};
  const FloatingPointType scanDurationSec{lastPointRelativeTimeSeconds - firstPointRelativeTimeSeconds};
  if (scanDurationSec == 0.0) {
    logging::log(EventSeverity::kDebug, "Skipping point cloud deskew: all points have the same timestamp.");
    return std::nullopt;
  }

  // Consider the anchor point of the scan in the computation.
  const TimePoint scanBeginStamp{(parameters_.anchorTime_ == AnchorTime::kStartScan)                 // NOLINT
                                     ? pointCloud.stamp_                                             // NOLINT
                                     : addSecondsToTimePoint(pointCloud.stamp_, -scanDurationSec)};  // NOLINT
  const TimePoint scanFinishStamp{addSecondsToTimePoint(scanBeginStamp, scanDurationSec)};

  // Extract the IMU window for the scan, including left/right brackets when available.
  const auto imuInRange = imuBuffer.findMeasurementsInRange(scanBeginStamp, scanFinishStamp, ImuBuffer::BoundaryPolicy::kWithBothBrackets);
  if (imuInRange.size() < parameters_.minNumberOfImuSamples_) {
    logging::log(EventSeverity::kWarning, "Skipping point cloud deskew: not enough IMU measurements in propagation window. Required: " +
                                              std::to_string(parameters_.minNumberOfImuSamples_) +
                                              ", available: " + std::to_string(imuInRange.size()) + ".");
    return std::nullopt;
  }
  if (imuInRange.front().stamp_ > scanBeginStamp) {
    logging::log(EventSeverity::kDebug,
                 "Point cloud deskewing has no IMU left bracket at scan start. Continuing with first in-range IMU sample.");
  }

  const TrajPoint init_TrajPoint_scanBegin_robot{scanBeginStamp, pointCloud.frameId_, pointCloud.frameId_};

  // Propagate IMU and point poses from scan start across each IMU interval.
  // The returned trajectory uses the point-cloud frame (typically base frame in SlamManager) as parent/child frame IDs.
  propagationTrajectory.setMaxSize(imuInRange.size() + 1U);
  if (!propagationTrajectory.add(init_TrajPoint_scanBegin_robot)) {
    logging::log(EventSeverity::kDebug, "Failed to initialize point cloud deskewing trajectory.");
    return std::nullopt;
  }

  DataPoints::Index pointIndex{0};
  for (std::size_t imuIdx{0}; imuIdx < imuInRange.size() - 1; ++imuIdx) {
    const auto& currImu = imuInRange[imuIdx];
    const auto& nextImu = imuInRange[imuIdx + 1];

    // Compute the segment start and end times
    const TimePoint segmentStartTime{std::max(currImu.stamp_, scanBeginStamp)};
    const TimePoint segmentEndTime{std::min(nextImu.stamp_, scanFinishStamp)};
    if (segmentEndTime <= segmentStartTime) {
      continue;
    }

    const Vector3& Omega_segmentStart{currImu.angularVelocity_};
    const Vector3& Accel_segmentStart{parameters_.useAccelerationForDeskewing_ ? currImu.acceleration_ : Vector3::Zero()};

    // Extract state at segment begin.
    const TrajPoint& prevTrajP_scanBegin_segmentStart{propagationTrajectory.points().back()};

    // Propagate pose to segment end.
    TrajPoint TrajP_scanBegin_segmentEnd{prevTrajP_scanBegin_segmentStart};
    if (segmentEndTime > currImu.stamp_ &&
        !imuForwardIntegrator_.integrateMeasurement(Omega_segmentStart, Accel_segmentStart, currImu.stamp_, segmentEndTime,
                                                    TrajP_scanBegin_segmentEnd)) {
      return std::nullopt;
    }

    if (!propagationTrajectory.add(TrajP_scanBegin_segmentEnd)) {
      return std::nullopt;
    }

    // Iterate through the points in time range [segmentStartTime, segmentEndTime] and de-skew them to the beginning of the scan
    while (pointIndex < pointCount) {
      const FloatingPointType pointRelativeTimeSeconds{timeView(0, pointIndex) - firstPointRelativeTimeSeconds};
      const TimePoint pointStamp{addSecondsToTimePoint(scanBeginStamp, pointRelativeTimeSeconds)};

      // Skip points before the start of the segment
      if (pointStamp < segmentStartTime) {
        ++pointIndex;
        continue;
      }

      // As points are sorted by time, break when the current point is after the end of the segment
      if (pointStamp > segmentEndTime) {
        break;
      }

      // De-skew the point with rigid motion and place it in scan-begin frame.
      TrajPoint TrajP_scanBegin_point{prevTrajP_scanBegin_segmentStart};
      if (pointStamp > currImu.stamp_ && !imuForwardIntegrator_.integrateMeasurement(Omega_segmentStart, Accel_segmentStart, currImu.stamp_,
                                                                                     pointStamp, TrajP_scanBegin_point)) {
        return std::nullopt;
      }
      transformPointToScanBegin(pointCloud.points_, pointIndex, TrajP_scanBegin_point);
      ++pointIndex;
    }

    if (segmentEndTime == scanFinishStamp) {
      break;
    }
  }

  // If no right bracket is available, extrapolate from the latest IMU sample up to scan end.
  if (propagationTrajectory.points().back().stamp_ < scanFinishStamp) {
    const auto& latestImu = imuInRange.back();
    TrajPoint TrajP_scanBegin_scanEnd{propagationTrajectory.points().back()};
    if (!imuForwardIntegrator_.integrateMeasurement(
            latestImu.angularVelocity_, parameters_.useAccelerationForDeskewing_ ? latestImu.acceleration_ : Vector3::Zero(),
            propagationTrajectory.points().back().stamp_, scanFinishStamp, TrajP_scanBegin_scanEnd)) {
      return std::nullopt;
    }
    if (!propagationTrajectory.add(TrajP_scanBegin_scanEnd)) {
      return std::nullopt;
    }
  }

  const TrajPoint& TrajP_scanBegin_scanEnd{propagationTrajectory.points().back()};
  while (pointIndex < static_cast<DataPoints::Index>(pointCount)) {
    transformPointToScanBegin(pointCloud.points_, pointIndex, TrajP_scanBegin_scanEnd);
    ++pointIndex;
  }

  // All point clouds are de-skewed to the start of the scan time
  return propagationTrajectory;
}

}  // namespace spatial_atlas::slam::algorithms
