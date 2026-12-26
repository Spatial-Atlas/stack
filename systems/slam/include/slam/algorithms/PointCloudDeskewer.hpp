#pragma once

#include <cstddef>
#include <optional>

#include <kinematics_cpp/TrajPoint.hpp>
#include <kinematics_cpp/Trajectory.hpp>

#include <sensors/ImuStamped.hpp>
#include <sensors/PointCloudStamped.hpp>

#include "slam/algorithms/ImuForwardIntegrator.hpp"
#include "slam/data_structures/typedefs.hpp"

namespace spatial_atlas::slam::algorithms {

class PointCloudDeskewer {
 public:
  enum class AnchorTime {
    kStartScan,
    kEndScan,
  };

  struct Parameters {
    // Convention used by the incoming point cloud timestamps.
    // Deskewed output is always expressed in the scan-begin frame.
    AnchorTime anchorTime_{AnchorTime::kEndScan};
    std::string timeDescriptorName_{"time"};
    bool useAccelerationForDeskewing_{true};
    std::size_t minNumberOfImuSamples_{2U};
  };

  bool configure(Parameters parameters, ImuForwardIntegrator::Parameters imuIntegratorParameters);

  void sortPointCloudByTimeInPlace(PointCloudStamped& pointCloud) const;

  /**
   * De-skews all points in-place using IMU integration over the scan interval.
   *
   * Point timestamps are interpreted according to `anchorTime_` as an input convention,
   * but the resulting deskewed points are always expressed in the scan-begin frame.
   *
   * @return Propagation trajectory in the scan-begin frame on success, std::nullopt on failure.
   */
  std::optional<Trajectory> deskewInPlace(const ImuBuffer& imuBuffer, PointCloudStamped& pointCloud) const;

 private:
  Parameters parameters_;
  ImuForwardIntegrator imuForwardIntegrator_;
};

}  // namespace spatial_atlas::slam::algorithms
