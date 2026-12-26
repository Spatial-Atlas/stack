#pragma once

#include <optional>

#include <sensors/GnssEnuStamped.hpp>
#include <sensors/ImuStamped.hpp>

#include "slam/data_structures/typedefs.hpp"
#include "slam/sensors/SensorConfig.hpp"

namespace spatial_atlas::slam::gnss {

class DualGnssAligner {
 public:
  struct Parameters {
    double errorToleranceBaselineLengthMeters_{0.1};
    double minimumBaselineLengthMeters_{0.1};
    double minimumHorizontalBaselineLengthMeters_{0.1};
  };

  DualGnssAligner() = default;

  explicit DualGnssAligner(Parameters parameters) : parameters_(parameters) {
  }

  bool configure(Parameters parameters);

  bool validateAbsoluteYawBasedOnDualAntennaPositions(const GnssEnuStamped& gnss1Measurement, const GnssEnuStamped& gnss2Measurement,
                                                      sensors::GnssConfig::DualBaselineAxis baselineAxis) const;

  std::optional<Quaternion> estimateOrientationBasedOnDualAntennaPositionsAndIMuAttitude(const GnssEnuStamped& gnss1MeasurementInEnu,
                                                                                         const GnssEnuStamped& gnss2MeasurementInEnu,
                                                                                         sensors::GnssConfig::DualBaselineAxis baselineAxis,
                                                                                         const ImuBuffer& imuBuffer) const;

 private:
  Parameters parameters_;
};

}  // namespace spatial_atlas::slam::gnss
