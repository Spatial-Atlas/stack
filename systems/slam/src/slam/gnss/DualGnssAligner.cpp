#include "slam/gnss/DualGnssAligner.hpp"

#include <cmath>
#include <utility>

#include <logging/EventSink.hpp>

#include "slam/kinematics/CoordinateFramesManager.hpp"

namespace spatial_atlas::slam::gnss {

bool DualGnssAligner::configure(Parameters parameters) {
  parameters_ = std::move(parameters);
  return true;
}

GeoVector3 convertBaselineDirectionToHeadingDirection(const GeoVector3& baseline_gnss1_gnss2,
                                                      const sensors::GnssConfig::DualBaselineAxis baselineAxis) {
  if (baselineAxis == sensors::GnssConfig::DualBaselineAxis::kLateral) {
    // Baseline is defined as (gnss1 - gnss2). For a lateral baseline this corresponds to robot +Y,
    // therefore rotate clockwise by 90 deg to obtain robot +X (forward).
    return GeoVector3(baseline_gnss1_gnss2.y(), -baseline_gnss1_gnss2.x(), baseline_gnss1_gnss2.z());
  }

  return baseline_gnss1_gnss2;
}

bool DualGnssAligner::validateAbsoluteYawBasedOnDualAntennaPositions(const GnssEnuStamped& gnss1Measurement,
                                                                     const GnssEnuStamped& gnss2Measurement,
                                                                     const sensors::GnssConfig::DualBaselineAxis /*baselineAxis*/) const {
  const auto coordinateFrames = CoordinateFramesManager::instance().coordinateFrames();

  // Validate that the baseline length is large enough to compute yaw accurately.
  const GeoVector3 measurement_t_gnss1_gnss2{gnss1Measurement.t_enu_gnss_ - gnss2Measurement.t_enu_gnss_};
  const double measuredBaselineLengthMeters{measurement_t_gnss1_gnss2.norm()};
  if (measuredBaselineLengthMeters < parameters_.minimumBaselineLengthMeters_) {
    logging::log(EventSeverity::kWarning,
                 "Unfeasible dual-GNSS baseline: 3D norm is too small: " + std::to_string(measuredBaselineLengthMeters) + "m");
    return false;
  }

  // Validate that the baseline length is not far off from its expected value.
  const auto T_gnss1_gnss2 =
      CoordinateFramesManager::instance().lookupStaticTransform(coordinateFrames.gnss1FrameId_, coordinateFrames.gnss2FrameId_);
  if (!T_gnss1_gnss2.has_value()) {
    logging::log(EventSeverity::kWarning, "Rejecting dual-GNSS measurement because static transform from GNSS1 to GNSS2 is unavailable.");
    return false;
  }
  const double expectedBaselineLengthMeters{T_gnss1_gnss2->translation_.norm()};
  const double baselineLengthErrorMeters{std::abs(measuredBaselineLengthMeters - expectedBaselineLengthMeters)};
  if (baselineLengthErrorMeters > parameters_.errorToleranceBaselineLengthMeters_) {
    logging::log(EventSeverity::kWarning, "Unfeasible dual-GNSS baseline: Measurements inconsistent with expected baseline. expected=" +
                                              std::to_string(expectedBaselineLengthMeters) +
                                              "m, measured=" + std::to_string(measuredBaselineLengthMeters) +
                                              "m, error=" + std::to_string(baselineLengthErrorMeters) + "m");
    return false;
  }

  // Validate that the horizontal components of the baseline are not too small.
  const double horizontalBaselineNorm{std::hypot(measurement_t_gnss1_gnss2.x(), measurement_t_gnss1_gnss2.y())};
  if (horizontalBaselineNorm < parameters_.minimumHorizontalBaselineLengthMeters_) {
    logging::log(EventSeverity::kWarning,
                 "Unfeasible dual-GNSS baseline: Horizontal components are too small: " + std::to_string(horizontalBaselineNorm) + " < " +
                     std::to_string(parameters_.minimumHorizontalBaselineLengthMeters_) + "m");
    return false;
  }

  return true;
}

std::optional<Quaternion> DualGnssAligner::estimateOrientationBasedOnDualAntennaPositionsAndIMuAttitude(
    const GnssEnuStamped& gnss1MeasurementInEnu, const GnssEnuStamped& gnss2MeasurementInEnu,
    const sensors::GnssConfig::DualBaselineAxis baselineAxis, const ImuBuffer& imuBuffer) const {
  static constexpr float kMinimumVectorNorm(1e-6F);

  // Validate that the dual-antenna measurements give rise to a reasonable baseline and thus a stable yaw estimate before performing the
  // more expensive TRIAD computations.
  if (!validateAbsoluteYawBasedOnDualAntennaPositions(gnss1MeasurementInEnu, gnss2MeasurementInEnu, baselineAxis)) {
    logging::log(EventSeverity::kWarning, "Dual GNSS alignment skipped: measurements don't give rise to a reasonable baseline.");
    return std::nullopt;
  }

  // Find closest matching / interpolated IMU measurement.
  const auto imuMeasurement = findClosestOrInterpolatedImuMeasurement(imuBuffer, gnss1MeasurementInEnu.stamp_);
  if (!imuMeasurement.has_value() || !imuMeasurement->hasValidOrientation()) {
    logging::log(EventSeverity::kWarning, "Dual GNSS alignment skipped: no valid IMU orientation found near GNSS timestamp.");
    return std::nullopt;
  }

  // Fetch transforms to GNSS antennas.
  const auto coordinateFrames = CoordinateFramesManager::instance().coordinateFrames();
  const auto T_base_gnss1 =
      CoordinateFramesManager::instance().lookupStaticTransform(coordinateFrames.baseFrameId_, coordinateFrames.gnss1FrameId_);
  const auto T_base_gnss2 =
      CoordinateFramesManager::instance().lookupStaticTransform(coordinateFrames.baseFrameId_, coordinateFrames.gnss2FrameId_);
  if (!T_base_gnss1.has_value() || !T_base_gnss2.has_value()) {
    logging::log(EventSeverity::kWarning, "Dual GNSS alignment skipped: missing static transform(s) from base to GNSS frames.");
    return std::nullopt;
  }

  // Compute the baseline vectors of the GNSS antennas in both ENU and base frames.
  // These should be non-zero and non-collinear with gravity for TRIAD to work well.
  const Vector3 baseline_Vector_enu_gnss{(gnss2MeasurementInEnu.t_enu_gnss_ - gnss1MeasurementInEnu.t_enu_gnss_).cast<FloatingPointType>()};
  const Vector3 baseline_Vector_base_gnss{T_base_gnss2->translation_ - T_base_gnss1->translation_};
  if (baseline_Vector_enu_gnss.norm() < kMinimumVectorNorm || baseline_Vector_base_gnss.norm() < kMinimumVectorNorm) {
    logging::log(EventSeverity::kWarning, "Dual GNSS alignment skipped: inter-antenna vector norm is near zero.");
    return std::nullopt;
  }

  // IMU orientation is assumed to be R_ref_base. Reference yaw can drift/arbitrarily differ from ENU,
  // but gravity direction in reference frame is absolute and sufficient for TRIAD tilt alignment.
  const Quaternion R_ref_base{imuMeasurement->orientation_.normalized()};

  // Represent gravity in imuRef, base and enu frames.
  const Vector3 ref_Vector_gravity(0.0F, 0.0F, -1.0F);
  const Vector3 base_Vector_gravity{(R_ref_base.inverse() * ref_Vector_gravity).normalized()};
  const Vector3 enu_Vector_gravity{ref_Vector_gravity};

  /* The orthonormal basis 'triad' is the frame that TRIAD formulates */
  // Build the basis of the triad frame in ENU
  const Vector3 enu_Axis1_triad{enu_Vector_gravity.normalized()};
  const Vector3 rawEnu_Axis2_triad{enu_Axis1_triad.cross(baseline_Vector_enu_gnss.normalized())};
  if (rawEnu_Axis2_triad.norm() < kMinimumVectorNorm) {
    logging::log(EventSeverity::kWarning, "Dual GNSS alignment skipped: gravity and inter-antenna vectors are near-collinear.");
    return std::nullopt;
  }
  const Vector3 enu_Axis2_triad{rawEnu_Axis2_triad.normalized()};
  const Vector3 enu_Axis3_triad{enu_Axis1_triad.cross(enu_Axis2_triad).normalized()};

  // Build the basis of the triad frame in base.
  const Vector3 base_Axis1_triad{base_Vector_gravity.normalized()};
  const Vector3 rawBase_Axis2_triad{base_Axis1_triad.cross(baseline_Vector_base_gnss.normalized())};
  if (rawBase_Axis2_triad.norm() < kMinimumVectorNorm) {
    logging::log(EventSeverity::kWarning, "Dual GNSS alignment skipped: gravity and inter-antenna vectors are near-collinear.");
    return std::nullopt;
  }
  const Vector3 base_Axis2_triad{rawBase_Axis2_triad.normalized()};
  const Vector3 base_Axis3_triad{base_Axis1_triad.cross(base_Axis2_triad).normalized()};

  // In both cases we compute 3 axis of triad in base, and 3 in enu, with the first axis being gravity, and the second as the cross product
  // between the first and the GNSS baseline.
  // One could consider the baseline, which is perpendicular to the second axis, as the third axis, but we aren't sure of whether the
  // baseline itself is orthogonal to gravity. Hence, we construct the third axis as the cross product of the first two to ensure
  // orthogonality of the triad basis, which is important for TRIAD performance.

  // Form the rotation matrices from triad to ENU and triad to base, then compute the rotation from ENU to base.
  Matrix33 R_enu_triad;
  R_enu_triad.col(0) = enu_Axis1_triad;
  R_enu_triad.col(1) = enu_Axis2_triad;
  R_enu_triad.col(2) = enu_Axis3_triad;

  Matrix33 R_base_triad;
  R_base_triad.col(0) = base_Axis1_triad;
  R_base_triad.col(1) = base_Axis2_triad;
  R_base_triad.col(2) = base_Axis3_triad;

  const Matrix33 R_enu_base{R_enu_triad * R_base_triad.transpose()};
  return Quaternion(R_enu_base).normalized();
}

}  // namespace spatial_atlas::slam::gnss
