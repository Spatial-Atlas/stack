#include "slam/behavior/PointCloudInertialLocalizer.hpp"

#include <chrono>
#include <fstream>
#include <sstream>
#include <utility>

#include <logging/EventSink.hpp>
#include <logging/ScopedEventTimer.hpp>

#include "slam/algorithms/PointToPlaneIcp.hpp"

namespace spatial_atlas::slam::behavior {

bool isMapUsableForLocalization(const Map& map) {
  return map.numPoints() > 0;
}

bool PointCloudInertialLocalizer::configure(Parameters parameters, algorithms::PointCloudDeskewer::Parameters deskewerParameters,
                                            algorithms::ImuForwardIntegrator::Parameters imuForwardIntegratorParameters,
                                            algorithms::PointToPlaneIcp::Parameters icpParameters,
                                            LocalizationValidator::Parameters localizationValidatorParameters) {
  parameters_ = std::move(parameters);
  localizationValidator_.configure(std::move(localizationValidatorParameters));

  if (!deskewer_.configure(std::move(deskewerParameters), imuForwardIntegratorParameters)) {
    logging::log(EventSeverity::kWarning, "PointCloudDeskewer configuration failed.");
    return false;
  }

  // IMU forward integrator
  if (!imuForwardIntegrator_.configure(std::move(imuForwardIntegratorParameters))) {
    logging::log(EventSeverity::kWarning, "IMU forward integrator configuration failed.");
    return false;
  }
  if (!icp_.configure(std::move(icpParameters))) {
    logging::log(EventSeverity::kWarning, "PointToPlaneIcp configuration failed.");
    return false;
  }

  // Point cloud registration
  if (parameters_.filtersConfigFilePath_.empty()) {
    logging::log(EventSeverity::kWarning, "Filters configuration file path is empty.");
    return false;
  }

  std::ifstream filtersFilestream(parameters_.filtersConfigFilePath_.c_str());
  if (!filtersFilestream.good()) {
    logging::log(EventSeverity::kWarning, "Filters configuration file not found at: " + parameters_.filtersConfigFilePath_);
    return false;
  }
  logging::log(EventSeverity::kDebug, "Loading filters configuration from: " + parameters_.filtersConfigFilePath_);
  try {
    filters_ = Pm::DataPointsFilters(filtersFilestream);
  } catch (const std::exception& ex) {
    logging::log(EventSeverity::kWarning,
                 "Filters could not be configured using file:'" + parameters_.filtersConfigFilePath_ + "'. " + ex.what());
    return false;
  }
  logging::log(EventSeverity::kDebug,
               "Initialized PointCloudInertialLocalizer with filters configuration from: " + parameters_.filtersConfigFilePath_);

  return true;
}

std::optional<PointCloudInertialLocalizer::PointCloudFilterResult> PointCloudInertialLocalizer::filterInPlace(
    PointCloudStamped& pointCloud) {
  PointCloudFilterResult pointCloudFilterResult;
  const std::string latencyEventId{"active_estimation"};

  {
    logging::ScopedEventTimer stageTimer(logging::EventSink::instance(), latencyEventId, "point_cloud_filtering");
    try {
      filters_.apply(pointCloud.points_);
    } catch (const std::runtime_error& e) {
      logging::log(EventSeverity::kWarning, "Error applying filters to point cloud: " + std::string(e.what()));
      return std::nullopt;
    }
  }

  pointCloudFilterResult.filteredPointCloud_ = pointCloud;
  return pointCloudFilterResult;
}

std::optional<PointCloudInertialLocalizer::PointCloudFilterResult> PointCloudInertialLocalizer::deskewAndFilterInPlace(
    PointCloudStamped& pointCloud, const ImuBuffer& imuBuffer) {
  PointCloudFilterResult pointCloudFilterResult;
  const std::string latencyEventId{"active_estimation"};

  if (parameters_.pointCloudDeskewingIsEnabled_) {
    logging::ScopedEventTimer stageTimer(logging::EventSink::instance(), latencyEventId, "point_cloud_deskewing");
    auto imuPropagatedTrajectory = deskewer_.deskewInPlace(imuBuffer, pointCloud);
    if (!imuPropagatedTrajectory.has_value()) {
      logging::log(EventSeverity::kError, "Failed to de-skew point cloud.");
      return std::nullopt;
    }
    pointCloudFilterResult.deskewedPointCloud_ = pointCloud;
    pointCloudFilterResult.pointCloudDeskewingTrajectory_ = std::move(imuPropagatedTrajectory.value());
  }

  {
    logging::ScopedEventTimer stageTimer(logging::EventSink::instance(), latencyEventId, "point_cloud_filtering");
    try {
      filters_.apply(pointCloud.points_);
    } catch (const std::runtime_error& e) {
      logging::log(EventSeverity::kWarning, "Error applying filters to point cloud: " + std::string(e.what()));
      return std::nullopt;
    }
  }

  pointCloudFilterResult.filteredPointCloud_ = pointCloud;
  return pointCloudFilterResult;
}

LocalizationResult PointCloudInertialLocalizer::localize(const PointCloudStamped& pointCloud, const ImuBuffer& imuBuffer,
                                                         const Trajectory& trajectory, const Map& map) {
  logging::ScopedEventTimer timer(logging::EventSink::instance(), "active_estimation", "localization");

  const TimePoint& targetStamp{pointCloud.stamp_};
  LocalizationResult localizationResult;

  // 1) Fetching previous state from trajectory
  const auto prev_TrajP_map_robot = trajectory.fetchLatest();
  if (!prev_TrajP_map_robot.has_value()) {
    logging::log(EventSeverity::kDebug, "No previous state available for localization.");
    localizationResult.quality_ = LocalizationQuality::kRejectedUninitialized;
    return localizationResult;
  }
  localizationResult.prev_TrajP_map_robot_ = prev_TrajP_map_robot.value();

  // 2) Predict next state by propagating previous state
  const auto propagated_TrajP_map_robot = imuForwardIntegrator_.propagate(prev_TrajP_map_robot.value(), targetStamp, imuBuffer);
  if (!propagated_TrajP_map_robot.has_value()) {
    logging::log(EventSeverity::kDebug, "Trajectory could not be propagated with IMU measurements");
    // TODO how to expose a failure that is not a hard one?
  }
  // TODO more structured fallback into IMU / smooth motion propagator.
  const TrajPoint prediction_TrajP_map_robot{propagated_TrajP_map_robot.value_or(prev_TrajP_map_robot.value())};
  localizationResult.propagated_TrajP_map_robot_ = prediction_TrajP_map_robot;

  // 3) Point cloud registration
  const TransformSe3 prediction_T_map_robot{TrajPoint::convertToTransformSe3(prediction_TrajP_map_robot)};
  auto icpResult = icp_.registerPoints(pointCloud.points_, map.voxels(), prediction_T_map_robot);
  if (!icpResult.has_value()) {
    logging::log(EventSeverity::kDebug, "Point cloud registration failed.");
    localizationResult.registered_TrajP_map_robot_ = prediction_TrajP_map_robot;
    localizationResult.quality_ = LocalizationQuality::kRejectedRegistrationDivergence;
    return localizationResult;
  }
  TrajPoint registered_TrajP_map_robot{TrajPoint::convertFromTransformSe3(targetStamp, icpResult->T_ref_read_)};
  if (!registered_TrajP_map_robot.computeVelocitiesAgainstOlderSample(prev_TrajP_map_robot.value())) {
    logging::log(EventSeverity::kDebug, "Failed to update velocities during localization.");
    // TODO remove this block once registration can provide velocity estimates.
    localizationResult.quality_ = LocalizationQuality::kRejectedRegistrationDivergence;
    return localizationResult;
  }
  localizationResult.registered_TrajP_map_robot_ = registered_TrajP_map_robot;

  // 4) Gravity alignment
  // TODO

  // 5) Validating estimate
  localizationResult.quality_ =
      localizationValidator_.assessQuality(prev_TrajP_map_robot.value(), prediction_TrajP_map_robot, registered_TrajP_map_robot);
  if (localizationResult.quality_ != LocalizationQuality::kOk) {
    logging::log(EventSeverity::kDebug, "Localization result was not deemed valid.");
    return localizationResult;
  }

  // Print estimated state.
  {
    std::stringstream ss;
    ss << "Localization estimated\n" << registered_TrajP_map_robot;
    logging::log(EventSeverity::kDebug, ss.str());
  }

  // TODO return metrics about the localization result (e.g. ICP matches, underconstrained directions, delta with respect to gravity, etc)

  return localizationResult;
}

std::optional<TrajPoint> PointCloudInertialLocalizer::relocalize(const PointCloudStamped& pointCloud,
                                                                 const TransformSe3& initialGuess_T_map_robot,
                                                                 const Trajectory& /*trajectory*/, const Map& map) {
  logging::ScopedEventTimer timer(logging::EventSink::instance(), "active_estimation", "relocalization");

  if (!isMapUsableForLocalization(map)) {
    logging::log(EventSeverity::kWarning, "Cannot relocalize because map is not usable for localization.");
    return std::nullopt;
  }

  auto icpResult = icp_.registerPoints(pointCloud.points_, map.voxels(), initialGuess_T_map_robot);
  if (!icpResult.has_value()) {
    logging::log(EventSeverity::kWarning, "Failed to relocalize: registration against map failed.");
    return std::nullopt;
  }

  {
    const TransformSe3& registered_T_map_robot = icpResult->T_ref_read_;
    const TransformSe3 delta_initialGuess_registered = initialGuess_T_map_robot.inverse() * registered_T_map_robot;
    std::stringstream stream;
    stream << "Relocalization registration result:\n"
           << "  initial guess T_map_robot:\n"
           << initialGuess_T_map_robot << "\n"
           << "  registered T_map_robot:\n"
           << registered_T_map_robot << "\n"
           << "  delta initial->registered:\n"
           << delta_initialGuess_registered;
    logging::log(EventSeverity::kInfo, stream.str());
  }

  return TrajPoint::convertFromTransformSe3(pointCloud.stamp_, icpResult->T_ref_read_);
}

bool PointCloudInertialLocalizer::integratePointsInMap(const PointCloudStamped& pointCloud, const TrajPoint& TrajP_map_robot, Map& map) {
  logging::ScopedEventTimer timer(logging::EventSink::instance(), "active_estimation", "mapping");
  return map.addPoints(TrajP_map_robot, pointCloud);
}

// TODO make this class agnostic of operation modes, that belongs to SlamManager
std::optional<LocalizationResult> PointCloudInertialLocalizer::estimateInLocalizationMode(const PointCloudStamped& pointCloud,
                                                                                          const ImuBuffer& imuBuffer, const Map& map,
                                                                                          Trajectory& trajectory) {
  auto localizationResult = localize(pointCloud, imuBuffer, trajectory, map);
  if (localizationResult.quality_ != LocalizationQuality::kOk) {
    logging::log(EventSeverity::kDebug, "Localization quality failed. Skipping trajectory update.");
    return localizationResult;
  }
  if (!trajectory.add(localizationResult.registered_TrajP_map_robot_.value())) {
    logging::log(EventSeverity::kDebug, "Failed to add new trajectory point to trajectory. Skipping map integration.");
    return std::nullopt;
  }

  return localizationResult;
}

std::optional<LocalizationResult> PointCloudInertialLocalizer::estimateInLocalizationAndMappingMode(const PointCloudStamped& pointCloud,
                                                                                                    const ImuBuffer& imuBuffer, Map& map,
                                                                                                    Trajectory& trajectory) {
  // 1) Localize
  auto localizationResult = localize(pointCloud, imuBuffer, trajectory, map);
  if (localizationResult.quality_ != LocalizationQuality::kOk) {
    logging::log(EventSeverity::kDebug, "Localization quality failed. Skipping trajectory/map update.");
    return localizationResult;
  }
  if (!trajectory.add(localizationResult.registered_TrajP_map_robot_.value())) {
    logging::log(EventSeverity::kDebug, "Failed to add new trajectory point to trajectory. Skipping map integration.");
    return std::nullopt;
  }

  // 2) Map
  if (!integratePointsInMap(pointCloud, localizationResult.registered_TrajP_map_robot_.value(), map)) {
    logging::log(EventSeverity::kDebug, "Map integration failed.");
    return std::nullopt;
  }
  return localizationResult;
}

}  // namespace spatial_atlas::slam::behavior
