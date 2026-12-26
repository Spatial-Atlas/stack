#pragma once

#include <optional>

#include <rclcpp/node.hpp>

#include <slam/SlamManager.hpp>
#include <slam/TrajectoryFusion.hpp>
#include <slam/algorithms/ImuForwardIntegrator.hpp>
#include <slam/algorithms/PointCloudDeskewer.hpp>
#include <slam/algorithms/PointToPlaneIcp.hpp>
#include <slam/algorithms/TrajectoryEstimatorFactorGraphs.hpp>
#include <slam/behavior/PointCloudInertialLocalizer.hpp>
#include <slam/data_structures/voxel_hashing/SurfaceNormalEstimator.hpp>
#include <slam/data_structures/voxel_hashing/VoxelHashMapCpu.hpp>
#include <slam/gnss/DualGnssAligner.hpp>

#include "slam_ros2/utilities/SensorConfiguration.hpp"

namespace spatial_atlas::slam::ros2 {

std::optional<slam::SlamManager::Parameters> readSlamManagerParameters(rclcpp::Node& node);

std::optional<slam::Relocalizer::Parameters> readRelocalizerParameters(rclcpp::Node& node);

std::optional<slam::algorithms::PointCloudDeskewer::Parameters> readPointCloudDeskewerParameters(rclcpp::Node& node);

std::optional<slam::algorithms::ImuForwardIntegrator::Parameters> readImuIntegratorParameters(rclcpp::Node& node);

std::optional<slam::algorithms::PointToPlaneIcp::Parameters> readPointToPlaneIcpParameters(rclcpp::Node& node);

std::optional<slam::voxel_hashing::VoxelHashMapCpu::Parameters> readVoxelHashMapParameters(rclcpp::Node& node);

std::optional<slam::voxel_hashing::SurfaceNormalEstimator::Parameters> readVoxelHashMapNormalEstimatorParameters(rclcpp::Node& node);

std::optional<slam::behavior::PointCloudInertialLocalizer::Parameters> readPointCloudInertialLocalizerParameters(rclcpp::Node& node);

std::optional<slam::behavior::LocalizationValidator::Parameters> readLocalizationValidatorParameters(rclcpp::Node& node);

std::optional<slam::algorithms::TrajectoryEstimatorFactorGraphs::Parameters> readTrajectoryEstimatorFactorGraphsParameters(
    rclcpp::Node& node);

std::optional<slam::gnss::DualGnssAligner::Parameters> readDualGnssAlignerParameters(rclcpp::Node& node);

std::optional<TrajectoryFusion::Parameters> readTrajectoryFusionParameters(rclcpp::Node& node);

}  // namespace spatial_atlas::slam::ros2
