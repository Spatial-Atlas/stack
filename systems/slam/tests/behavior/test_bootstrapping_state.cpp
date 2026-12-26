#include <gtest/gtest.h>

#include <logging/typedefs.hpp>

#include <kinematics_cpp/TrajPoint.hpp>
#include <kinematics_cpp/Trajectory.hpp>

#include <sensors/PointCloudStamped.hpp>

#include "slam/behavior/bootstrapping_state.hpp"
#include "slam/data_structures/Map.hpp"

namespace spatial_atlas::slam::behavior {

// NOLINTBEGIN(cppcoreguidelines-avoid-magic-numbers)

TEST(BootstrappingStateTest, BootstrapMapWithoutInitialGuess) {
  // Prepare data
  const logging::TimePoint now{logging::Clock::now()};
  const std::string parentFrameId{"map"};
  const std::string childFrameId{"robot"};
  const Trajectory traj;
  const PointCloudStamped pointCloud(now, childFrameId, DataPoints::createEmptyXyzNormals(10));
  Map map;

  // Bootstrap and assert.
  ASSERT_FALSE(bootstrapMap(pointCloud, traj, map));
}

TEST(BootstrappingStateTest, BootstrapMapWithInitialGuess) {
  // Prepare data
  const logging::TimePoint now{logging::Clock::now()};
  const std::string parentFrameId{"map"};
  const std::string childFrameId{"robot"};
  Trajectory traj;
  traj.add(TrajPoint(now, parentFrameId, childFrameId));

  const PointCloudStamped pointCloud(now, childFrameId, DataPoints::createEmptyXyzNormals(10));

  Map map;

  // Bootstrap and assert.
  ASSERT_TRUE(bootstrapMap(pointCloud, traj, map));
}

// NOLINTEND(cppcoreguidelines-avoid-magic-numbers)

}  // namespace spatial_atlas::slam::behavior