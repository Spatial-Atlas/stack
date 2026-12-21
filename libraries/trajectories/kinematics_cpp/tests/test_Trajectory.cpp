#include <gtest/gtest.h>

#include <chrono>
#include <numbers>

#include <logging/typedefs.hpp>

#include "kinematics_cpp/TrajPoint.hpp"
#include "kinematics_cpp/Trajectory.hpp"

namespace spatial_atlas::kinematics {

// NOLINTBEGIN(bugprone-unchecked-optional-access)

TEST(TrajectoryTest, AddAndFetch) {
  Trajectory traj;
  const logging::TimePoint now{logging::Clock::now()};
  const std::string parentFrameId{"odom"};
  const std::string childFrameId{"robot"};
  TrajPoint tp(now, parentFrameId, childFrameId);
  traj.add(tp);

  EXPECT_FALSE(traj.empty());
  EXPECT_EQ(traj.points().size(), 1U);
  auto latest = traj.fetchLatest();
  ASSERT_NE(latest, std::nullopt);
  ASSERT_TRUE(latest.has_value());
  EXPECT_EQ(latest->parentFrameId_, parentFrameId);
  EXPECT_EQ(latest->childFrameId_, childFrameId);
}

TEST(TrajectoryTest, FetchByStampOrInterpolateReturnsExactMatch) {
  Trajectory trajectory;
  const logging::TimePoint stamp0{logging::Clock::now()};
  const logging::TimePoint stamp1{stamp0 + std::chrono::milliseconds(100)};
  TrajPoint point0(stamp0, "map", "robot");
  TrajPoint point1(stamp1, "map", "robot");
  point1.translation_ = Vector3(1.0F, 0.0F, 0.0F);
  trajectory.add(point0);
  trajectory.add(point1);

  const auto result = trajectory.fetchByStampOrInterpolate(stamp1);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->stamp_, stamp1);
  EXPECT_FLOAT_EQ(result->translation_.x(), 1.0F);
}

TEST(TrajectoryTest, FetchByStampOrInterpolateInterpolatesBetweenNeighbors) {
  Trajectory trajectory;
  const logging::TimePoint stamp0{logging::Clock::now()};
  const logging::TimePoint stamp2{stamp0 + std::chrono::milliseconds(200)};
  const logging::TimePoint queryStamp{stamp0 + std::chrono::milliseconds(50)};

  TrajPoint older(stamp0, "map", "robot");
  older.translation_ = Vector3(0.0F, 0.0F, 0.0F);
  older.rotation_ = Quaternion::Identity();

  TrajPoint newer(stamp2, "map", "robot");
  newer.translation_ = Vector3(2.0F, 0.0F, 0.0F);
  const auto ninetyDeg = static_cast<slam::FloatingPointType>(std::numbers::pi_v<double> * 0.5);
  newer.rotation_ = Eigen::AngleAxis<slam::FloatingPointType>(ninetyDeg, Vector3::UnitZ());

  trajectory.add(older);
  trajectory.add(newer);

  const auto result = trajectory.fetchByStampOrInterpolate(queryStamp);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->stamp_, queryStamp);
  EXPECT_NEAR(result->translation_.x(), 0.5F, 1e-5F);
  const auto yawRadians = Eigen::AngleAxis<slam::FloatingPointType>(result->rotation_).angle();
  EXPECT_NEAR(yawRadians, ninetyDeg * 0.25F, 1e-4F);
}

TEST(TrajectoryTest, FetchByStampOrInterpolateReturnsLatestWhenQueryIsAfterNewestPoint) {
  Trajectory trajectory;
  const logging::TimePoint stamp0{logging::Clock::now()};
  const logging::TimePoint stamp1{stamp0 + std::chrono::milliseconds(100)};
  TrajPoint point(stamp0, "map", "robot");
  point.translation_ = Vector3(3.0F, 0.0F, 0.0F);
  trajectory.add(point);

  const auto result = trajectory.fetchByStampOrInterpolate(stamp1);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->stamp_, stamp0);
  EXPECT_FLOAT_EQ(result->translation_.x(), 3.0F);
}

TEST(TrajectoryTest, FetchByStampOrInterpolateReturnsNulloptWhenQueryIsBeforeOldestPoint) {
  Trajectory trajectory;
  const logging::TimePoint stamp0{logging::Clock::now()};
  const logging::TimePoint queryStamp{stamp0 - std::chrono::milliseconds(100)};
  trajectory.add(TrajPoint(stamp0, "map", "robot"));

  const auto result = trajectory.fetchByStampOrInterpolate(queryStamp);
  EXPECT_FALSE(result.has_value());
}

TEST(TrajectoryTest, AddPrunesOldestPointsWhenCapacityIsExceeded) {
  Trajectory trajectory(2U);
  const logging::TimePoint stamp0{logging::Clock::now()};
  const logging::TimePoint stamp1{stamp0 + std::chrono::milliseconds(100)};
  const logging::TimePoint stamp2{stamp0 + std::chrono::milliseconds(200)};

  trajectory.add(TrajPoint(stamp0, "map", "robot"));
  trajectory.add(TrajPoint(stamp1, "map", "robot"));
  trajectory.add(TrajPoint(stamp2, "map", "robot"));

  ASSERT_EQ(trajectory.points().size(), 2U);
  EXPECT_EQ(trajectory.points().front().stamp_, stamp1);
  EXPECT_EQ(trajectory.points().back().stamp_, stamp2);
}

// NOLINTEND(bugprone-unchecked-optional-access)

}  // namespace spatial_atlas::kinematics
