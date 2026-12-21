#include <gtest/gtest.h>

#include <logging/typedefs.hpp>

#include "sensors/PointCloudStamped.hpp"

namespace spatial_atlas::sensors {

TEST(PointCloudStampedTest, Construction) {
  const logging::TimePoint now{logging::Clock::now()};
  const DataPoints pointCloudData{DataPoints::createEmptyXyzNormals(10)};
  const PointCloudStamped pointCloud(now, "map", pointCloudData);
  EXPECT_EQ(pointCloud.frameId_, "map");
  EXPECT_EQ(pointCloud.stamp_, now);
  EXPECT_EQ(pointCloud.points_, pointCloudData);
}

}  // namespace spatial_atlas::sensors