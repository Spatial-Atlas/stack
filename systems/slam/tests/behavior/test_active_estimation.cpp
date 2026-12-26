#include <gtest/gtest.h>
#include "slam/behavior/PointCloudInertialLocalizer.hpp"

namespace spatial_atlas::slam::behavior {

TEST(ActiveEstimationTest, Configure) {
  PointCloudInertialLocalizer pointCloudLocalizer;
  EXPECT_TRUE(pointCloudLocalizer.configure(PointCloudInertialLocalizer::Parameters{}, algorithms::ImuForwardIntegrator::Parameters{}));
}

}  // namespace spatial_atlas::slam::behavior
