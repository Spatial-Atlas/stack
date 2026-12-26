#include <gtest/gtest.h>
#include "slam/data_structures/octree/Knn.hpp"
#include "slam/data_structures/octree/Octree.hpp"

namespace spatial_atlas::slam::octree {

TEST(KnnTest, SearchWithinRadius_EmptyOctree) {
  Octree octree(Octree::Parameters{});
  KnnResult result = Knn::searchWithinRadius(octree, Vector(0, 0, 0), 5, 10.0);  // NOLINT
  EXPECT_TRUE(result.empty());
}

TEST(KnnTest, SearchWithinRadius_SinglePoint) {
  Vector query(1, 1, 1);

  Octree octree(Octree::Parameters{});
  octree.insert(Voxel{query, Vector(0, 0, 0)});

  KnnResult result = Knn::searchWithinRadius(octree, query, 1, 5.0);  // NOLINT
  ASSERT_EQ(result.size(), 1);
  EXPECT_EQ(result.point(0U)->position_, query);
}

TEST(KnnTest, SearchWithinRadius_MultiplePoints) {
  Octree octree(Octree::Parameters{});
  octree.insert(Voxel{Vector(1, 1, 1), Vector(0, 0, 0)});
  octree.insert(Voxel{Vector(2, 2, 2), Vector(0, 0, 0)});
  octree.insert(Voxel{Vector(3, 3, 3), Vector(0, 0, 0)});

  KnnResult result = Knn::searchWithinRadius(octree, Vector(0, 0, 0), 2, 10.0);  // NOLINT
  ASSERT_EQ(result.size(), 2);
  EXPECT_EQ(result.point(0U)->position_, Vector(1, 1, 1));
  EXPECT_EQ(result.point(1U)->position_, Vector(2, 2, 2));
}

TEST(KnnTest, SearchWithinRadius_ReturnsEmptyWhenKExceedsHeapCapacity) {
  Octree octree(Octree::Parameters{});
  octree.insert(Voxel{Vector(1, 1, 1), Vector(0, 0, 0)});

  const size_t invalidK{KnnResult::kMaxCapacity + 1U};
  const KnnResult result = Knn::searchWithinRadius(octree, Vector(0, 0, 0), invalidK, 10.0);  // NOLINT

  EXPECT_TRUE(result.empty());
}

}  // namespace spatial_atlas::slam::octree
