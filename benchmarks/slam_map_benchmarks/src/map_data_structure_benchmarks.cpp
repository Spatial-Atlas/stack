#include <benchmark/benchmark.h>

#include <cstddef>
#include <cstdint>
#include <vector>

#include "slam/data_structures/Voxel.hpp"
#include "slam/data_structures/octree/Knn.hpp"
#include "slam/data_structures/octree/Octree.hpp"
#include "slam/data_structures/voxel_hashing/Knn.hpp"
#include "slam/data_structures/voxel_hashing/VoxelHashMapCpu.hpp"

using spatial_atlas::slam::AxisAlignedBoundingBox;
using spatial_atlas::slam::Vector;
using spatial_atlas::slam::Voxel;
using spatial_atlas::slam::octree::Octree;
using OctreeKnn = spatial_atlas::slam::octree::Knn;
using VoxelHashMapCpuKnn = spatial_atlas::slam::voxel_hashing::Knn;
using spatial_atlas::slam::voxel_hashing::VoxelHashMapCpu;

constexpr float kMapSideLength{200.0F};
constexpr float kMapResolution{0.1F};
constexpr float kMillimetersToMeters{0.001F};
constexpr size_t kNumPoints{500000U};

void addKnnParameterSweep(benchmark::internal::Benchmark* benchmark) {
  // Args are {k, radius_mm}. Google Benchmark arguments are integer-valued,
  // so storing radius in millimeters keeps the benchmark names readable while
  // still allowing radius sweeps.
  for (int64_t k : {1, 3, 10}) {
    for (int64_t radiusMillimeters : {500, 1000}) {
      benchmark->Args({k, radiusMillimeters});
    }
  }
}

std::vector<Voxel> createBenchmarkPoints() {
  std::vector<Voxel> points;
  points.reserve(kNumPoints);

  // Create a deterministic grid-like point cloud. This avoids random-number
  // overhead and gives both data structures exactly the same input.
  for (size_t index{0U}; index < kNumPoints; ++index) {
    const size_t ix{index % 100U};
    const size_t iy{(index / 100U) % 100U};
    const size_t iz{(index / 10000U) % 5U};
    const float x{-49.75F + static_cast<float>(ix) * kMapResolution};
    const float y{-49.75F + static_cast<float>(iy) * kMapResolution};
    const float z{-1.0F + static_cast<float>(iz) * kMapResolution};
    points.emplace_back(Vector{x, y, z}, Vector{0.0F, 0.0F, 1.0F});
  }

  return points;
}

class MapDataStructureBenchmark : public benchmark::Fixture {
 public:
  void SetUp(const benchmark::State&) override {
    // Build the input cloud in fixture setup so point generation is not part
    // of the timed benchmark loop.
    points_ = createBenchmarkPoints();
  }

  std::vector<Voxel> points_;
};

BENCHMARK_F(MapDataStructureBenchmark, OctreeInsert)(benchmark::State& state) {
  for (auto _ : state) {
    // Construct the map inside the timed loop so this measures the full cost
    // of building a fresh map from a point cloud.
    Octree octree(Octree::Parameters{AxisAlignedBoundingBox{kMapSideLength}, kMapResolution});
    for (const Voxel& point : points_) {
      benchmark::DoNotOptimize(octree.insert(point));
    }
    benchmark::ClobberMemory();
  }

  state.SetItemsProcessed(state.iterations() * static_cast<int64_t>(points_.size()));
}

BENCHMARK_F(MapDataStructureBenchmark, VoxelHashMapCpuInsert)(benchmark::State& state) {
  for (auto _ : state) {
    // Keep the benchmark shape identical to the octree insert benchmark.
    VoxelHashMapCpu::Parameters parameters;
    parameters.voxelSize_ = kMapResolution;
    VoxelHashMapCpu map(parameters);
    for (const Voxel& point : points_) {
      benchmark::DoNotOptimize(map.insert(point));
    }
    benchmark::ClobberMemory();
  }

  state.SetItemsProcessed(state.iterations() * static_cast<int64_t>(points_.size()));
}

BENCHMARK_F(MapDataStructureBenchmark, OctreeCollectRegion)(benchmark::State& state) {
  // Build the map before timing; this benchmark measures query runtime only.
  Octree octree(Octree::Parameters{AxisAlignedBoundingBox{kMapSideLength}, kMapResolution});
  for (const Voxel& point : points_) {
    octree.insert(point);
  }

  // Query a small box inside the generated point cloud. The cloud spans roughly
  // x/y = [-49.75, -39.85] and z = [-1.0, -0.6], so this measures a real
  // region collection instead of an empty early-return.
  const AxisAlignedBoundingBox region(Vector{-45.5F, -45.5F, -1.05F}, Vector{-44.5F, -44.5F, -0.55F});
  for (auto _ : state) {
    const std::vector<Voxel*> pointsInRegion{octree.collectLeafPoints(region)};
    benchmark::DoNotOptimize(pointsInRegion.size());
    benchmark::DoNotOptimize(pointsInRegion.data());
  }
}

BENCHMARK_F(MapDataStructureBenchmark, VoxelHashMapCpuCollectRegion)(benchmark::State& state) {
  // Build the map before timing; this benchmark measures query runtime only.
  VoxelHashMapCpu::Parameters parameters;
  parameters.voxelSize_ = kMapResolution;
  VoxelHashMapCpu map(parameters);
  for (const Voxel& point : points_) {
    map.insert(point);
  }

  // Use the same query region as the octree benchmark.
  const AxisAlignedBoundingBox region(Vector{-45.5F, -45.5F, -1.05F}, Vector{-44.5F, -44.5F, -0.55F});
  for (auto _ : state) {
    const std::vector<Voxel*> pointsInRegion{map.collectPointsWithinRegion(region)};
    benchmark::DoNotOptimize(pointsInRegion.size());
    benchmark::DoNotOptimize(pointsInRegion.data());
  }
}

BENCHMARK_DEFINE_F(MapDataStructureBenchmark, OctreeKnn)(benchmark::State& state) {
  const size_t numNeighbors{static_cast<size_t>(state.range(0))};
  const float searchRadius{static_cast<float>(state.range(1)) * kMillimetersToMeters};

  // Build the map before timing; this benchmark measures KNN query runtime only.
  Octree octree(Octree::Parameters{AxisAlignedBoundingBox{kMapSideLength}, kMapResolution});
  for (const Voxel& point : points_) {
    octree.insert(point);
  }

  const Vector query{-45.0F, -45.0F, -1.0F};
  for (auto _ : state) {
    benchmark::DoNotOptimize(OctreeKnn::searchWithinRadius(octree, query, numNeighbors, searchRadius));
  }

  state.SetItemsProcessed(state.iterations());
}

BENCHMARK_DEFINE_F(MapDataStructureBenchmark, VoxelHashMapCpuKnn)(benchmark::State& state) {
  const size_t numNeighbors{static_cast<size_t>(state.range(0))};
  const float searchRadius{static_cast<float>(state.range(1)) * kMillimetersToMeters};

  // Build the map before timing; this benchmark measures KNN query runtime only.
  VoxelHashMapCpu::Parameters parameters;
  parameters.voxelSize_ = kMapResolution;
  VoxelHashMapCpu map(parameters);
  for (const Voxel& point : points_) {
    map.insert(point);
  }

  const Vector query{-45.0F, -45.0F, -1.0F};
  for (auto _ : state) {
    benchmark::DoNotOptimize(VoxelHashMapCpuKnn::searchWithinRadius(map, query, numNeighbors, searchRadius));
  }

  state.SetItemsProcessed(state.iterations());
}

BENCHMARK_REGISTER_F(MapDataStructureBenchmark, OctreeKnn)->Apply(addKnnParameterSweep);
BENCHMARK_REGISTER_F(MapDataStructureBenchmark, VoxelHashMapCpuKnn)->Apply(addKnnParameterSweep);

BENCHMARK_MAIN();
