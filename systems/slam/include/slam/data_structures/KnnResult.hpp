#pragma once

#include <array>
#include <cstddef>

#include "slam/data_structures/Voxel.hpp"
#include "slam/data_structures/typedefs.hpp"

namespace spatial_atlas::slam {

/**
 * @brief Result and candidate storage for small KNN queries.
 *
 * The result owns no voxels. It only stores pointers into the searched map and
 * the corresponding squared distances, sorted from nearest to farthest.
 */
struct KnnResult {
  static constexpr size_t kMaxCapacity{30U};

  struct Candidate {
    FloatingPointType squaredDistance_{0};
    Voxel* point_{nullptr};

    bool operator<(const Candidate& other) const;
  };

  struct Heap {
   public:
    explicit Heap(size_t k);

    void push(Candidate&& candidate);
    void pop();
    const Candidate& top() const;

    FloatingPointType worstSquaredDistance() const;
    bool isEmpty() const;
    bool isFull() const;
    size_t size() const;

   private:
    // Sorted in ascending distance (nearest ... farthest). Fixed storage keeps
    // the KNN hot path allocation-free for the small K values used by SLAM.
    std::array<Candidate, kMaxCapacity> candidates_;
    size_t size_{0U};
    size_t capacity_{1U};
  };

  void set(size_t index, Voxel* point, FloatingPointType squaredDistance);
  size_t size() const;
  bool empty() const;
  Voxel* point(size_t index) const;
  FloatingPointType squaredDistance(size_t index) const;

 private:
  std::array<Voxel*, kMaxCapacity> points_{};
  std::array<FloatingPointType, kMaxCapacity> squaredDistances_{};
  size_t size_{0U};
};

}  // namespace spatial_atlas::slam
