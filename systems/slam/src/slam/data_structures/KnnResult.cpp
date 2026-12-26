#include "slam/data_structures/KnnResult.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace spatial_atlas::slam {

bool KnnResult::Candidate::operator<(const Candidate& other) const {
  return squaredDistance_ < other.squaredDistance_;
}

KnnResult::Heap::Heap(size_t k) : capacity_(k) {
  if (capacity_ == 0U || capacity_ > kMaxCapacity) {
    throw std::invalid_argument("KNN heap capacity must be in [1, " + std::to_string(kMaxCapacity) + "].");
  }
}

void KnnResult::Heap::push(Candidate&& candidate) {
  if (isFull() && candidate.squaredDistance_ >= candidates_[size_ - 1U].squaredDistance_) {
    return;
  }

  size_t candidateIndex{size_};
  if (!isFull()) {
    ++size_;
  } else {
    candidateIndex = size_ - 1U;
  }

  candidates_[candidateIndex] = std::move(candidate);
  while (candidateIndex > 0U && candidates_[candidateIndex].squaredDistance_ < candidates_[candidateIndex - 1U].squaredDistance_) {
    std::swap(candidates_[candidateIndex], candidates_[candidateIndex - 1U]);
    --candidateIndex;
  }
}

void KnnResult::Heap::pop() {
  --size_;
}

const KnnResult::Candidate& KnnResult::Heap::top() const {
  return candidates_[size_ - 1U];
}

FloatingPointType KnnResult::Heap::worstSquaredDistance() const {
  if (!isFull()) {
    return std::numeric_limits<FloatingPointType>::max();
  }

  return candidates_[size_ - 1U].squaredDistance_;
}

bool KnnResult::Heap::isEmpty() const {
  return size_ == 0U;
}

bool KnnResult::Heap::isFull() const {
  return size_ >= capacity_;
}

size_t KnnResult::Heap::size() const {
  return size_;
}

void KnnResult::set(size_t index, Voxel* point, FloatingPointType squaredDistance) {
  points_[index] = point;
  squaredDistances_[index] = squaredDistance;
  size_ = std::max(size_, index + 1U);
}

size_t KnnResult::size() const {
  return size_;
}

bool KnnResult::empty() const {
  return size_ == 0U;
}

Voxel* KnnResult::point(size_t index) const {
  return points_[index];
}

FloatingPointType KnnResult::squaredDistance(size_t index) const {
  return squaredDistances_[index];
}

}  // namespace spatial_atlas::slam
