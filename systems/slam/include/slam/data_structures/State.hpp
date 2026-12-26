#pragma once

#include <kinematics_cpp/Trajectory.hpp>

#include "slam/data_structures/Map.hpp"

namespace spatial_atlas::slam {

struct State {
 public:
  Trajectory& accessTrajectory() {
    return trajectory_;
  }
  const Trajectory& accessTrajectory() const {
    return trajectory_;
  }

  Map& accessMap() {
    return map_;
  }
  const Map& accessMap() const {
    return map_;
  }

  void clear() {
    trajectory_.clear();
    map_.clear();
  }

 private:
  Trajectory trajectory_;
  Map map_;
};

}  // namespace spatial_atlas::slam
