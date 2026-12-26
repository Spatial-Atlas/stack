#pragma once

#include <chrono>

#include <kinematics_cpp/TrajPoint.hpp>
#include <kinematics_cpp/TransformSe3.hpp>

namespace spatial_atlas::wayfinder_api {

using TransformSe3 = kinematics::TransformSe3T<float>;
using TrajPoint = kinematics::TrajPoint;
using TimeoutDuration = std::chrono::duration<double>;

}  // namespace spatial_atlas::wayfinder_api
