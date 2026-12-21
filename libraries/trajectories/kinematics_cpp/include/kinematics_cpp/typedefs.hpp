#pragma once

#include <chrono>

#include <Eigen/Geometry>

#include <logging/EventSink.hpp>
#include <logging/typedefs.hpp>

namespace spatial_atlas::kinematics {

// Logging
using EventSeverity = logging::EventSeverity;
using EventSink = logging::EventSink;

// "Soft templating" for easy switching of floating point precision
using FloatingPointType = float;
using GeoFloatingPointType = double;

// Linear algebra
using Vector3 = Eigen::Matrix<FloatingPointType, 3, 1>;
using AngleAxis = Eigen::AngleAxis<FloatingPointType>;
using Quaternion = Eigen::Quaternion<FloatingPointType>;
using Matrix33 = Eigen::Matrix<FloatingPointType, 3, 3>;
using CovarianceMatrix = Eigen::Matrix<FloatingPointType, 3, 3>;
using GeoCovarianceMatrix = Eigen::Matrix<GeoFloatingPointType, 3, 3>;
using GeoVector3 = Eigen::Matrix<GeoFloatingPointType, 3, 1>;
using GeoQuaternion = Eigen::Quaternion<GeoFloatingPointType>;
using GeoRotationMatrix = Eigen::Matrix<GeoFloatingPointType, 3, 3>;

// Time
using MonotonicTimePoint = logging::MonotonicTimePoint;
using MonotonicTimeDuration = logging::MonotonicTimeDuration;

using TimePoint = logging::TimePoint;
using TimeDuration = logging::TimeDuration;

}  // namespace spatial_atlas::kinematics
