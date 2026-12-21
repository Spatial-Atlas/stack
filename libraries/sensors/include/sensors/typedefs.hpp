#pragma once

#include <chrono>

#include <Eigen/Geometry>

#include <pointmatcher/PointMatcher.h>

#include <kinematics_cpp/TrajPoint.hpp>
#include <kinematics_cpp/Trajectory.hpp>
#include <kinematics_cpp/TransformSe3.hpp>
#include <kinematics_cpp/typedefs.hpp>

#include <logging/EventSink.hpp>
#include <logging/typedefs.hpp>

namespace spatial_atlas::sensors {

// Logging
using logging::log;
using EventSeverity = logging::EventSeverity;
using EventSink = logging::EventSink;

// Kinematics
using FloatingPointType = kinematics::FloatingPointType;
using Vector3 = kinematics::Vector3;
using Quaternion = kinematics::Quaternion;
using TransformSe3 = kinematics::TransformSe3T<FloatingPointType>;
using HomogeneousTransformationMatrix = TransformSe3::HomogeneousTransformationMatrix;
using TrajPoint = kinematics::TrajPoint;
using Trajectory = kinematics::Trajectory;
using GeoFloatingPointType = kinematics::GeoFloatingPointType;
using GeoVector3 = kinematics::GeoVector3;
using GeoQuaternion = kinematics::GeoQuaternion;
using GeoRotationMatrix = kinematics::GeoRotationMatrix;
using GeoCovarianceMatrix = kinematics::GeoCovarianceMatrix;

// PointMatcher
using Pm = PointMatcher<FloatingPointType>;
using DataPoints = Pm::DataPoints;

// Time
using MonotonicTimePoint = logging::MonotonicTimePoint;
using MonotonicTimeDuration = logging::MonotonicTimeDuration;

using TimePoint = logging::TimePoint;
using TimeDuration = logging::TimeDuration;

}  // namespace spatial_atlas::sensors
