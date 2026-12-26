#pragma once

#include <chrono>
#include <limits>

#include <Eigen/Geometry>

#include <pointmatcher/PointMatcher.h>

#include <kinematics_cpp/TrajPoint.hpp>
#include <kinematics_cpp/Trajectory.hpp>
#include <kinematics_cpp/TransformSe3.hpp>
#include <kinematics_cpp/typedefs.hpp>

#include <sensors/GeodeticFrameMetadata.hpp>
#include <sensors/GnssEnuStamped.hpp>
#include <sensors/GnssFixType.hpp>
#include <sensors/GnssLlaStamped.hpp>
#include <sensors/GnssPoseUtm.hpp>
#include <sensors/ImuStamped.hpp>
#include <sensors/PointCloudStamped.hpp>
#include <sensors/typedefs.hpp>

#include <logging/EventSink.hpp>
#include <logging/ScopedEventTimer.hpp>
#include <logging/typedefs.hpp>

namespace spatial_atlas::slam {

// Numerics
using FloatingPointType = ::spatial_atlas::kinematics::FloatingPointType;
static constexpr FloatingPointType kNaN_{std::numeric_limits<FloatingPointType>::quiet_NaN()};

// Logging
using EventSeverity = ::spatial_atlas::logging::EventSeverity;
using LatencyMeasurement = ::spatial_atlas::logging::LatencyMeasurement;
using ConsoleLogEvent = ::spatial_atlas::logging::ConsoleLogEvent;
using ScopedEventTimer = ::spatial_atlas::logging::ScopedEventTimer;
using EventSink = ::spatial_atlas::logging::EventSink;
using ::spatial_atlas::logging::log;

// Kinematics
using Vector3 = ::spatial_atlas::kinematics::Vector3;
using AngleAxis = ::spatial_atlas::kinematics::AngleAxis;
using Quaternion = ::spatial_atlas::kinematics::Quaternion;
using Matrix33 = ::spatial_atlas::kinematics::Matrix33;
using TransformSe3 = ::spatial_atlas::kinematics::TransformSe3T<FloatingPointType>;
using TrajPoint = ::spatial_atlas::kinematics::TrajPoint;
using Trajectory = ::spatial_atlas::kinematics::Trajectory;
using HomogeneousTransformationMatrix = TransformSe3::HomogeneousTransformationMatrix;
using CovarianceMatrix = ::spatial_atlas::kinematics::CovarianceMatrix;
using GeoFloatingPointType = ::spatial_atlas::kinematics::GeoFloatingPointType;
using GeoCovarianceMatrix = ::spatial_atlas::kinematics::GeoCovarianceMatrix;
using GeoVector3 = ::spatial_atlas::kinematics::GeoVector3;
using GeoQuaternion = ::spatial_atlas::kinematics::GeoQuaternion;
using GeoRotationMatrix = ::spatial_atlas::kinematics::GeoRotationMatrix;
using GeoTransformSe3 = ::spatial_atlas::kinematics::TransformSe3T<GeoFloatingPointType>;

// Sensors
using Pm = ::spatial_atlas::sensors::Pm;
using DataPoints = ::spatial_atlas::sensors::DataPoints;
using GnssEnuStamped = ::spatial_atlas::sensors::GnssEnuStamped;
using GeodeticFrameMetadata = ::spatial_atlas::sensors::GeodeticFrameMetadata;
using GnssFixType = ::spatial_atlas::sensors::GnssFixType;
using GnssPoseUtm = ::spatial_atlas::sensors::GnssPoseUtm;
using ImuBuffer = ::spatial_atlas::sensors::ImuBuffer;
using ImuStamped = ::spatial_atlas::sensors::ImuStamped;
using GnssLlaPosition = ::spatial_atlas::sensors::GnssLlaPosition;
using GnssLlaStamped = ::spatial_atlas::sensors::GnssLlaStamped;
using PointCloudStamped = ::spatial_atlas::sensors::PointCloudStamped;
using GnssUtmHemisphere = ::spatial_atlas::sensors::GnssUtmHemisphere;
using GnssUtmPosition = ::spatial_atlas::sensors::GnssUtmPosition;

// Time
using MonotonicTimePoint = ::spatial_atlas::logging::MonotonicTimePoint;
using MonotonicTimeDuration = ::spatial_atlas::logging::MonotonicTimeDuration;

using TimePoint = ::spatial_atlas::logging::TimePoint;
using TimeDuration = ::spatial_atlas::logging::TimeDuration;

}  // namespace spatial_atlas::slam
