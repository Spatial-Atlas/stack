#pragma once

#include <file_handling/FileErrorDescriptor.hpp>

#include <logging/typedefs.hpp>

namespace file_handling_flatbuffers {
// File handling
using FileErrorDescriptor = file_handling::FileErrorDescriptor;

// Time
using TimePoint = ::spatial_atlas::logging::TimePoint;
using TimeDuration = ::spatial_atlas::logging::TimeDuration;
}  // namespace file_handling_flatbuffers
