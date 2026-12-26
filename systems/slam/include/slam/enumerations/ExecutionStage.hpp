#pragma once

#include <cstdint>
#include <string>

namespace spatial_atlas::slam {

enum class ExecutionStage : uint8_t {
  kUninitialized = 0,          // NOLINT
  kSearchingInitialGuess = 1,  // NOLINT
  kBootstrapMap = 2,           // NOLINT
  kActiveEstimation = 3        // NOLINT
};

std::string convertToString(ExecutionStage executionStage);

}  // namespace spatial_atlas::slam