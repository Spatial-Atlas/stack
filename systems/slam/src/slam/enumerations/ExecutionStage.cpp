#include "slam/enumerations/ExecutionStage.hpp"

namespace spatial_atlas::slam {

std::string convertToString(const ExecutionStage executionStage) {
  switch (executionStage) {
    case ExecutionStage::kUninitialized:
      return "Uninitialized";
    case ExecutionStage::kSearchingInitialGuess:
      return "Searching Initial Guess";
    case ExecutionStage::kBootstrapMap:
      return "Bootstrap Map";
    case ExecutionStage::kActiveEstimation:
      return "Active Estimation";
  }
  return "Unknown";
}

}  // namespace spatial_atlas::slam
