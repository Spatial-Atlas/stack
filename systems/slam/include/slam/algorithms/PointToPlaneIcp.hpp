#pragma once

#include <vector>

#include <pointmatcher/PointMatcher.h>

#include "slam/data_structures/typedefs.hpp"
#include "slam/data_structures/voxel_hashing/VoxelHashMapCpu.hpp"

namespace spatial_atlas::slam::algorithms {

//! Implementation of a point-to-plane Iterative Closest Point (ICP) registration algorithm.
//! Provides configuration parameters, nearest-neighbor matching utilities, and a nested Result type that stores
//! the outputs of the registration, such as transformations, status flags, and metrics.
struct PointToPlaneIcp {
  using TransformCollection = std::vector<Pm::TransformationParameters>;

  struct Parameters {
    // Global.
    size_t maxIterations_{15};

    // Knn matching.
    float maxMatchingDistance_{0.5f};
    int maxNumNeighbors_{1};
    int maxNumberThreads_{0};
    int numberOfPointsPerThread_{8};

    // Stagnation detection.
    float translationStagnationThreshold_{1e-2f};
    float rotationStagnationThreshold_{1e-3f};
    int smoothLength_{5};

    // Optimization.
    float linearSolverTolerance_{1e-5f};
  };

  struct Knn {
    struct Matches {
      std::vector<Eigen::Index> readingIndices_;
      std::vector<Voxel*> referencePoints_;
      std::vector<FloatingPointType> squaredDistances_;
    };

    static Matches findClosestPoints(const Pm::DataPoints& reading, const slam::voxel_hashing::VoxelHashMapCpu& reference,
                                     const int maxNumNeighbors, const FloatingPointType maxDistance, const int maxNumberThreads,
                                     const int numberOfPointsPerThread);

    static std::pair<DataPoints, DataPoints> gatherMatches(Pm::DataPoints& reading, Matches& knnMatches);
  };

  struct Result {
    explicit operator bool() const {
      return success_;
    }

    //! Ostream operator for writing the values of a Result into a string.
    friend std::ostream& operator<<(std::ostream& ostream, const Result& result) {
      ostream << "PointToPlaneIcp-Corrected Transformation from reading to coordinate frame origin (T_ref_read_):\n"
              << result.T_ref_read_ << "\n";
      ostream << "Success = " << (result.success_ ? "true" : "false") << "\n";
      ostream << "Overlap = " << result.overlap_ << "\n";
      ostream << "Max number of iterations reached = " << (result.maxNumIterationsReached_ ? "true" : "false") << "\n";
      ostream << "Problem turned degenerate = " << (result.problemTurnedDegenerate_ ? "true" : "false") << "\n";

      return ostream;
    }

    bool success_{false};  //!< whether the PointToPlaneIcp optimization succeeded or not. This is false if a degenerate situation was
                           //!< encountered, or if the optimization diverged.

    TransformSe3 T_ref_read_{"map", "robot"};  // TODO fix empty frames
    Pm::Matches matches_;                      //!< data associations
    float overlap_{1.0f};                      //!< the ratio of how many points were used for error minimization
    bool maxNumIterationsReached_{false};      //!< store if we reached the maximum number of iterations last time compute was called
    bool problemTurnedDegenerate_{false};  //!< store if a degenerate situation was encountered during the last PointToPlaneIcp computation
  };

  bool configure(Parameters parameters);

  std::optional<Result> registerPoints(const Pm::DataPoints& reading, const slam::voxel_hashing::VoxelHashMapCpu& reference,
                                       const TransformSe3& initialGuess_T_ref_read) const;

 private:
  static bool isTransformImprovementStagnating(const TransformCollection& transforms, const size_t smoothLength,
                                               const float translationStagnationThreshold, const float rotationStagnationThreshold);

  //! Builds linear optimization constraints based on point-matching with a point-to-plane cost.
  //!  Reference: "A Review of Point Cloud Registration Algorithms for Mobile Robotics" by Pomerleau et al (2015),
  //! @param reading[in]   Reading point cloud.
  //! @param reference[in] Reference point cloud.
  //! @return A pair containing the covariance matrix of the point-to-plane error (first) and the vector of weighted residuals (second).
  static std::pair<Pm::Matrix, Pm::Vector> formulatePointMatchingConstraints(const Pm::DataPoints& reading,
                                                                             const Pm::DataPoints& reference);

  //! Find the transformation that minimizes the error
  static std::optional<Pm::TransformationParameters> estimateRigidBodyTransformation(Pm::DataPoints& reading, Pm::DataPoints& reference,
                                                                                     Pm::ScalarType numericalErrorTolerance = 1e-5f);

  // helper functions
  static Pm::Matrix crossProduct(const Pm::Matrix& A, const Pm::Matrix& B);
  static std::optional<Pm::Vector> solveLinearSystem(const Pm::Matrix& A, const Pm::Vector& b,
                                                     Pm::ScalarType numericalErrorTolerance = 1e-5);

  Parameters parameters_;
};

}  // namespace spatial_atlas::slam::algorithms
