#include "slam/algorithms/PointToPlaneIcp.hpp"

#include <atomic>
#include <chrono>
#include <sstream>
#include <utility>

#include <logging/EventSink.hpp>
#include <logging/ScopedEventTimer.hpp>
#include <logging/typedefs.hpp>

#include <omp.h>

#include "slam/data_structures/Voxel.hpp"
#include "slam/data_structures/voxel_hashing/Knn.hpp"

namespace spatial_atlas::slam::algorithms {

bool PointToPlaneIcp::configure(Parameters parameters) {
  parameters_ = std::move(parameters);
  return true;
}

PointToPlaneIcp::Knn::Matches PointToPlaneIcp::Knn::findClosestPoints(const Pm::DataPoints& reading,
                                                                      const slam::voxel_hashing::VoxelHashMapCpu& reference,
                                                                      const int maxNumNeighbors, const FloatingPointType maxDistance,
                                                                      const int maxNumberThreads, const int numberOfPointsPerThread) {
  const int numThreads{maxNumberThreads <= 0 ? omp_get_max_threads() : maxNumberThreads};
  const Eigen::Index numPoints{reading.features.cols()};
  PointToPlaneIcp::Knn::Matches matches;
  matches.readingIndices_.resize(numPoints, -1);  // -1 means invalid
  matches.referencePoints_.resize(numPoints, nullptr);
  matches.squaredDistances_.resize(numPoints, std::numeric_limits<FloatingPointType>::max());

#pragma omp parallel for num_threads(numThreads) schedule(guided, numberOfPointsPerThread)
  for (Eigen::Index i = 0; i < numPoints; ++i) {
    const Vector queryVector{reading.features(0, i), reading.features(1, i), reading.features(2, i)};

    auto knnMatches = slam::voxel_hashing::Knn::searchWithinRadius(reference, queryVector, maxNumNeighbors, maxDistance);
    if (knnMatches.empty()) {
      continue;
    }

    matches.readingIndices_[i] = i;
    matches.referencePoints_[i] = knnMatches.point(0U);
    matches.squaredDistances_[i] = knnMatches.squaredDistance(0U);
  }

  // Compact results: keep only valid matches
  size_t numMatchesFound = 0;
  for (Eigen::Index i = 0; i < numPoints; ++i) {
    if (matches.readingIndices_[i] != -1) {
      matches.readingIndices_[numMatchesFound] = matches.readingIndices_[i];
      matches.referencePoints_[numMatchesFound] = matches.referencePoints_[i];
      matches.squaredDistances_[numMatchesFound] = matches.squaredDistances_[i];
      ++numMatchesFound;
    }
  }
  matches.readingIndices_.resize(numMatchesFound);
  matches.referencePoints_.resize(numMatchesFound);
  matches.squaredDistances_.resize(numMatchesFound);

  return matches;
}

std::pair<DataPoints, DataPoints> PointToPlaneIcp::Knn::gatherMatches(Pm::DataPoints& reading, PointToPlaneIcp::Knn::Matches& knnMatches) {
  DataPoints matchedReading{reading.createSimilarEmpty(static_cast<Eigen::Index>(knnMatches.readingIndices_.size()))};
  DataPoints matchedReference{DataPoints::createEmptyXyzNormals(static_cast<Eigen::Index>(knnMatches.readingIndices_.size()))};

  using View = Pm::DataPoints::View;
  View readingFeaturesView(reading.features.block(0, 0, reading.features.rows(), reading.features.cols()));
  View matchedReadingFeaturesView(matchedReading.features.block(0, 0, matchedReading.features.rows(), matchedReading.features.cols()));
  View matchedReferenceFeaturesView(
      matchedReference.features.block(0, 0, matchedReference.features.rows(), matchedReference.features.cols()));
  View matchedReferenceNormalsView(matchedReference.getDescriptorViewByName("normals"));

  for (Eigen::Index i = 0; i < static_cast<Eigen::Index>(knnMatches.readingIndices_.size()); ++i) {
    const Eigen::Index readingIdx{knnMatches.readingIndices_[i]};
    const Voxel& referencePoint{*knnMatches.referencePoints_[i]};

    matchedReadingFeaturesView.col(i) = readingFeaturesView.col(readingIdx);

    matchedReferenceFeaturesView(0, i) = referencePoint.position_.x_;
    matchedReferenceFeaturesView(1, i) = referencePoint.position_.y_;
    matchedReferenceFeaturesView(2, i) = referencePoint.position_.z_;
    matchedReferenceFeaturesView(3, i) = 1.0f;
    matchedReferenceNormalsView(0, i) = referencePoint.normal_.x_;
    matchedReferenceNormalsView(1, i) = referencePoint.normal_.y_;
    matchedReferenceNormalsView(2, i) = referencePoint.normal_.z_;
  }

  return {std::move(matchedReading), std::move(matchedReference)};
}

std::optional<PointToPlaneIcp::Result> PointToPlaneIcp::registerPoints(const Pm::DataPoints& reading,
                                                                       const slam::voxel_hashing::VoxelHashMapCpu& reference,
                                                                       const TransformSe3& initialGuess_T_ref_read) const {
  // Convert transform to matrix.
  const Pm::Matrix44 initialGuess_T_refIn_readIn{TransformSe3::convertToHomogeneousTransformationMatrix(initialGuess_T_ref_read)};

  if (reading.getNbPoints() == 0) {
    throw std::runtime_error("The reading point cloud is empty.");
  }
  if (reference.numPoints_ == 0) {
    throw std::runtime_error("The reference point cloud is empty.");
  }

  Pm::RigidBodyTransformation transformator;

  // Transform reading with T_refIn_readIn to get it into the same frame as the reference, so that we can compute matches and errors in the
  // same frame.
  Pm::DataPoints readingTransformed(reading);
  transformator.inPlaceCompute(initialGuess_T_refIn_readIn, readingTransformed);

  // Init iteration variables.
  static constexpr int dim(4);
  Pm::TransformationParameters T_iter = Pm::Matrix::Identity(dim, dim);
  bool success{true};
  bool problemTurnedDegenerate{false};
  bool maxNumIterationsReached{false};
  float overlap{1.0f};
  size_t iterationCount(0);
  TransformCollection intermediate_T_iters{T_iter};
  Pm::Matches matches;

  // iterations
  while (true) {
    DataPoints stepReading(readingTransformed);

    //-----------------------------
    // Transform Readings
    transformator.inPlaceCompute(T_iter, stepReading);

    //-----------------------------
    // Match to closest point in Reference
    auto knnMatches = Knn::findClosestPoints(stepReading, reference, parameters_.maxNumNeighbors_, parameters_.maxMatchingDistance_,
                                             parameters_.maxNumberThreads_, parameters_.numberOfPointsPerThread_);

    if (knnMatches.readingIndices_.empty()) {
      success = false;
      logging::log(EventSeverity::kWarning,
                   "No matches found between reading and reference point clouds. Stopping PointToPlaneIcp iterations.");
      return std::nullopt;
    }

    //-----------------------------
    // Gather matches into matrices for optimization step
    auto [matchedReading, matchedReference] = Knn::gatherMatches(stepReading, knnMatches);

    //-----------------------------
    // Error minimization
    // equivalent to:
    //   T_iter(i+1)_iter(0) = T_iter(i+1)_iter(i) * T_iter(i)_iter(0)
    auto transformationEstimate = estimateRigidBodyTransformation(matchedReading, matchedReference, parameters_.linearSolverTolerance_);
    if (!transformationEstimate.has_value()) {
      problemTurnedDegenerate = true;
      success = false;
      logging::log(EventSeverity::kWarning, "Degenerate situation encountered during optimization. Stopping PointToPlaneIcp iterations.");
      return std::nullopt;
    }
    T_iter = transformationEstimate.value() * T_iter;
    intermediate_T_iters.push_back(T_iter);

    // in test
    if (iterationCount >= parameters_.maxIterations_) {
      // logging::log(EventSeverity::kDebug, "Maximum number of iterations reached. Stopping PointToPlaneIcp iterations.");
      maxNumIterationsReached = true;
      break;
    }

    if (isTransformImprovementStagnating(intermediate_T_iters, parameters_.smoothLength_, parameters_.translationStagnationThreshold_,
                                         parameters_.rotationStagnationThreshold_)) {
      // logging::log(EventSeverity::kDebug, "Transform improvement stagnating. Stopping PointToPlaneIcp iterations.");
      break;
    }

    // if(transforms[i].hasNaN())
    // throw ConvergenceError("Transformation contains NaN");

    ++iterationCount;
  }

  // Having reached this point, T_iter is equivalent to the composition of all intermediate, optimized transformations: T_iter(i+1)_iter(0)

  // Compute the PointToPlaneIcp-corrected transformation.
  const Pm::TransformationParameters icpCorrected_T_refIn_readIn{T_iter * initialGuess_T_refIn_readIn};

  // Convert the corrected transformation to the output format.
  const Pm::Matrix44 corrected_matrixT_refIn_readIn{icpCorrected_T_refIn_readIn};
  const TransformSe3 corrected_T_origin_read{TransformSe3::convertFromHomogeneousTransformationMatrix(
      initialGuess_T_ref_read.parentFrameId_, initialGuess_T_ref_read.childFrameId_, corrected_matrixT_refIn_readIn)};

  return Result{success, corrected_T_origin_read, std::move(matches), overlap, maxNumIterationsReached, problemTurnedDegenerate};
}

bool PointToPlaneIcp::isTransformImprovementStagnating(const TransformCollection& transforms, const size_t smoothLength,
                                                       const float translationStagnationThreshold,
                                                       const float rotationStagnationThreshold) {
  static constexpr Eigen::Index nbRows{3};
  static constexpr Eigen::Index nbCols{3};

  if (transforms.size() <= smoothLength) {
    return false;
  }

  Pm::Vector conditionVariables{Pm::Vector::Zero(2)};
  for (size_t i = transforms.size() - smoothLength; i < transforms.size(); ++i) {
    const Vector3 prevTranslation(transforms[i - 1].topRightCorner(nbRows, 1));
    const Quaternion prevRotation(Eigen::Matrix<Pm::ScalarType, nbRows, nbCols>(transforms[i - 1].topLeftCorner(nbRows, nbCols)));
    const Vector3 translation(transforms[i].topRightCorner(nbRows, 1));
    const Quaternion rotation(Eigen::Matrix<Pm::ScalarType, nbRows, nbCols>(transforms[i].topLeftCorner(nbRows, nbCols)));

    // Compute delta.
    conditionVariables(0) += std::abs((translation - prevTranslation).norm());
    conditionVariables(1) += std::abs(rotation.angularDistance(prevRotation));
  }

  conditionVariables /= static_cast<Pm::ScalarType>(smoothLength);

  return conditionVariables(0) < translationStagnationThreshold && conditionVariables(1) < rotationStagnationThreshold;
}

std::pair<Pm::Matrix, Pm::Vector> PointToPlaneIcp::formulatePointMatchingConstraints(const Pm::DataPoints& reading,
                                                                                     const Pm::DataPoints& reference) {
  // This function follows the notation and steps from the reference material (see Doxygen).

  const Pm::DataPoints::Index dim{reading.features.rows()};

  // Fetch normal vectors of the reference point cloud (with adjustment if needed)
  auto normalsRef{reference.getDescriptorViewByName("normals").topRows(dim - 1)};

  // Note: Normal vectors must be precalculated to use this error. Use appropriate input filter.
  assert(normalsRef.rows() > 0);

  // Compute cross product of cross = cross(reading X normalsRef)
  Pm::Matrix cross{crossProduct(reading.features, normalsRef)};

  /* Form G, the matrix of stacked rotational and translation constraints */
  // G  = [cross, normals]
  Pm::Matrix G(normalsRef.rows() + cross.rows(), normalsRef.cols());
  G << cross, normalsRef;

  /* Form h, the matrix of residuals*/
  // h is the sum of of dot(deltas, normals)
  const Pm::Matrix deltas{reading.features - reference.features};
  Pm::Matrix h{Pm::Matrix::Zero(1, normalsRef.cols())};
  for (Pm::DataPoints::Index i{0}; i < normalsRef.rows(); ++i) {
    h += (deltas.row(i).array() * normalsRef.row(i).array()).matrix();
  }

  /* Constraint formulation for Ax=b */
  // In the reference material the formulation is   (G * G') * Tau = G * h   , hence:
  // Unadjusted covariance A = G * G'
  Pm::Matrix A = G * G.transpose();  // NOLINT
  // b = -(G' * dot)
  Pm::Vector b = -(G * h.transpose());  // NOLINT

  return {A, b};
}

std::optional<Pm::TransformationParameters> PointToPlaneIcp::estimateRigidBodyTransformation(Pm::DataPoints& reading,
                                                                                             Pm::DataPoints& reference,
                                                                                             const Pm::ScalarType numericalErrorTolerance) {
  using AffineTransform3D = Eigen::Transform<Pm::ScalarType, 3, Eigen::Affine>;

  const Eigen::Index dim{reading.features.rows()};

  // Compute the mean of the matched reading and reference point clouds, which represents their Center Of Mass.
  const Pm::Vector meanReadingMatches{reading.features.topRows(dim - 1).rowwise().mean()};
  const Pm::Vector meanReferenceMatches{reference.features.topRows(dim - 1).rowwise().mean()};

  // Shift the reading and reference point clouds by their mean.
  reading.features.topRows(dim - 1).colwise() -= meanReadingMatches;
  reference.features.topRows(dim - 1).colwise() -= meanReferenceMatches;

  // Formulate optimization constraints based on point-matching.
  auto [A, b] = formulatePointMatchingConstraints(reading, reference);

  // Solve the problem. This is the gist of the optimization where we run least squares to minimize the cost function.
  auto maybeX = solveLinearSystem(A, b, numericalErrorTolerance);
  if (!maybeX.has_value()) {
    logging::log(EventSeverity::kWarning,
                 "Failed to solve linear system for PointToPlaneIcp optimization. This can be caused by a degenerate "
                 "configuration of the matched points, for instance when the matched points are all co-planar, or when there are too few "
                 "matched points.");
    return std::nullopt;
  }

  // Solution vector x, consisting of linearized versions of rotation angles ([pitch, roll, yaw])
  // stacked on top of translational coordinates ([x,y,z])
  Pm::Vector x{maybeX.value()};

  // Convert transform parameters to matrix form.
  // Solution vector x = [alpha, beta, gamma, x, y, z]
  AffineTransform3D T_refMeanMatches_readMeanMatches{AffineTransform3D::Identity()};

  // Normal 6DOF takes the whole rotation vector from the solution to construct the output quaternion
  const Pm::ScalarType rotationAngle{x.head(3).norm()};  // Solution vector x = [<alpha, beta, gamma>, x, y, z]
  T_refMeanMatches_readMeanMatches = Eigen::AngleAxis<Pm::ScalarType>(rotationAngle, x.head(3).stableNormalized());

  // Translation.
  T_refMeanMatches_readMeanMatches.translation() = x.segment(3, 3);  // x=[alpha,beta,gamma,<x,y,z>]

  // Compute the transformations from reading/reference input frame to their mean.
  AffineTransform3D T_refIn_refMeanMatches{AffineTransform3D::Identity()};
  T_refIn_refMeanMatches.translation() = meanReferenceMatches;
  AffineTransform3D T_readIn_readMeanMatches{AffineTransform3D::Identity()};
  T_readIn_readMeanMatches.translation() = meanReadingMatches;

  // Move PointToPlaneIcp transformation back into the input reference frame, removing the mean / CoM offset.
  const AffineTransform3D T_refIn_readIn{T_refIn_refMeanMatches * T_refMeanMatches_readMeanMatches * T_readIn_readMeanMatches.inverse()};
  Pm::Matrix mOut{T_refIn_readIn.matrix()};

  if (mOut != mOut) {
    // Degenerate situation. This can happen when the source and reading clouds
    // are identical, and then b and x above are 0, and the rotation matrix cannot
    // be determined, it comes out full of NaNs. The correct rotation is the identity.
    mOut.block(0, 0, dim - 1, dim - 1) = Pm::Matrix::Identity(dim - 1, dim - 1);
    logging::log(EventSeverity::kWarning, "Self-matching detected. Returning identity transformation.");
  }

  // saves paired points for future introspection
  return mOut;
}

Pm::Matrix PointToPlaneIcp::crossProduct(const Pm::Matrix& A, const Pm::Matrix& B) {
  // Note: A = [x, y, z, 1] and B = [x, y, z] for convenience

  // Expecting matched points
  assert(A.cols() == B.cols());

  // Expecting homogenous coord X eucl. coord
  assert(A.rows() - 1 == B.rows());

  // Expecting homogenous coordinates
  assert(A.rows() == 4);

  const Eigen::Index x{0};
  const Eigen::Index y{1};
  const Eigen::Index z{2};

  Pm::Matrix cross{Pm::Matrix(B.rows(), B.cols())};
  cross.row(x) = A.row(y).array() * B.row(z).array() - A.row(z).array() * B.row(y).array();
  cross.row(y) = A.row(z).array() * B.row(x).array() - A.row(x).array() * B.row(z).array();
  cross.row(z) = A.row(x).array() * B.row(y).array() - A.row(y).array() * B.row(x).array();
  return cross;
}

std::optional<Pm::Vector> PointToPlaneIcp::solveLinearSystem(const Pm::Matrix& A, const Pm::Vector& b,
                                                             const Pm::ScalarType numericalErrorTolerance) {
  assert(A.cols() == A.rows());
  assert(b.cols() == 1);
  assert(b.rows() == A.rows());

  // SVD, exists for all matrices without exception. If there is a solution it will find it despite not being optimum.
  Pm::Vector x = A.cast<double>().jacobiSvd(Eigen::ComputeThinU | Eigen::ComputeThinV).solve(b.cast<double>()).cast<Pm::ScalarType>();

  const Pm::Vector ax{(A * x).eval()};
  if ((b - ax).norm() > numericalErrorTolerance * std::max(A.norm() * x.norm(), b.norm())) {
    std::ostringstream oss;
    oss << "PointMatcher::icp - encountered numerically singular matrix while minimizing point to plane distance. b=" << b.transpose()
        << " !~ A * x=" << (ax).transpose().eval() << ": ||b- ax||=" << (b - ax).norm() << ", ||b||=" << b.norm()
        << ", ||ax||=" << ax.norm();
    logging::log(EventSeverity::kWarning, oss.str());
    return std::nullopt;
  }

  return x;
}

}  // namespace spatial_atlas::slam::algorithms
