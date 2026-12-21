// kate: replace-tabs off; indent-width 4; indent-mode normal
// vim: ts=4:sw=4:noexpandtab
/*

Copyright (c) 2010--2012,
François Pomerleau and Stephane Magnenat, ASL, ETHZ, Switzerland
You can contact the authors at <f dot pomerleau at gmail dot com> and
<stephane at magnenat dot net>

All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:
    * Redistributions of source code must retain the above copyright
      notice, this list of conditions and the following disclaimer.
    * Redistributions in binary form must reproduce the above copyright
      notice, this list of conditions and the following disclaimer in the
      documentation and/or other materials provided with the distribution.
    * Neither the name of the <organization> nor the
      names of its contributors may be used to endorse or promote products
      derived from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL ETH-ASL BE LIABLE FOR ANY
DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

*/

#include "PointMatcher.h"

#include "Eigen/SVD"

#include "PointMatcherPrivate.h"
#include "Functions.h"

using namespace Eigen;
using namespace std;

///////////////////////////////////////
// PointToPlaneErrorMinimizer
///////////////////////////////////////

template<typename T>
void PointMatcher<T>::PointToPlaneErrorMinimizer::formulatePointMatchingConstraints(const ErrorElements& mPts, Matrix& A, Vector& b) const {
  // This function follows the notation and steps from the reference material (see Doxygen).

  const Index dim{ mPts.reading.features.rows() };

  // Fetch normal vectors of the reference point cloud (with adjustment if needed)
  auto normalRef{ mPts.reference.getDescriptorViewByName("normals").topRows(dim - 1) };

  // Note: Normal vector must be precalculated to use this error. Use appropriate input filter.
  assert(normalRef.rows() > 0);

  // Compute cross product of cross = cross(reading X normalRef)
  Matrix cross{ this->crossProduct(mPts.reading.features, normalRef) };

  /* Form G, the matrix of stacked rotational and translation constraints */
  // G  = [cross, normals]
  Matrix G(normalRef.rows() + cross.rows(), normalRef.cols());
  G << cross, normalRef;

  /* Form h, the matrix of residuals*/
  // h is the sum of of dot(deltas, normals)
  const Matrix deltas{ mPts.reading.features - mPts.reference.features };
  Matrix h{ Matrix::Zero(1, normalRef.cols()) };
  for (Index i{ 0 }; i < normalRef.rows(); ++i) {
    h += (deltas.row(i).array() * normalRef.row(i).array()).matrix();
  }

  /* Constraint formulation for Ax=b */
  // In the reference material the formulation is   (G * G') * Tau = G * h   , hence:
  // Unadjusted covariance A = G * G'
  A = G * G.transpose();
  // b = -(G' * dot)
  b = -(G * h.transpose());
}

template<typename T>
typename PointMatcher<T>::TransformationParameters PointMatcher<T>::PointToPlaneErrorMinimizer::compute(
  const DataPoints& reading,
  const DataPoints& reference,
  const OutlierWeights& outlierWeights,
  const Matches& matches) {
  // generates pairs of matching points
  typename PointToPlaneErrorMinimizer::ErrorElements matchedPoints(reading, reference, outlierWeights, matches);
  const int dim = matchedPoints.reading.features.rows();

  // Compute the mean of the matched reading and reference point clouds, which represents their Center Of Mass.
  const Vector meanReadingMatches{ matchedPoints.reading.features.topRows(dim - 1).rowwise().mean() };
  const Vector meanReferenceMatches{ matchedPoints.reference.features.topRows(dim - 1).rowwise().mean() };

  // Shift the reading and reference point clouds by their mean.
  matchedPoints.reading.features.topRows(dim - 1).colwise() -= meanReadingMatches;
  matchedPoints.reference.features.topRows(dim - 1).colwise() -= meanReferenceMatches;

  // Formulate optimization constraints based on point-matching.
  Matrix A;
  Vector b;
  formulatePointMatchingConstraints(matchedPoints, A, b);

  // Solution vector x, consisting of linearized versions of rotation angles ([pitch, roll, yaw])
  // stacked on top of translational coordinates ([x,y,z])
  Vector x(A.rows());

  // Solve the problem. This is the gist of the optimization where we run least squares to minimize the cost function.
  solvePossiblyUnderdeterminedLinearSystem<T>(A, b, x);

  // Convert transform parameters to matrix form.
  // Solution vector x = [alpha, beta, gamma, x, y, z]
  Eigen::Transform<T, 3, Eigen::Affine> T_refMeanMatches_readMeanMatches{ Eigen::Transform<T, 3, Eigen::Affine>::Identity() };

  // Normal 6DOF takes the whole rotation vector from the solution to construct the output quaternion
  const T rotationAngle{ x.head(3).norm() }; // Solution vector x = [<alpha, beta, gamma>, x, y, z]
  T_refMeanMatches_readMeanMatches = Eigen::AngleAxis<T>(rotationAngle, x.head(3).stableNormalized());


  // Translation.
  T_refMeanMatches_readMeanMatches.translation() = x.segment(3, 3); //x=[alpha,beta,gamma,<x,y,z>]

  // Compute the transformations from reading/reference input frame to their mean.
  Eigen::Transform<T, 3, Eigen::Affine> T_refIn_refMeanMatches{ Eigen::Transform<T, 3, Eigen::Affine>::Identity() };
  T_refIn_refMeanMatches.translation() = meanReferenceMatches;
  Eigen::Transform<T, 3, Eigen::Affine> T_readIn_readMeanMatches{ Eigen::Transform<T, 3, Eigen::Affine>::Identity() };
  T_readIn_readMeanMatches.translation() = meanReadingMatches;

  // Move ICP transformation back into the input reference frame, removing the mean / CoM offset.
  const Eigen::Transform<T, 3, Eigen::Affine> T_refIn_readIn{ T_refIn_refMeanMatches * T_refMeanMatches_readMeanMatches
                                                              * T_readIn_readMeanMatches.inverse() };
  Matrix mOut = T_refIn_readIn.matrix();

  if (mOut != mOut) {
    // Degenerate situation. This can happen when the source and reading clouds
    // are identical, and then b and x above are 0, and the rotation matrix cannot
    // be determined, it comes out full of NaNs. The correct rotation is the identity.
    mOut.block(0, 0, dim - 1, dim - 1) = Matrix::Identity(dim - 1, dim - 1);
  }

  // saves paired points for future introspection
  this->lastErrorElements = std::move(matchedPoints);

  return mOut;
}

template<typename T>
T PointMatcher<T>::PointToPlaneErrorMinimizer::getOverlap() const {

  // Gather some information on what kind of point cloud we have
  const bool hasReferenceDensity = this->lastErrorElements.reference.descriptorExists("densities");

  const int nbPoints = this->lastErrorElements.reading.features.cols();
  const int dim = this->lastErrorElements.reading.features.rows();

  // basic safety check
  if (nbPoints == 0) {
    throw std::runtime_error("Error, last error element empty. Error minimizer needs to be called at least once before using this method.");
  }

  // optimal case
  if (hasReferenceDensity) {
    // find median density

    Matrix densities = this->lastErrorElements.reference.getDescriptorViewByName("densities");
    vector<T> values(densities.data(), densities.data() + densities.size());

    // sort up to half the values
    nth_element(values.begin(), values.begin() + (values.size() * 0.5), values.end());
  } else {
    LOG_INFO_STREAM(
      "PointToPlaneErrorMinimizer - warning, no sensor noise and density. Using best estimate given outlier rejection instead.");
    return this->getWeightedPointUsedRatio();
  }


  const Vector dists =
    (this->lastErrorElements.reading.features.topRows(dim - 1) - this->lastErrorElements.reference.features.topRows(dim - 1))
      .colwise()
      .norm();


  // here we can only loop through a list of links, but we are interested in whether or not
  // a point has at least one valid match.
  int count = 0;
  int nbUniquePoint = 1;
  Vector lastValidPoint = this->lastErrorElements.reading.features.col(0) * 2.;
  for (int i = 0; i < nbPoints; i++) {
    const Vector point = this->lastErrorElements.reading.features.col(i);

    if (lastValidPoint != point) {
      // NOTE: we tried with the projected distance over the normal vector before:
      // projectionDist = delta dotProduct n.normalized()
      // but this doesn't make sense

      lastValidPoint = point;
      count++;
    }

    // Count unique points
    if (i > 0) {
      if (point != this->lastErrorElements.reading.features.col(i - 1))
        nbUniquePoint++;
    }
  }
  //cout << "count: " << count << ", nbUniquePoint: " << nbUniquePoint << ", this->lastErrorElements.nbRejectedPoints: " << this->lastErrorElements.nbRejectedPoints << "\n";

  return (T)count / (T)(nbUniquePoint + this->lastErrorElements.nbRejectedPoints);
}

//! Return the ratio of how many points were used (with weight) for error minimization
template<typename T>
T PointMatcher<T>::PointToPlaneErrorMinimizer::getWeightedPointUsedRatio() const {
  return lastErrorElements.weightedPointUsedRatio;
}

//! Helper function doing the cross product in 3D
template<typename T>
typename PointMatcher<T>::Matrix PointMatcher<T>::PointToPlaneErrorMinimizer::crossProduct(const Matrix& A, const Matrix& B) {
  //Note: A = [x, y, z, 1] and B = [x, y, z] for convenience

  // Expecting matched points
  assert(A.cols() == B.cols());

  // Expecting homogenous coord X eucl. coord
  assert(A.rows() - 1 == B.rows());

  // Expecting homogenous coordinates
  assert(A.rows() == 4);

  const unsigned int x = 0;
  const unsigned int y = 1;
  const unsigned int z = 2;

  Matrix cross{ Matrix(B.rows(), B.cols()) };
  cross.row(x) = A.row(y).array() * B.row(z).array() - A.row(z).array() * B.row(y).array();
  cross.row(y) = A.row(z).array() * B.row(x).array() - A.row(x).array() * B.row(z).array();
  cross.row(z) = A.row(x).array() * B.row(y).array() - A.row(y).array() * B.row(x).array();
  return cross;
}


template struct PointMatcher<float>::PointToPlaneErrorMinimizer;
template struct PointMatcher<double>::PointToPlaneErrorMinimizer;
