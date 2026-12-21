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

#ifndef __POINTMATCHER_FUNCTIONS_H
#define __POINTMATCHER_FUNCTIONS_H

#include <cmath>

namespace PointMatcherSupport {
template<typename T>
static inline T anyabs(const T& v) {
  if (v < T(0))
    return -v;
  else
    return v;
}
} // namespace PointMatcherSupport


//! Solves a linear system of the form Ax=b employing the Jacobi SVD algorithm (https://eigen.tuxfamily.org/dox/classEigen_1_1JacobiSVD.html)
//!   This method makes no assumption on the properties of the constraint matrices. SVD exists for all matrices without exception. If there is
//!   a solution it will find it despite not being optimal.
//! @param A[in]  Covariance matrix of the errors.
//! @param b[in]  Matrix of weighted residuals.
//! @param x[out] Solution vector.
//! @return bool  If the linear system could be solved in a numerically stable manner, false otherwise.
template<typename T, typename MatrixA, typename Vector>
bool solveLinearSystem(const MatrixA& A, const Vector& b, Vector& x) {
  static constexpr T kNumericalErrorTolerance{ 1e-5 };

  assert(A.cols() == A.rows());
  assert(b.cols() == 1);
  assert(b.rows() == A.rows());
  assert(x.cols() == 1);
  assert(x.rows() == A.cols());

  // SVD, exists for all matrices without exception. If there is a solution it will find it despite not being optimum.
  x = A.template cast<double>().jacobiSvd(Eigen::ComputeThinU | Eigen::ComputeThinV).solve(b.template cast<double>()).template cast<T>();

  const Vector ax{ (A * x).eval() };
  if ((b - ax).norm() > kNumericalErrorTolerance * std::max(A.norm() * x.norm(), b.norm())) {
    std::cout << "PointMatcher::icp - encountered numerically singular matrix while minimizing point to plane "
                 "distance."
              << " b=" << b.transpose() << " !~ A * x=" << (ax).transpose().eval() << ": ||b- ax||=" << (b - ax).norm()
              << ", ||b||=" << b.norm() << ", ||ax||=" << ax.norm() << "\n";
    return false;
  }

  return true;
}

// TODO(ynava) Deprecate, behavior is not well-justified, as solving the linear problem is not a real performance bottleneck for point-to-plane ICP.
//! Solves a linear system of the form Ax=b, trying out different solvers, with the aim of using the fastest solver for the task.
template<typename T, typename MatrixA, typename Vector>
void solvePossiblyUnderdeterminedLinearSystem(const MatrixA& A, const Vector& b, Vector& x) {
  assert(A.cols() == A.rows());
  assert(b.cols() == 1);
  assert(b.rows() == A.rows());
  assert(x.cols() == 1);
  assert(x.rows() == A.cols());

  typedef typename PointMatcher<T>::Matrix Matrix;

  Eigen::FullPivHouseholderQR<Matrix> Aqr{ A.fullPivHouseholderQr() };
  if (!Aqr.isInvertible()) {
    // Solve reduced problem R1 x = Q1^T b instead of QR x = b, where Q = [Q1 Q2] and R = [ R1 ; R2 ] such that ||R2|| is small (or zero) and therefore A = QR ~= Q1 * R1
    const int rank = Aqr.rank();
    const int rows = A.rows();
    const Matrix Q1t = Aqr.matrixQ().transpose().block(0, 0, rank, rows);
    const Matrix R1 = (Q1t * A * Aqr.colsPermutation()).block(0, 0, rank, rows);

    const bool findMinimalNormSolution = true; // TODO is that what we want?

    // The under-determined system R1 x = Q1^T b is made unique ..
    if (findMinimalNormSolution) {
      // by getting the solution of smallest norm (x = R1^T * (R1 * R1^T)^-1 Q1^T b.
      x = R1.template triangularView<Eigen::Upper>().transpose() * (R1 * R1.transpose()).llt().solve(Q1t * b);
    } else {
      // by solving the simplest problem that yields fewest nonzero components in x
      x.block(0, 0, rank, 1) = R1.block(0, 0, rank, rank).template triangularView<Eigen::Upper>().solve(Q1t * b);
      x.block(rank, 0, rows - rank, 1).setZero();
    }

    x = Aqr.colsPermutation() * x;

    Matrix ax = (A * x).eval();
    if (!b.isApprox(ax, 1e-5)) {
      std::cout << "PointMatcher::icp - encountered almost singular matrix while minimizing point to plane distance. QR solution "
                   "was too inaccurate. Trying more accurate approach using double precision SVD."
                << "\n";
      x =
        A.template cast<double>().jacobiSvd(Eigen::ComputeThinU | Eigen::ComputeThinV).solve(b.template cast<double>()).template cast<T>();
      ax = (A * x).eval();

      if ((b - ax).norm() > 1e-5 * std::max(A.norm() * x.norm(), b.norm())) {
        std::cout << "PointMatcher::icp - encountered numerically singular matrix while minimizing point to plane distance "
                     "and the current workaround remained inaccurate."
                  << " b=" << b.transpose() << " !~ A * x=" << (ax).transpose().eval() << ": ||b- ax||=" << (b - ax).norm()
                  << ", ||b||=" << b.norm() << ", ||ax||=" << ax.norm() << "\n";
      }
    }
  } else {
    // Cholesky decomposition
    x = A.llt().solve(b);
  }
}


#endif // __POINTMATCHER_FUNCTIONS_H
