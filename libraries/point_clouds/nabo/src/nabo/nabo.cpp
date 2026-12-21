/*

Copyright (c) 2010--2011, Stephane Magnenat, ASL, ETHZ, Switzerland
You can contact the author at <stephane at magnenat dot net>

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

#include <algorithm>
#include <limits>
#include <sstream>
#include <stdexcept>

#include "nabo/index_heap.h"
#include "nabo/nabo.h"
#include "nabo/nabo_private.h"

/*!	\file nabo.cpp
        \brief implementation of public interface
        \ingroup private
*/

namespace Nabo {
using namespace std;

template<typename T, typename CloudType>
NearestNeighbourSearch<T, CloudType>::NearestNeighbourSearch(const CloudType& cloud, const Index dim, const unsigned creationOptionFlags) :
  cloud(cloud),
  dim(min(dim, int(cloud.rows()))),
  creationOptionFlags(creationOptionFlags),
  minBound(Vector::Constant(this->dim, numeric_limits<T>::max())),
  maxBound(Vector::Constant(this->dim, numeric_limits<T>::min())) {
  if (cloud.cols() == 0)
    throw std::runtime_error("Cloud has no points");
  if (cloud.rows() == 0)
    throw std::runtime_error("Cloud has 0 dimensions");
}

template<typename T, typename CloudType>
unsigned long NearestNeighbourSearch<T, CloudType>::knn(const Vector& query, IndexVector& indices, Vector& dists2, const Index k,
                                                        const T epsilon, const unsigned optionFlags, const T maxRadius) const {
  const Eigen::Map<const Matrix> queryMatrix(&query.coeff(0, 0), dim, 1);

  // note: this is inefficient, because we copy memory, due to the template-
  // based abstraction of Eigen. High-performance implementation should
  // take care of knnM and then implement knn on top of it.
  // C++0x should solve this with rvalue
  IndexMatrix indexMatrix(k, 1);
  Matrix dists2Matrix(k, 1);
  const unsigned long stats = knn(queryMatrix, indexMatrix, dists2Matrix, k, epsilon, optionFlags, maxRadius);
  indices = indexMatrix.col(0);
  dists2 = dists2Matrix.col(0);
  return stats;
}

template<typename T, typename CloudType>
void NearestNeighbourSearch<T, CloudType>::checkSizesKnn(const Matrix& query, const IndexMatrix& indices, const Matrix& dists2,
                                                         const Index k, const unsigned optionFlags, const Vector* maxRadii) const {
  const bool allowSelfMatch(optionFlags & NearestNeighbourSearch<T, CloudType>::ALLOW_SELF_MATCH);
  if (allowSelfMatch) {
    if (k > cloud.cols())
      throw std::runtime_error("Requesting more points (" + std::to_string(k) + ") than available in cloud (" + std::to_string(cloud.cols())
                               + ")");
  } else {
    if (k > cloud.cols() - 1)
      throw std::runtime_error("Requesting more points (" + std::to_string(k) + ") than available in cloud minus 1 ("
                               + std::to_string(cloud.cols() - 1) + ") (as self match is forbidden)");
  }
  if (query.rows() < dim)
    throw std::runtime_error("Query has less dimensions (" + std::to_string(query.rows()) + ") than requested for cloud ("
                             + std::to_string(dim) + ")");
  if (indices.rows() != k)
    throw std::runtime_error("Index matrix has a different number of rows (" + std::to_string(indices.rows()) + ") than k ("
                             + std::to_string(k) + ")");
  if (indices.cols() != query.cols())
    throw std::runtime_error("Index matrix has a different number of columns (" + std::to_string(indices.cols()) + ") than query ("
                             + std::to_string(query.cols()) + ")");
  if (dists2.rows() != k)
    throw std::runtime_error("Distance matrix has a different number of rows (" + std::to_string(dists2.rows()) + ") than k ("
                             + std::to_string(k) + ")");
  if (dists2.cols() != query.cols())
    throw std::runtime_error("Distance matrix has a different number of columns (" + std::to_string(dists2.cols()) + ") than query ("
                             + std::to_string(query.cols()) + ")");
  if (maxRadii && (maxRadii->size() != query.cols()))
    throw std::runtime_error("Maximum radii vector has not the same length (" + std::to_string(maxRadii->size())
                             + ") than query has columns (" + std::to_string(query.cols()) + ")");
  const unsigned maxOptionFlagsValue(ALLOW_SELF_MATCH | SORT_RESULTS);
  if (optionFlags > maxOptionFlagsValue)
    throw std::runtime_error("OR-ed value of option flags (" + std::to_string(optionFlags) + ") is larger than maximal valid value ("
                             + std::to_string(maxOptionFlagsValue) + ")");
}

template<typename T, typename CloudType>
NearestNeighbourSearch<T, CloudType>* NearestNeighbourSearch<T, CloudType>::create(const CloudType& cloud, const Index dim,
                                                                                   const SearchType preferedType,
                                                                                   const unsigned creationOptionFlags,
                                                                                   const Parameters& additionalParameters) {
  if (dim <= 0)
    throw std::runtime_error("Your space must have at least one dimension");
  switch (preferedType) {
    case KDTREE_LINEAR_HEAP:
      return new KDTreeUnbalancedPtInLeavesImplicitBoundsStackOpt<T, IndexHeapBruteForceVector<Index, T>, CloudType>(
        cloud, dim, creationOptionFlags, additionalParameters);
    default: throw std::runtime_error("Unknown search type");
  }
}

template<typename T, typename CloudType>
NearestNeighbourSearch<T, CloudType>* NearestNeighbourSearch<T, CloudType>::createKDTreeLinearHeap(const CloudType& cloud, const Index dim,
                                                                                                   const unsigned creationOptionFlags,
                                                                                                   const Parameters& additionalParameters) {
  if (dim <= 0)
    throw std::runtime_error("Your space must have at least one dimension");
  return new KDTreeUnbalancedPtInLeavesImplicitBoundsStackOpt<T, IndexHeapBruteForceVector<Index, T>, CloudType>(
    cloud, dim, creationOptionFlags, additionalParameters);
}

template struct NearestNeighbourSearch<float>;
template struct NearestNeighbourSearch<double>;
template struct NearestNeighbourSearch<float, Eigen::Matrix3Xf>;
template struct NearestNeighbourSearch<double, Eigen::Matrix3Xd>;
template struct NearestNeighbourSearch<float, Eigen::Map<const Eigen::Matrix3Xf, Eigen::Aligned>>;
template struct NearestNeighbourSearch<double, Eigen::Map<const Eigen::Matrix3Xd, Eigen::Aligned>>;
} // namespace Nabo
