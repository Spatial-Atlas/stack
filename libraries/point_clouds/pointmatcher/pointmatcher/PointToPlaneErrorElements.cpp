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
#include "PointMatcherPrivate.h"

///////////////////////////////////////
// ErrorElements
///////////////////////////////////////

//! Constructor from existing data. This will align the data.
template<typename T>
PointMatcher<T>::PointToPlaneErrorMinimizer::ErrorElements::ErrorElements(const DataPoints& reading,
                                                                          const DataPoints& reference,
                                                                          const OutlierWeights& outlierWeights,
                                                                          const Matches& matches) {
  typedef typename Matches::Ids Ids;
  typedef typename Matches::Dists Dists;

  assert(matches.ids.rows() > 0);
  assert(matches.ids.cols() > 0);
  assert(matches.ids.cols() == reading.features.cols()); //nbpts
  assert(outlierWeights.rows() == matches.ids.rows()); // knn

  const int knn = outlierWeights.rows();
  const int dimFeat = reading.features.rows();
  const int dimReqDesc = reading.descriptors.rows();

  // Count points with no weights
  const int pointsCount = (outlierWeights.array() != 0.0).count();
  if (pointsCount == 0)
    throw ConvergenceError("ErrorMinimizer: no point to minimize");

  Matrix keptFeat(dimFeat, pointsCount);

  Matrix keptDesc;
  if (dimReqDesc > 0)
    keptDesc = Matrix(dimReqDesc, pointsCount);

  Matches keptMatches(Dists(1, pointsCount), Ids(1, pointsCount));
  OutlierWeights keptWeights(1, pointsCount);

  int j = 0;
  int rejectedMatchCount = 0;
  int rejectedPointCount = 0;
  bool matchExist = false;
  this->weightedPointUsedRatio = 0;

  for (int i = 0; i < reading.features.cols(); ++i) //nb pts
  {
    matchExist = false;
    for (int k = 0; k < knn; k++) // knn
    {
      const auto matchDist = matches.dists(k, i);
      if (matchDist == Matches::InvalidDist) {
        continue;
      }

      if (outlierWeights(k, i) != 0.0) {
        if (dimReqDesc > 0)
          keptDesc.col(j) = reading.descriptors.col(i);

        keptFeat.col(j) = reading.features.col(i);
        keptMatches.ids(0, j) = matches.ids(k, i);
        keptMatches.dists(0, j) = matchDist;
        keptWeights(0, j) = outlierWeights(k, i);
        ++j;
        this->weightedPointUsedRatio += outlierWeights(k, i);
        matchExist = true;
      } else {
        rejectedMatchCount++;
      }
    }

    if (matchExist == false) {
      rejectedPointCount++;
    }
  }

  assert(j == pointsCount);

  this->pointUsedRatio = T(j) / T(knn * reading.features.cols());
  this->weightedPointUsedRatio /= T(knn * reading.features.cols());

  assert(dimFeat == reference.features.rows());
  const int dimSourDesc = reference.descriptors.rows();

  Matrix associatedFeat(dimFeat, pointsCount);

  Matrix associatedDesc;
  if (dimSourDesc > 0)
    associatedDesc = Matrix(dimSourDesc, pointsCount);

  // Fetch matched points
  for (int i = 0; i < pointsCount; ++i) {
    const int refIndex(keptMatches.ids(i));
    associatedFeat.col(i) = reference.features.block(0, refIndex, dimFeat, 1);

    if (dimSourDesc > 0)
      associatedDesc.col(i) = reference.descriptors.block(0, refIndex, dimSourDesc, 1);
  }

  // Copy final data to structure
  this->reading = DataPoints(std::move(keptFeat), reading.featureLabels, std::move(keptDesc), reading.descriptorLabels);

  this->reference = DataPoints(std::move(associatedFeat), reference.featureLabels, std::move(associatedDesc), reference.descriptorLabels);

  this->weights = std::move(keptWeights);
  this->matches = std::move(keptMatches);
  this->nbRejectedMatches = std::move(rejectedMatchCount);
  this->nbRejectedPoints = std::move(rejectedPointCount);
}

template struct PointMatcher<float>::PointToPlaneErrorMinimizer::ErrorElements;
template struct PointMatcher<double>::PointToPlaneErrorMinimizer::ErrorElements;