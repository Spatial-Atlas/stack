// kate: replace-tabs off; indent-width 4; indent-mode normal
// vim: ts=4:sw=4:noexpandtab
#include "SortByScalarDescriptorValue.h"

#include <algorithm>
#include <numeric>
#include <vector>

template<typename T>
SortByScalarDescriptorValueDataPointsFilter<T>::SortByScalarDescriptorValueDataPointsFilter(const Parameters& params) :
  PointMatcher<T>::DataPointsFilter("SortByScalarDescriptorValueDataPointsFilter",
                                    SortByScalarDescriptorValueDataPointsFilter::availableParameters(), params),
  descriptorName(Parametrizable::get<std::string>("descriptorName")) {
}

template<typename T>
typename PointMatcher<T>::DataPoints SortByScalarDescriptorValueDataPointsFilter<T>::filter(const DataPoints& input) {
  DataPoints output(input);
  inPlaceFilter(output);
  return output;
}

template<typename T>
void SortByScalarDescriptorValueDataPointsFilter<T>::inPlaceFilter(DataPoints& cloud) {
  const auto pointCount = static_cast<typename DataPoints::Index>(cloud.getNbPoints());
  if (pointCount < 2) {
    return;
  }

  // Descriptor must exist and be scalar, otherwise this filter cannot be applied.
  if (!cloud.descriptorExists(descriptorName, 1)) {
    throw std::runtime_error("Descriptor '" + descriptorName + "' does not exist or does not have the required dimension of 1.");
  }

  // If the cloud is organized, deallocate the index grid to prevent invalid access after reordering points.
  if (cloud.isOrganized()) {
    cloud.deallocateIndexGrid();
  }

  // Sort point indices according to the chosen descriptor.
  std::vector<typename DataPoints::Index> sortedIndices(static_cast<std::size_t>(pointCount));
  std::iota(sortedIndices.begin(), sortedIndices.end(), static_cast<typename DataPoints::Index>(0));
  const auto descriptorView = cloud.getDescriptorViewByName(descriptorName);
  std::stable_sort(
    sortedIndices.begin(), sortedIndices.end(), [&](const typename DataPoints::Index lhs, const typename DataPoints::Index rhs) {
      return descriptorView(0, lhs) < descriptorView(0, rhs);
    });

  // Reorder points according to the sorted indices using temporary matrices.
  Matrix sortedFeatures(cloud.features.rows(), pointCount);
  Matrix sortedDescriptors(cloud.descriptors.rows(), pointCount);
  for (typename DataPoints::Index i = 0; i < pointCount; ++i) {
    const auto sourceIndex = sortedIndices[static_cast<std::size_t>(i)];
    sortedFeatures.col(i) = cloud.features.col(sourceIndex);
    sortedDescriptors.col(i) = cloud.descriptors.col(sourceIndex);
  }

  cloud.features.swap(sortedFeatures);
  cloud.descriptors.swap(sortedDescriptors);
}

template struct SortByScalarDescriptorValueDataPointsFilter<float>;
template struct SortByScalarDescriptorValueDataPointsFilter<double>;
