// kate: replace-tabs off; indent-width 4; indent-mode normal
// vim: ts=4:sw=4:noexpandtab
#pragma once

#include "PointMatcher.h"

#include <string>

//! Sort points in ascending order according to a scalar descriptor.
template<typename T>
struct SortByScalarDescriptorValueDataPointsFilter : public PointMatcher<T>::DataPointsFilter {
  typedef PointMatcherSupport::Parametrizable Parametrizable;
  typedef PointMatcherSupport::Parametrizable P;
  typedef Parametrizable::Parameters Parameters;
  typedef Parametrizable::ParameterDoc ParameterDoc;
  typedef Parametrizable::ParametersDoc ParametersDoc;

  typedef typename PointMatcher<T>::DataPoints DataPoints;
  typedef typename PointMatcher<T>::Matrix Matrix;

  inline static const std::string description() {
    return "Sort points in ascending order according to a scalar descriptor value.";
  }

  inline static const ParametersDoc availableParameters() {
    return { { "descriptorName", "Name of the scalar descriptor used for sorting", "time" } };
  }

  const std::string descriptorName;

  SortByScalarDescriptorValueDataPointsFilter(const Parameters& params = Parameters());
  virtual ~SortByScalarDescriptorValueDataPointsFilter() = default;

  virtual DataPoints filter(const DataPoints& input);
  virtual void inPlaceFilter(DataPoints& cloud);
};
