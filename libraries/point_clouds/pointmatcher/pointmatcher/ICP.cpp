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
#include "Timer.h"

#include "LoggerImpl.h"
#include "DataPointsFiltersImpl.h"
#include "MatchersImpl.h"
#include "OutlierFiltersImpl.h"
#include "TransformationCheckersImpl.h"
#include "InspectorsImpl.h"

#include <yaml-cpp/yaml.h>

using namespace std;
using namespace PointMatcherSupport;

//! Construct an invalid--module-type exception
InvalidModuleType::InvalidModuleType(const std::string& reason) : runtime_error(reason) {
}

//! Clean chain up, empty all filters and delete associated objects
template<typename T>
void PointMatcher<T>::ICP::cleanup() {
  readingDataPointsFilters.clear();
  readingStepDataPointsFilters.clear();
  referenceDataPointsFilters.clear();
  matcher.reset();
  outlierFilters.clear();
  transformationCheckers.clear();
  inspector.reset();
}

//! Construct an ICP algorithm that works in most of the cases
template<typename T>
void PointMatcher<T>::ICP::setDefault() {
  this->cleanup();

  this->readingDataPointsFilters.push_back(std::make_shared<typename DataPointsFiltersImpl<T>::RandomSamplingDataPointsFilter>());
  this->referenceDataPointsFilters.push_back(std::make_shared<typename DataPointsFiltersImpl<T>::SurfaceNormalDataPointsFilter>());
  this->outlierFilters.push_back(std::make_shared<typename OutlierFiltersImpl<T>::TrimmedDistOutlierFilter>());
  this->matcher = std::make_shared<typename MatchersImpl<T>::KDTreeMatcher>();
  this->transformationCheckers.push_back(std::make_shared<typename TransformationCheckersImpl<T>::CounterTransformationChecker>());
  this->transformationCheckers.push_back(std::make_shared<typename TransformationCheckersImpl<T>::DifferentialTransformationChecker>());
  this->inspector = std::make_shared<typename InspectorsImpl<T>::NullInspector>();
}

//! Construct an ICP algorithm from a YAML file
template<typename T>
void PointMatcher<T>::ICP::loadFromYaml(std::istream& in) {
  this->cleanup();

  YAML::Node doc = YAML::Load(in);
  typedef set<string> StringSet;
  StringSet usedModuleTypes;

  // Fix for issue #6: compilation on gcc 4.4.4
  //PointMatcher<T> pm;
  const PointMatcher& pm = PointMatcher::get();

  usedModuleTypes.insert(createModuleFromRegistrar("logger", doc, pm.REG(Logger), logger));
  usedModuleTypes.insert(createModulesFromRegistrar("readingDataPointsFilters", doc, pm.REG(DataPointsFilter), readingDataPointsFilters));
  usedModuleTypes.insert(
    createModulesFromRegistrar("readingStepDataPointsFilters", doc, pm.REG(DataPointsFilter), readingStepDataPointsFilters));
  usedModuleTypes.insert(
    createModulesFromRegistrar("referenceDataPointsFilters", doc, pm.REG(DataPointsFilter), referenceDataPointsFilters));

  usedModuleTypes.insert(createModuleFromRegistrar("matcher", doc, pm.REG(Matcher), matcher));
  usedModuleTypes.insert(createModulesFromRegistrar("outlierFilters", doc, pm.REG(OutlierFilter), outlierFilters));

  usedModuleTypes.insert(createModulesFromRegistrar("transformationCheckers", doc, pm.REG(TransformationChecker), transformationCheckers));
  usedModuleTypes.insert(createModuleFromRegistrar("inspector", doc, pm.REG(Inspector), inspector));


  // FIXME: this line cause segfault when there is an error in the yaml file...
  //loadAdditionalYAMLContent(doc);

  // check YAML entries that do not correspend to any module
  for (auto moduleTypeIt = doc.begin(); moduleTypeIt != doc.end(); ++moduleTypeIt) {
    auto moduleType = moduleTypeIt->first.as<std::string>();
    if (usedModuleTypes.find(moduleType) == usedModuleTypes.end())
      throw InvalidModuleType((boost::format("Module type %1% does not exist") % moduleType).str());
  }
}

//! Return the remaining number of points in reading after prefiltering but before the iterative process
template<typename T>
unsigned PointMatcher<T>::ICP::getPrefilteredReadingPtsCount() const {
  return prefilteredReadingPtsCount;
}

//! Return the remaining number of points in the reference after prefiltering but before the iterative process
template<typename T>
unsigned PointMatcher<T>::ICP::getPrefilteredReferencePtsCount() const {
  return prefilteredReferencePtsCount;
}

//! Return the flag that informs if we reached the maximum number of iterations during the last iterative process
template<typename T>
bool PointMatcher<T>::ICP::getMaxNumIterationsReached() const {
  return maxNumIterationsReached;
}

//! Instantiate modules if their names are in the YAML file
template<typename T>
template<typename R>
const std::string& PointMatcher<T>::ICP::createModulesFromRegistrar(const std::string& regName, const YAML::Node& doc, const R& registrar,
                                                                    std::vector<std::shared_ptr<typename R::TargetType> >& modules) {
  const YAML::Node reg = doc[regName];
  if (reg) {
    //cout << regName << "\n";
    for (auto moduleIt = reg.begin(); moduleIt != reg.end(); ++moduleIt) {
      const YAML::Node& module(*moduleIt);
      modules.push_back(registrar.createFromYAML(module));
    }
  }
  return regName;
}

//! Instantiate a module if its name is in the YAML file
template<typename T>
template<typename R>
const std::string& PointMatcher<T>::ICP::createModuleFromRegistrar(const std::string& regName, const YAML::Node& doc, const R& registrar,
                                                                   std::shared_ptr<typename R::TargetType>& module) {
  const YAML::Node reg = doc[regName];
  if (reg) {
    //cout << regName << "\n";
    module = registrar.createFromYAML(reg);
  } else
    module.reset();
  return regName;
}

//! Perform ICP from initial guess and return optimised transformation matrix
template<typename T>
typename PointMatcher<T>::TransformationParameters PointMatcher<T>::ICP::registerPoints(const DataPoints& readingIn,
                                                                                        const DataPoints& referenceIn,
                                                                                        const TransformationParameters& T_refIn_readIn,
                                                                                        const bool initializeMatcherWithInputReference) {
  // Ensuring minimum definition of components
  if (!this->matcher)
    throw runtime_error("You must setup a matcher before running ICP");
  if (!this->inspector)
    throw runtime_error("You must setup an inspector before running ICP");

  this->inspector->init();

  timer t; // Print how long take the algo

  // Initialize the matcher and reference holder only if required explicitly.
  if (initializeMatcherWithInputReference || !this->matcherIsInitialized) {
    initReference(referenceIn);
  }

  // statistics on last step
  this->inspector->addStat("ReferencePreprocessingDuration", t.elapsed());
  this->inspector->addStat("ReferenceInPointCount", referenceIn.features.cols());
  this->inspector->addStat("ReferencePointCount", this->referenceFiltered.features.cols());
  LOG_INFO_STREAM("PointMatcher::icp - reference pre-processing took " << t.elapsed() << " [s]");
  this->prefilteredReferencePtsCount = this->referenceFiltered.features.cols();

  return registerPointsWithTransformedReference(readingIn, this->referenceFiltered, this->T_refIn_refMean, T_refIn_readIn);
}

template<typename T>
bool PointMatcher<T>::ICP::initReference(const DataPoints& referenceIn) {
  const long int nbPtsReference{ referenceIn.features.cols() };
  if (nbPtsReference == 0) {
    this->matcherIsInitialized = false;
    return false;
  }

  // Reset reference and transformation.
  const long int dim{ referenceIn.features.rows() };
  this->referenceFiltered = referenceIn;

  // Reset transformation from reference frame to reference centroid.
  this->T_refIn_refMean = Matrix::Identity(dim, dim);

  // Apply filters to reference.
  this->referenceDataPointsFilters.init();
  this->referenceDataPointsFilters.apply(this->referenceFiltered);

  // Create intermediate frame at the center of mass of reference pts cloud
  //  this helps to solve for rotations
  const Vector meanReference{ this->referenceFiltered.features.rowwise().mean() };
  this->T_refIn_refMean.block(0, dim - 1, dim - 1, 1) = meanReference.head(dim - 1);

  // Readjust reference position:
  // 	Reference was originally expressed in the frame <refIn>
  // 	from here on reference is expressed in frame <refMean>
  // 	Shortcut to do T_refIn_refMean.inverse() * reference
  this->referenceFiltered.features.topRows(dim - 1).colwise() -= meanReference.head(dim - 1);

  // Init matcher with reference points centered. on its mean
  this->matcher->resetVisitCount();
  this->matcher->init(this->referenceFiltered);
  this->matcherIsInitialized = true;

  return true;
}

//! Perform ICP using an already-transformed reference and with an already-initialized matcher
template<typename T>
typename PointMatcher<T>::TransformationParameters PointMatcher<T>::ICP::registerPointsWithTransformedReference(
  const DataPoints& readingIn,
  const DataPoints& reference,
  const TransformationParameters& T_refIn_refMean,
  const TransformationParameters& T_refIn_readIn) {
  const int dim(reference.features.rows());

  if (T_refIn_readIn.cols() != T_refIn_readIn.rows()) {
    throw runtime_error("The initial transformation matrix must be squared.");
  }
  if (dim != T_refIn_readIn.cols()) {
    throw runtime_error("The shape of initial transformation matrix must be NxN. "
                        "Where N is the number of rows in the read/reference scans.");
  }

  timer t; // Print how long take the algo

  // Apply readings filters
  // reading is express in frame <readIn>
  DataPoints reading(readingIn);
  //const int nbPtsReading = reading.features.cols();
  this->readingDataPointsFilters.init();
  this->readingDataPointsFilters.apply(reading);

  if (reading.getNbPoints() == 0) {
    throw runtime_error("The reading point cloud is empty.");
  }

  // Create intermediate frame at the center of mass of reading pts cloud
  //  this helps to solve for rotations
  // const Vector meanReading{reading.features.rowwise().mean()};
  const Vector meanReading{ Vector::Zero(3, 1) };
  Matrix T_readIn_readMean{ Matrix::Identity(dim, dim) };
  T_readIn_readMean.block(0, dim - 1, dim - 1, 1) = meanReading.head(dim - 1);

  // Readjust reading position:
  reading.features.topRows(dim - 1).colwise() -= meanReading.head(dim - 1);

  // Reajust reading position:
  // from here reading is express in frame <refMean>
  const TransformationParameters T_refMean_readMean{ this->T_refIn_refMean.inverse() * T_refIn_readIn * T_readIn_readMean };
  this->transformation.inPlaceCompute(T_refMean_readMean, reading);

  // Prepare reading filters used in the loop
  this->readingStepDataPointsFilters.init();

  // Since reading and reference are express in <refMean>
  // the frame <refMean> is equivalent to the frame <iter(0)>
  TransformationParameters T_iter = Matrix::Identity(dim, dim);

  bool iterate(true);
  this->maxNumIterationsReached = false;
  this->transformationCheckers.init(T_iter, iterate);

  size_t iterationCount(0);

  // statistics on last step
  this->inspector->addStat("ReadingPreprocessingDuration", t.elapsed());
  this->inspector->addStat("ReadingInPointCount", readingIn.features.cols());
  this->inspector->addStat("ReadingPointCount", reading.features.cols());
  LOG_INFO_STREAM("PointMatcher::icp - reading pre-processing took " << t.elapsed() << " [s]");
  this->prefilteredReadingPtsCount = reading.features.cols();
  t.restart();

  // iterations
  while (iterate) {
    DataPoints stepReading(reading);

    //-----------------------------
    // Apply step filter
    this->readingStepDataPointsFilters.apply(stepReading);

    //-----------------------------
    // Transform Readings
    this->transformation.inPlaceCompute(T_iter, stepReading);

    //-----------------------------
    // Match to closest point in Reference
    this->matches = this->matcher->findClosests(stepReading);

    //-----------------------------
    // Detect outliers
    this->outlierWeights = this->outlierFilters.compute(stepReading, reference, this->matches);

    assert(this->outlierWeights.rows() == this->matches.ids.rows());
    assert(this->outlierWeights.cols() == this->matches.ids.cols());


    //-----------------------------
    // Dump
    this->inspector->dumpIteration(
      iterationCount, T_iter, reference, stepReading, this->matches, this->outlierWeights, this->transformationCheckers);

    //-----------------------------
    // Error minimization
    // equivalent to:
    //   T_iter(i+1)_iter(0) = T_iter(i+1)_iter(i) * T_iter(i)_iter(0)
    T_iter = this->errorMinimizer.compute(stepReading, reference, this->outlierWeights, this->matches) * T_iter;

    // in test
    try {
      this->transformationCheckers.check(T_iter, iterate);
    } catch (const typename TransformationCheckersImpl<T>::CounterTransformationChecker::MaxNumIterationsReached& e) {
      iterate = false;
      this->maxNumIterationsReached = true;
    }

    ++iterationCount;
  }

  // Having reached this point, T_iter is equivalent to the composition of all intermediate, optimized transformations: T_iter(i+1)_iter(0)

  this->inspector->addStat("IterationsCount", iterationCount);
  this->inspector->addStat("PointCountTouched", this->matcher->getVisitCount());
  this->matcher->resetVisitCount();
  this->inspector->addStat("OverlapRatio", this->errorMinimizer.getWeightedPointUsedRatio());
  this->inspector->addStat("ConvergenceDuration", t.elapsed());
  this->inspector->finish(iterationCount);

  LOG_INFO_STREAM("PointMatcher::icp - " << iterationCount << " iterations took " << t.elapsed() << " [s]");

  // Compute the ICP-corrected transformation from reading to reference mean.
  const TransformationParameters icpCorrected_T_refMean_readMean{ T_iter * T_refMean_readMean };

  // Move transformation back to original coordinate (without center of mass / mean)
  const TransformationParameters icpCorrected_T_refIn_readIn{ T_refIn_refMean * icpCorrected_T_refMean_readMean
                                                              * T_readIn_readMean.inverse() };

  return icpCorrected_T_refIn_readIn;
}

template struct PointMatcher<float>::ICP;
template struct PointMatcher<double>::ICP;