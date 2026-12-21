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

#include "Parametrizable.h"
#include <boost/format.hpp>
#include <string>

namespace PointMatcherSupport {
using namespace std;

//! Construct an invalid-parameter exception
Parametrizable::InvalidParameter::InvalidParameter(const std::string& reason) : runtime_error(reason) {
}

//! Dump the documentation of this parameter to a stream
std::ostream& operator<<(std::ostream& o, const Parametrizable::ParameterDoc& p) {
  o << p.name << " (default: " << p.defaultValue << ") - " << p.doc;
  if (!p.minValue.empty()) {
    o << " - min: " << p.minValue;
  }
  if (!p.maxValue.empty()) {
    o << " - max: " << p.maxValue;
  }
  return o;
}

//! Dump the documentation of this object to a stream
std::ostream& operator<<(std::ostream& o, const Parametrizable& p) {
  o << p.parametersDoc;
  return o;
}

//! Dump the documentation of these parameters to a stream
std::ostream& operator<<(std::ostream& o, const Parametrizable::ParametersDoc& parameterDocs) {
  for (auto& parameter : parameterDocs) {
    o << "- " << parameter << "\n";
  }
  return o;
}

//! Return always false
bool FalseLexicalComparison(const std::string&, const std::string&) {
  return false;
}

//! Construct a parameter documentation with bounds
Parametrizable::ParameterDoc::ParameterDoc(std::string name, std::string doc, std::string defaultValue, std::string minValue,
                                           std::string maxValue, LexicalComparison comp) :
  name(std::move(name)),
  doc(std::move(doc)),
  defaultValue(std::move(defaultValue)),
  minValue(std::move(minValue)),
  maxValue(std::move(maxValue)),
  comp(std::move(comp)) {
}

//! Construct a parameter documentation without bounds
Parametrizable::ParameterDoc::ParameterDoc(std::string name, std::string doc, std::string defaultValue) :
  name(std::move(name)),
  doc(std::move(doc)),
  defaultValue(std::move(defaultValue)),
  minValue(""),
  maxValue(""),
  comp(FalseLexicalComparison) {
}

//! Construct an unknown class without parameters
Parametrizable::Parametrizable() : className("unknown") {
}

//! Construct with documented parameters
Parametrizable::Parametrizable(std::string className, ParametersDoc paramsDoc, Parameters params) :
  className(std::move(className)), parametersDoc(std::move(paramsDoc)) {
  // fill current parameters from either values passed as argument, or default value
  for (auto parameter : parametersDoc) {
    const string& paramName(parameter.name);
    auto paramIt = params.find(paramName);
    if (paramIt != params.end()) {
      const string& val(paramIt->second);
      if (parameter.comp(val, parameter.minValue)) {
        throw InvalidParameter((boost::format("Value %1% of parameter %2% in class %3% is smaller than minimum admissible value %4%") % val
                                % paramName % className % parameter.minValue)
                                 .str());
      }
      if (parameter.comp(parameter.maxValue, val)) {
        throw InvalidParameter((boost::format("Value %1% of parameter %2% in class %3% is larger than maximum admissible value %4%") % val
                                % paramName % className % parameter.maxValue)
                                 .str());
      }
      parameters[paramName] = val;
    } else {
      parameters[paramName] = parameter.defaultValue;
    }
  }
}

//! Get the value of a parameter, as a string
std::string Parametrizable::getParamValueString(const std::string& paramName) {
  const auto paramIt = parameters.find(paramName);
  if (paramIt == parameters.end()) {
    throw InvalidParameter((boost::format("Parameter %1% does not exist in class %2%") % paramName % className).str());
  }
  // TODO: use string distance to propose close one, copy/paste code from Aseba
  this->parametersUsed.insert(paramIt->first);
  return paramIt->second;
}
} // namespace PointMatcherSupport
