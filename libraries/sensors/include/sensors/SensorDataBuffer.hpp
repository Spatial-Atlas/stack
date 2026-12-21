#pragma once

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

#include <logging/EventSink.hpp>

#include "sensors/typedefs.hpp"

namespace spatial_atlas::sensors {

template <typename MeasurementType>
class SensorDataBuffer {
 public:
  using DataVector = std::vector<MeasurementType>;

  enum class BoundaryPolicy {
    kInsideOnly,
    kWithLeftBracket,
    kWithRightBracket,
    kWithBothBrackets,
  };

  const DataVector& measurements() const {
    return measurements_;
  }

  bool empty() const {
    return measurements_.empty();
  }

  std::size_t size() const {
    return measurements_.size();
  }

  const MeasurementType& operator[](const std::size_t index) const {
    return measurements_[index];
  }

  bool addMeasurement(MeasurementType measurement) {
    if (!measurements_.empty() && (measurement.stamp_ <= measurements_.back().stamp_)) {
      logging::log(EventSeverity::kWarning, "Received out-of-order measurement. This may lead to unexpected behavior.");
      return false;
    }

    measurements_.push_back(std::move(measurement));
    return true;
  }

  std::size_t removeOlderThan(const TimePoint& earliestTimestamp) {
    const auto keepBegin = std::lower_bound(
        measurements_.begin(), measurements_.end(), earliestTimestamp,
        [](const MeasurementType& measurement, const TimePoint& cmpTimestamp) { return measurement.stamp_ < cmpTimestamp; });
    const auto numberOfRemovedMeasurements{static_cast<std::size_t>(std::distance(measurements_.begin(), keepBegin))};
    measurements_.erase(measurements_.begin(), keepBegin);
    return numberOfRemovedMeasurements;
  }

  DataVector findMeasurementsInRange(const std::optional<TimePoint>& rangeStartStamp = std::nullopt,
                                     const std::optional<TimePoint>& rangeEndStamp = std::nullopt,
                                     const BoundaryPolicy boundaryPolicy = BoundaryPolicy::kInsideOnly) const {
    const TimePoint effectiveRangeStartStamp{rangeStartStamp.value_or(TimePoint::min())};
    const TimePoint effectiveRangeEndStamp{rangeEndStamp.value_or(TimePoint::max())};
    if (effectiveRangeEndStamp < effectiveRangeStartStamp) {
      logging::log(EventSeverity::kWarning, "Invalid time range: rangeEndStamp is before rangeStartStamp.");
      return {};
    }

    // Find measurements within desired range.
    const auto rangeBeginIt = std::lower_bound(measurements_.begin(), measurements_.end(), effectiveRangeStartStamp,
                                               [](const MeasurementType& measurement, const TimePoint& measurementTimestamp) {
                                                 return measurement.stamp_ < measurementTimestamp;
                                               });
    const auto rangeFinishIt =
        std::upper_bound(rangeBeginIt, measurements_.end(), effectiveRangeEndStamp,
                         [](const TimePoint& lhsStamp, const MeasurementType& rhsMeasurement) { return lhsStamp < rhsMeasurement.stamp_; });

    // Include brackets, if requested
    auto resultBeginIt = rangeBeginIt;
    const bool includeLeftBracket =
        boundaryPolicy == BoundaryPolicy::kWithLeftBracket || boundaryPolicy == BoundaryPolicy::kWithBothBrackets;
    if (includeLeftBracket && resultBeginIt != measurements_.begin()) {
      --resultBeginIt;
    }

    auto resultFinishIt = rangeFinishIt;
    const bool includeRightBracket =
        boundaryPolicy == BoundaryPolicy::kWithRightBracket || boundaryPolicy == BoundaryPolicy::kWithBothBrackets;
    if (includeRightBracket && resultFinishIt != measurements_.end()) {
      ++resultFinishIt;
    }

    return DataVector(resultBeginIt, resultFinishIt);
  }

  void clear() {
    measurements_.clear();
  }

 private:
  DataVector measurements_;
};

}  // namespace spatial_atlas::sensors
