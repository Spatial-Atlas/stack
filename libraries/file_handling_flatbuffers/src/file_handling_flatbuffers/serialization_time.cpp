#include "file_handling_flatbuffers/serialization_time.hpp"

namespace file_handling_flatbuffers {

flatbuffers::Offset<file_handling::fbs::TimePoint> serializeTimePoint(flatbuffers::FlatBufferBuilder& builder, const TimePoint timePoint) {
  const auto timeSinceEpoch = std::chrono::duration_cast<std::chrono::nanoseconds>(timePoint.time_since_epoch());
  return file_handling::fbs::CreateTimePoint(builder, timeSinceEpoch.count());
}

TimePoint deserializeTimePoint(const file_handling::fbs::TimePoint& serializedTimePoint) {
  return TimePoint(std::chrono::nanoseconds(serializedTimePoint.time_since_epoch_ns()));
}

}  // namespace file_handling_flatbuffers
