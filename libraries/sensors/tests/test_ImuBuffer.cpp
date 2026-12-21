#include <gtest/gtest.h>

#include <chrono>
#include <optional>
#include <utility>

#include "sensors/ImuStamped.hpp"

namespace spatial_atlas::sensors {

ImuStamped makeImuMeasurement(const int64_t timestampNanoseconds) {
  return ImuStamped(TimePoint(std::chrono::nanoseconds(timestampNanoseconds)), "imu", Vector3::Zero(), Vector3::Zero());
}

struct DummySensorMeasurement {
  TimePoint stamp_;
  int value_;
};

TEST(ImuBufferTest, AddMeasurementKeepsMeasurementsSortedByTimestamp) {
  ImuBuffer imuBuffer;
  EXPECT_TRUE(imuBuffer.addMeasurement(makeImuMeasurement(30)));
  EXPECT_FALSE(imuBuffer.addMeasurement(makeImuMeasurement(10)));
  EXPECT_FALSE(imuBuffer.addMeasurement(makeImuMeasurement(20)));

  ASSERT_EQ(imuBuffer.measurements().size(), 1U);
  EXPECT_EQ(imuBuffer.measurements()[0].stamp_, TimePoint(std::chrono::nanoseconds(30)));
}

TEST(ImuBufferTest, RemoveOlderThanRemovesStrictlyOlderMeasurements) {
  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(makeImuMeasurement(10));
  imuBuffer.addMeasurement(makeImuMeasurement(20));
  imuBuffer.addMeasurement(makeImuMeasurement(30));

  const std::size_t removedMeasurements = imuBuffer.removeOlderThan(TimePoint(std::chrono::nanoseconds(20)));
  EXPECT_EQ(removedMeasurements, 1U);
  ASSERT_EQ(imuBuffer.measurements().size(), 2U);
  EXPECT_EQ(imuBuffer.measurements()[0].stamp_, TimePoint(std::chrono::nanoseconds(20)));
  EXPECT_EQ(imuBuffer.measurements()[1].stamp_, TimePoint(std::chrono::nanoseconds(30)));
}

TEST(ImuBufferTest, RemoveOlderThanWithMaxAgeRemovesCorrectMeasurements) {
  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(makeImuMeasurement(10));
  imuBuffer.addMeasurement(makeImuMeasurement(20));
  imuBuffer.addMeasurement(makeImuMeasurement(30));
  imuBuffer.addMeasurement(makeImuMeasurement(40));

  // Remove measurements older than (timestamp=40, maxAge=15) => keep >= 25
  std::size_t removed = imuBuffer.removeOlderThan(TimePoint(std::chrono::nanoseconds(40)) - TimeDuration(std::chrono::nanoseconds(15)));
  EXPECT_EQ(removed, 2U);
  ASSERT_EQ(imuBuffer.measurements().size(), 2U);
  EXPECT_EQ(imuBuffer.measurements()[0].stamp_, TimePoint(std::chrono::nanoseconds(30)));
  EXPECT_EQ(imuBuffer.measurements()[1].stamp_, TimePoint(std::chrono::nanoseconds(40)));

  // Remove with maxAge=0 (should remove all older than 40)
  removed = imuBuffer.removeOlderThan(TimePoint(std::chrono::nanoseconds(40)) - TimeDuration(0));
  EXPECT_EQ(removed, 1U);
  ASSERT_EQ(imuBuffer.measurements().size(), 1U);
  EXPECT_EQ(imuBuffer.measurements()[0].stamp_, TimePoint(std::chrono::nanoseconds(40)));

  // Remove with maxAge large enough to keep all
  ImuBuffer imuBuffer2;
  imuBuffer2.addMeasurement(makeImuMeasurement(10));
  imuBuffer2.addMeasurement(makeImuMeasurement(20));
  imuBuffer2.addMeasurement(makeImuMeasurement(30));
  imuBuffer2.addMeasurement(makeImuMeasurement(40));
  removed = imuBuffer2.removeOlderThan(TimePoint(std::chrono::nanoseconds(40)) - TimeDuration(std::chrono::nanoseconds(100)));
  EXPECT_EQ(removed, 0U);
  ASSERT_EQ(imuBuffer2.measurements().size(), 4U);
}

TEST(ImuBufferTest, findMeasurementsInRangeReturnsMeasurementsWithinInclusiveRange) {
  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(makeImuMeasurement(10));
  imuBuffer.addMeasurement(makeImuMeasurement(20));
  imuBuffer.addMeasurement(makeImuMeasurement(30));
  imuBuffer.addMeasurement(makeImuMeasurement(40));

  const auto measurements =
      imuBuffer.findMeasurementsInRange(TimePoint(std::chrono::nanoseconds(15)), TimePoint(std::chrono::nanoseconds(30)));
  ASSERT_EQ(measurements.size(), 2U);
  EXPECT_EQ(measurements[0].stamp_, TimePoint(std::chrono::nanoseconds(20)));
  EXPECT_EQ(measurements[1].stamp_, TimePoint(std::chrono::nanoseconds(30)));
}

TEST(ImuBufferTest, findMeasurementsInRangeReturnsEmptyForInvalidRange) {
  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(makeImuMeasurement(10));

  const auto measurements =
      imuBuffer.findMeasurementsInRange(TimePoint(std::chrono::nanoseconds(20)), TimePoint(std::chrono::nanoseconds(10)));
  EXPECT_TRUE(measurements.empty());
}

TEST(ImuBufferTest, findMeasurementsInRangeAllowsOpenStart) {
  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(makeImuMeasurement(10));
  imuBuffer.addMeasurement(makeImuMeasurement(20));
  imuBuffer.addMeasurement(makeImuMeasurement(30));

  const auto measurements = imuBuffer.findMeasurementsInRange(std::nullopt, TimePoint(std::chrono::nanoseconds(20)));
  ASSERT_EQ(measurements.size(), 2U);
  EXPECT_EQ(measurements[0].stamp_, TimePoint(std::chrono::nanoseconds(10)));
  EXPECT_EQ(measurements[1].stamp_, TimePoint(std::chrono::nanoseconds(20)));
}

TEST(ImuBufferTest, findMeasurementsInRangeAllowsOpenEnd) {
  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(makeImuMeasurement(10));
  imuBuffer.addMeasurement(makeImuMeasurement(20));
  imuBuffer.addMeasurement(makeImuMeasurement(30));

  const auto measurements = imuBuffer.findMeasurementsInRange(TimePoint(std::chrono::nanoseconds(20)), std::nullopt);
  ASSERT_EQ(measurements.size(), 2U);
  EXPECT_EQ(measurements[0].stamp_, TimePoint(std::chrono::nanoseconds(20)));
  EXPECT_EQ(measurements[1].stamp_, TimePoint(std::chrono::nanoseconds(30)));
}

TEST(ImuBufferTest, findMeasurementsInRangeCanIncludeLeftBracket) {
  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(makeImuMeasurement(10));
  imuBuffer.addMeasurement(makeImuMeasurement(20));
  imuBuffer.addMeasurement(makeImuMeasurement(30));
  imuBuffer.addMeasurement(makeImuMeasurement(40));

  const auto measurements = imuBuffer.findMeasurementsInRange(
      TimePoint(std::chrono::nanoseconds(15)), TimePoint(std::chrono::nanoseconds(30)), ImuBuffer::BoundaryPolicy::kWithLeftBracket);
  ASSERT_EQ(measurements.size(), 3U);
  EXPECT_EQ(measurements[0].stamp_, TimePoint(std::chrono::nanoseconds(10)));
  EXPECT_EQ(measurements[1].stamp_, TimePoint(std::chrono::nanoseconds(20)));
  EXPECT_EQ(measurements[2].stamp_, TimePoint(std::chrono::nanoseconds(30)));
}

TEST(ImuBufferTest, findMeasurementsInRangeCanIncludeRightBracket) {
  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(makeImuMeasurement(10));
  imuBuffer.addMeasurement(makeImuMeasurement(20));
  imuBuffer.addMeasurement(makeImuMeasurement(30));
  imuBuffer.addMeasurement(makeImuMeasurement(40));

  const auto measurements = imuBuffer.findMeasurementsInRange(
      TimePoint(std::chrono::nanoseconds(15)), TimePoint(std::chrono::nanoseconds(30)), ImuBuffer::BoundaryPolicy::kWithRightBracket);
  ASSERT_EQ(measurements.size(), 3U);
  EXPECT_EQ(measurements[0].stamp_, TimePoint(std::chrono::nanoseconds(20)));
  EXPECT_EQ(measurements[1].stamp_, TimePoint(std::chrono::nanoseconds(30)));
  EXPECT_EQ(measurements[2].stamp_, TimePoint(std::chrono::nanoseconds(40)));
}

TEST(ImuBufferTest, findMeasurementsInRangeCanIncludeBothBrackets) {
  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(makeImuMeasurement(10));
  imuBuffer.addMeasurement(makeImuMeasurement(20));
  imuBuffer.addMeasurement(makeImuMeasurement(30));
  imuBuffer.addMeasurement(makeImuMeasurement(40));

  const auto measurements = imuBuffer.findMeasurementsInRange(
      TimePoint(std::chrono::nanoseconds(15)), TimePoint(std::chrono::nanoseconds(30)), ImuBuffer::BoundaryPolicy::kWithBothBrackets);
  ASSERT_EQ(measurements.size(), 4U);
  EXPECT_EQ(measurements[0].stamp_, TimePoint(std::chrono::nanoseconds(10)));
  EXPECT_EQ(measurements[1].stamp_, TimePoint(std::chrono::nanoseconds(20)));
  EXPECT_EQ(measurements[2].stamp_, TimePoint(std::chrono::nanoseconds(30)));
  EXPECT_EQ(measurements[3].stamp_, TimePoint(std::chrono::nanoseconds(40)));
}

TEST(ImuBufferTest, AddMeasurementSupportsMoveSemantics) {
  ImuBuffer imuBuffer;
  ImuStamped imuMeasurement = makeImuMeasurement(10);
  imuBuffer.addMeasurement(std::move(imuMeasurement));

  ASSERT_EQ(imuBuffer.measurements().size(), 1U);
  EXPECT_EQ(imuBuffer.measurements().front().stamp_, TimePoint(std::chrono::nanoseconds(10)));
}

TEST(ImuBufferTest, SubscriptOperatorProvidesIndexedReadAccess) {
  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(makeImuMeasurement(10));
  imuBuffer.addMeasurement(makeImuMeasurement(20));

  EXPECT_EQ(imuBuffer[0].stamp_, TimePoint(std::chrono::nanoseconds(10)));
  EXPECT_EQ(imuBuffer[1].stamp_, TimePoint(std::chrono::nanoseconds(20)));

  const ImuBuffer& constImuBuffer = imuBuffer;
  EXPECT_EQ(constImuBuffer[1].stamp_, TimePoint(std::chrono::nanoseconds(20)));
}

TEST(ImuBufferTest, ClearRemovesAllMeasurements) {
  ImuBuffer imuBuffer;
  imuBuffer.addMeasurement(makeImuMeasurement(10));
  imuBuffer.addMeasurement(makeImuMeasurement(20));

  imuBuffer.clear();
  EXPECT_TRUE(imuBuffer.measurements().empty());
}

TEST(SensorDataBufferTest, WorksForCustomMeasurementType) {
  SensorDataBuffer<DummySensorMeasurement> buffer;
  EXPECT_TRUE(buffer.addMeasurement(DummySensorMeasurement{TimePoint(std::chrono::nanoseconds(20)), 2}));
  EXPECT_FALSE(buffer.addMeasurement(DummySensorMeasurement{TimePoint(std::chrono::nanoseconds(10)), 1}));

  ASSERT_EQ(buffer.measurements().size(), 1U);
  EXPECT_EQ(buffer.measurements()[0].value_, 2);
}

}  // namespace spatial_atlas::sensors
