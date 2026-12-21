#include <gtest/gtest.h>

#include <chrono>
#include <string>
#include <thread>

#include "logging/EventSink.hpp"
#include "logging/ScopedEventTimer.hpp"
#include "logging/testing/RecordingEventSinkBackend.hpp"

// NOLINTBEGIN(cppcoreguidelines-avoid-magic-numbers)

TEST(EventSinkTest, AppendAndFlushPublishesAggregateMeasurement) {
  auto& backend = spatial_atlas::logging::testing::configureEventSinkWithRecordingBackend();

  spatial_atlas::logging::EventSink::instance().append(
      "process_point_cloud",
      spatial_atlas::logging::LatencyMeasurement{
          "icp", std::chrono::duration_cast<spatial_atlas::logging::MonotonicTimeDuration>(std::chrono::duration<double>(0.010))});
  spatial_atlas::logging::EventSink::instance().append(
      "process_point_cloud",
      spatial_atlas::logging::LatencyMeasurement{
          "mapping", std::chrono::duration_cast<spatial_atlas::logging::MonotonicTimeDuration>(std::chrono::duration<double>(0.025))});
  spatial_atlas::logging::EventSink::instance().flush("process_point_cloud");

  ASSERT_EQ(backend.aggregateIdentifiers_.size(), 1u);
  EXPECT_EQ(backend.aggregateIdentifiers_.front(), "process_point_cloud");
  ASSERT_EQ(backend.aggregatedMeasurements_.size(), 1u);
  ASSERT_EQ(backend.aggregatedMeasurements_.front().size(), 2u);
  EXPECT_EQ(backend.aggregatedMeasurements_.front()[0].identifier_, "icp");
  EXPECT_EQ(backend.aggregatedMeasurements_.front()[1].identifier_, "mapping");
  EXPECT_NEAR(std::chrono::duration<double>(backend.aggregatedMeasurements_.front()[0].value_).count(), 0.010, 1e-12);
  EXPECT_NEAR(std::chrono::duration<double>(backend.aggregatedMeasurements_.front()[1].value_).count(), 0.025, 1e-12);
}

TEST(EventSinkTest, LogForwardsSeverityAndMessageToBackend) {
  auto& backend = spatial_atlas::logging::testing::configureEventSinkWithRecordingBackend();

  const std::string kMessage{"Point cloud message dropped"};
  const std::string kExpectedMessage{"<" + std::string(SPATIAL_ATLAS_LOG_WATERMARK) + "> " + kMessage};
  spatial_atlas::logging::log(spatial_atlas::logging::EventSeverity::kWarning, kMessage);

  ASSERT_EQ(backend.consoleEvents_.size(), 1u);
  EXPECT_EQ(backend.consoleEvents_.front().severity_, spatial_atlas::logging::EventSeverity::kWarning);
  EXPECT_EQ(backend.consoleEvents_.front().message_, kExpectedMessage);
}

TEST(EventSinkTest, ScopedEventTimerProducesLatencyMeasurement) {
  auto& backend = spatial_atlas::logging::testing::configureEventSinkWithRecordingBackend();

  {
    spatial_atlas::logging::ScopedEventTimer timer(spatial_atlas::logging::EventSink::instance(), "active_estimation", "localization");
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  spatial_atlas::logging::EventSink::instance().flush("active_estimation");

  ASSERT_EQ(backend.aggregateIdentifiers_.size(), 1u);
  EXPECT_EQ(backend.aggregateIdentifiers_.front(), "active_estimation");
  ASSERT_EQ(backend.aggregatedMeasurements_.size(), 1u);
  ASSERT_EQ(backend.aggregatedMeasurements_.front().size(), 1u);
  EXPECT_EQ(backend.aggregatedMeasurements_.front().front().identifier_, "localization");
  EXPECT_GT(std::chrono::duration<double>(backend.aggregatedMeasurements_.front().front().value_).count(), 0.0);
}

// NOLINTEND(cppcoreguidelines-avoid-magic-numbers)
