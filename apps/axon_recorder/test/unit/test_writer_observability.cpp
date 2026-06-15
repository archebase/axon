// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#include <gtest/gtest.h>

#include "../../src/core/writer_observability.hpp"

using namespace axon::recorder;

namespace {

WriterObservabilityInput base_input() {
  WriterObservabilityInput input;
  input.recorder_state = "recording";
  input.duration_sec = 10.0;
  input.messages_received = 1000;
  input.messages_written = 1000;
  input.messages_dropped = 0;
  input.topics.push_back({"camera", 1000, 1000, 0, 10, 100});
  input.writer_batch.enabled = true;
  input.writer_batch.queue_capacity = 100;
  return input;
}

}  // namespace

TEST(WriterObservabilityTest, NormalRecordingReportsNormalState) {
  const auto health = build_writer_observability_json(base_input());

  EXPECT_EQ(health["state"], "normal");
  EXPECT_TRUE(health["monitoring_active"]);
  EXPECT_TRUE(health["suppressed_reason"].is_null());
  EXPECT_EQ(health["queue_pressure"]["state"], "normal");
  EXPECT_EQ(health["drops"]["state"], "normal");
  EXPECT_EQ(health["writer_queue"]["state"], "normal");
  EXPECT_EQ(health["writer_stall"]["state"], "normal");
}

TEST(WriterObservabilityTest, IdleStateSuppressesAlertsButKeepsRawValues) {
  auto input = base_input();
  input.recorder_state = "idle";
  input.messages_dropped = 100;
  input.topics[0].dropped = 100;
  input.topics[0].queue_depth = 95;
  input.writer_batch.queue_overflows = 3;
  input.writer_batch.max_write_duration_ns = 6'000'000'000ULL;

  const auto health = build_writer_observability_json(input);

  EXPECT_EQ(health["state"], "normal");
  EXPECT_FALSE(health["monitoring_active"]);
  EXPECT_EQ(health["queue_pressure"]["state"], "normal");
  EXPECT_EQ(health["drops"]["state"], "normal");
  EXPECT_EQ(health["writer_queue"]["state"], "normal");
  EXPECT_EQ(health["writer_stall"]["state"], "normal");
  EXPECT_EQ(health["drops"]["total"], 100);
  EXPECT_EQ(health["writer_queue"]["queue_overflows"], 3);
}

TEST(WriterObservabilityTest, QueuePressureReportsCriticalTopics) {
  auto input = base_input();
  input.topics = {
    {"camera", 1000, 900, 0, 95, 100},
    {"imu", 1000, 1000, 0, 20, 100},
  };

  const auto health = build_writer_observability_json(input);

  EXPECT_EQ(health["state"], "critical");
  EXPECT_EQ(health["queue_pressure"]["state"], "critical");
  EXPECT_DOUBLE_EQ(health["queue_pressure"]["warning_threshold_percent"], 80.0);
  EXPECT_DOUBLE_EQ(health["queue_pressure"]["critical_threshold_percent"], 95.0);
  ASSERT_EQ(health["queue_pressure"]["topics"].size(), 1U);
  EXPECT_EQ(health["queue_pressure"]["topics"][0]["topic"], "camera");
  EXPECT_EQ(health["queue_pressure"]["topics"][0]["state"], "critical");
}

TEST(WriterObservabilityTest, DropsReportCriticalWhenRateOrRatioIsHigh) {
  auto input = base_input();
  input.messages_dropped = 25;
  input.topics[0].dropped = 25;
  input.duration_sec = 10.0;

  const auto health = build_writer_observability_json(input);

  EXPECT_EQ(health["state"], "critical");
  EXPECT_EQ(health["drops"]["state"], "critical");
  EXPECT_DOUBLE_EQ(health["drops"]["drop_rate_per_sec"], 2.5);
  EXPECT_DOUBLE_EQ(health["drops"]["drop_ratio"], 0.025);
}

TEST(WriterObservabilityTest, WriterQueueOverflowReportsCritical) {
  auto input = base_input();
  input.writer_batch.queue_depth = 91;
  input.writer_batch.queue_capacity = 100;
  input.writer_batch.queue_overflows = 1;

  const auto health = build_writer_observability_json(input);

  EXPECT_EQ(health["state"], "critical");
  EXPECT_EQ(health["writer_queue"]["state"], "critical");
  EXPECT_EQ(health["writer_queue"]["queue_overflows"], 1);
}

TEST(WriterObservabilityTest, LongWriteDurationAndPartialFailuresReportStall) {
  auto input = base_input();
  input.writer_batch.max_write_duration_ns = 6'500'000'000ULL;
  input.writer_batch.partial_failures = 1;

  const auto health = build_writer_observability_json(input);

  EXPECT_EQ(health["state"], "critical");
  EXPECT_EQ(health["writer_stall"]["state"], "critical");
  EXPECT_TRUE(health["writer_stall"]["suspected"]);
  EXPECT_DOUBLE_EQ(health["writer_stall"]["max_write_duration_ms"], 6500.0);
  EXPECT_EQ(health["writer_stall"]["partial_failures"], 1);
}
