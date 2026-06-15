// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#ifndef AXON_RECORDER_WRITER_OBSERVABILITY_HPP
#define AXON_RECORDER_WRITER_OBSERVABILITY_HPP

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

#include "worker_thread_pool.hpp"

namespace axon {
namespace recorder {

struct WriterObservabilityTopic {
  std::string topic;
  uint64_t received = 0;
  uint64_t written = 0;
  uint64_t dropped = 0;
  size_t queue_depth = 0;
  size_t queue_capacity = 0;
};

struct WriterObservabilityInput {
  std::string recorder_state;
  double duration_sec = 0.0;
  uint64_t messages_received = 0;
  uint64_t messages_written = 0;
  uint64_t messages_dropped = 0;
  std::vector<WriterObservabilityTopic> topics;
  WorkerThreadPool::WriterBatchStatsSnapshot writer_batch;
};

namespace writer_observability_detail {

inline int severity_rank(const std::string& state) {
  if (state == "critical") {
    return 2;
  }
  if (state == "warning") {
    return 1;
  }
  return 0;
}

inline std::string worst_state(const std::string& current, const std::string& candidate) {
  return severity_rank(candidate) > severity_rank(current) ? candidate : current;
}

inline bool monitoring_active(const std::string& recorder_state) {
  return recorder_state == "recording";
}

inline double percent(size_t value, size_t capacity) {
  return capacity > 0 ? static_cast<double>(value) / static_cast<double>(capacity) * 100.0 : 0.0;
}

}  // namespace writer_observability_detail

inline nlohmann::json build_writer_observability_json(const WriterObservabilityInput& input) {
  constexpr double kQueueWarningPercent = 80.0;
  constexpr double kQueueCriticalPercent = 95.0;
  constexpr double kDropRatioCritical = 0.01;
  constexpr double kDropRateCriticalPerSec = 1.0;
  constexpr double kWriteDurationWarningMs = 1000.0;
  constexpr double kWriteDurationCriticalMs = 5000.0;

  const bool active = writer_observability_detail::monitoring_active(input.recorder_state);
  std::string overall_state = "normal";

  nlohmann::json queue_topics = nlohmann::json::array();
  double max_topic_queue_percent = 0.0;
  std::string queue_state = "normal";
  for (const auto& topic : input.topics) {
    const double utilization =
      writer_observability_detail::percent(topic.queue_depth, topic.queue_capacity);
    max_topic_queue_percent = std::max(max_topic_queue_percent, utilization);

    std::string topic_state = "normal";
    if (active && utilization >= kQueueCriticalPercent) {
      topic_state = "critical";
    } else if (active && utilization >= kQueueWarningPercent) {
      topic_state = "warning";
    }
    queue_state = writer_observability_detail::worst_state(queue_state, topic_state);

    if (topic_state != "normal") {
      queue_topics.push_back({
        {"topic", topic.topic},
        {"state", topic_state},
        {"queue_depth", topic.queue_depth},
        {"queue_capacity", topic.queue_capacity},
        {"utilization_percent", utilization},
        {"received", topic.received},
        {"written", topic.written},
        {"dropped", topic.dropped},
      });
    }
  }
  overall_state = writer_observability_detail::worst_state(overall_state, queue_state);

  const double drop_rate_per_sec =
    input.duration_sec > 0.0 ? static_cast<double>(input.messages_dropped) / input.duration_sec
                             : 0.0;
  const double drop_ratio =
    input.messages_received > 0
      ? static_cast<double>(input.messages_dropped) / static_cast<double>(input.messages_received)
      : 0.0;
  std::string drop_state = "normal";
  if (active && input.messages_dropped > 0) {
    drop_state = "warning";
    if (drop_ratio >= kDropRatioCritical || drop_rate_per_sec >= kDropRateCriticalPerSec) {
      drop_state = "critical";
    }
  }
  overall_state = writer_observability_detail::worst_state(overall_state, drop_state);

  const auto& writer = input.writer_batch;
  const double writer_queue_percent =
    writer_observability_detail::percent(writer.queue_depth, writer.queue_capacity);
  std::string writer_queue_state = "normal";
  if (active && writer.enabled) {
    if (writer.queue_overflows > 0 || writer_queue_percent >= kQueueCriticalPercent) {
      writer_queue_state = "critical";
    } else if (writer_queue_percent >= kQueueWarningPercent) {
      writer_queue_state = "warning";
    }
  }
  overall_state = writer_observability_detail::worst_state(overall_state, writer_queue_state);

  const double max_write_duration_ms =
    static_cast<double>(writer.max_write_duration_ns) / 1'000'000.0;
  std::string write_duration_state = "normal";
  if (active && writer.enabled) {
    if (writer.partial_failures > 0 || max_write_duration_ms >= kWriteDurationCriticalMs) {
      write_duration_state = "critical";
    } else if (max_write_duration_ms >= kWriteDurationWarningMs) {
      write_duration_state = "warning";
    }
  }
  overall_state = writer_observability_detail::worst_state(overall_state, write_duration_state);

  nlohmann::json j;
  j["state"] = active ? overall_state : "normal";
  j["monitoring_active"] = active;
  j["suppressed_reason"] =
    active ? nlohmann::json(nullptr) : nlohmann::json("recorder is not recording");
  j["queue_pressure"] = {
    {"state", active ? queue_state : "normal"},
    {"max_utilization_percent", max_topic_queue_percent},
    {"warning_threshold_percent", kQueueWarningPercent},
    {"critical_threshold_percent", kQueueCriticalPercent},
    {"topics", queue_topics},
  };
  j["drops"] = {
    {"state", active ? drop_state : "normal"},
    {"total", input.messages_dropped},
    {"drop_rate_per_sec", drop_rate_per_sec},
    {"drop_ratio", drop_ratio},
    {"critical_drop_ratio", kDropRatioCritical},
    {"critical_drop_rate_per_sec", kDropRateCriticalPerSec},
  };
  j["writer_queue"] = {
    {"state", active ? writer_queue_state : "normal"},
    {"enabled", writer.enabled},
    {"queue_depth", writer.queue_depth},
    {"queue_capacity", writer.queue_capacity},
    {"utilization_percent", writer_queue_percent},
    {"max_queue_depth", writer.max_queue_depth},
    {"queue_overflows", writer.queue_overflows},
  };
  j["writer_stall"] = {
    {"state", active ? write_duration_state : "normal"},
    {"suspected", active && write_duration_state != "normal"},
    {"partial_failures", writer.partial_failures},
    {"max_write_duration_ms", max_write_duration_ms},
    {"warning_write_duration_ms", kWriteDurationWarningMs},
    {"critical_write_duration_ms", kWriteDurationCriticalMs},
    {"messages_received", input.messages_received},
    {"messages_written", input.messages_written},
  };
  return j;
}

}  // namespace recorder
}  // namespace axon

#endif  // AXON_RECORDER_WRITER_OBSERVABILITY_HPP
