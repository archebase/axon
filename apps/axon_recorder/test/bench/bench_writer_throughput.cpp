// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

// -----------------------------------------------------------------------------
// Manual benchmark: recorder mixed-topic writer throughput.
//
// Exercises WorkerThreadPool's per-topic queues plus the central mixed-topic
// writer batcher and McapWriterWrapper::write_batch(). The benchmark emits one
// JSON object with throughput, drop/queue pressure, batch timing, CPU, memory,
// and BufferPool reuse metrics.
//
// Run:
//   ./bench_recorder_writer_throughput [--scale N] [--output /tmp/file.mcap]
// -----------------------------------------------------------------------------

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#if defined(__unix__) || defined(__APPLE__)
#include <sys/resource.h>
#endif

#include <buffer_pool.hpp>

#include "core/worker_thread_pool.hpp"
#include "mcap_writer_wrapper.hpp"

namespace fs = std::filesystem;

using axon::mcap_wrapper::BatchItem;
using axon::mcap_wrapper::Compression;
using axon::mcap_wrapper::McapWriterOptions;
using axon::mcap_wrapper::McapWriterWrapper;
using axon::recorder::MessageItem;
using axon::recorder::WorkerThreadPool;

namespace {

struct TopicProfile {
  std::string topic;
  std::string type;
  std::string schema;
  size_t payload_bytes = 0;
  size_t messages = 0;
  uint16_t channel_id = 0;
};

struct Config {
  size_t scale = 1;
  fs::path output_path;
  size_t topic_queue_capacity = 2048;
  size_t writer_batch_max_messages = 256;
  size_t writer_batch_max_bytes = 8 * 1024 * 1024;
  int writer_batch_flush_interval_ms = 10;
  size_t writer_queue_capacity = 8192;
};

struct ResourceUsage {
  double user_cpu_seconds = 0.0;
  double system_cpu_seconds = 0.0;
  long max_rss_kib = 0;
};

struct QueueMonitor {
  std::atomic<bool> running{false};
  std::atomic<uint64_t> max_topic_queue_depth{0};
  std::atomic<uint64_t> max_total_topic_queue_depth{0};
};

uint64_t steady_clock_ns() {
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                 std::chrono::steady_clock::now().time_since_epoch()
  )
                                 .count());
}

double seconds_between(
  std::chrono::steady_clock::time_point start, std::chrono::steady_clock::time_point end
) {
  return std::chrono::duration<double>(end - start).count();
}

ResourceUsage get_resource_usage() {
  ResourceUsage usage;
#if defined(__unix__) || defined(__APPLE__)
  struct rusage ru{};
  if (getrusage(RUSAGE_SELF, &ru) == 0) {
    usage.user_cpu_seconds =
      static_cast<double>(ru.ru_utime.tv_sec) + static_cast<double>(ru.ru_utime.tv_usec) / 1e6;
    usage.system_cpu_seconds =
      static_cast<double>(ru.ru_stime.tv_sec) + static_cast<double>(ru.ru_stime.tv_usec) / 1e6;
    usage.max_rss_kib = ru.ru_maxrss;
  }
#endif
  return usage;
}

std::string json_escape(const std::string& input) {
  std::ostringstream out;
  for (char ch : input) {
    switch (ch) {
      case '\\':
        out << "\\\\";
        break;
      case '"':
        out << "\\\"";
        break;
      case '\n':
        out << "\\n";
        break;
      case '\r':
        out << "\\r";
        break;
      case '\t':
        out << "\\t";
        break;
      default:
        if (static_cast<unsigned char>(ch) < 0x20) {
          out << "\\u" << std::hex << std::setw(4) << std::setfill('0')
              << static_cast<int>(static_cast<unsigned char>(ch)) << std::dec;
        } else {
          out << ch;
        }
        break;
    }
  }
  return out.str();
}

bool parse_size(const char* text, size_t* out) {
  if (text == nullptr || *text == '\0' || out == nullptr) {
    return false;
  }
  char* end = nullptr;
  unsigned long long value = std::strtoull(text, &end, 10);
  if (end == text || *end != '\0' || value == 0 ||
      value > static_cast<unsigned long long>(std::numeric_limits<size_t>::max())) {
    return false;
  }
  *out = static_cast<size_t>(value);
  return true;
}

bool parse_size_allow_zero(const char* text, size_t* out) {
  if (text == nullptr || *text == '\0' || out == nullptr) {
    return false;
  }
  char* end = nullptr;
  unsigned long long value = std::strtoull(text, &end, 10);
  if (end == text || *end != '\0' ||
      value > static_cast<unsigned long long>(std::numeric_limits<size_t>::max())) {
    return false;
  }
  *out = static_cast<size_t>(value);
  return true;
}

Config parse_args(int argc, char** argv) {
  Config cfg;
  cfg.output_path = fs::temp_directory_path() /
                    ("axon_writer_bench_" + std::to_string(steady_clock_ns()) + ".mcap");

  auto parse_positive_size_arg = [](const std::string& name, const char* text, size_t* target) {
    if (!parse_size(text, target)) {
      throw std::runtime_error(name + " expects a positive integer");
    }
  };
  auto parse_nonnegative_size_arg = [](const std::string& name, const char* text, size_t* target) {
    if (!parse_size_allow_zero(text, target)) {
      throw std::runtime_error(name + " expects a non-negative integer");
    }
  };

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--scale" && i + 1 < argc) {
      parse_positive_size_arg("--scale", argv[++i], &cfg.scale);
    } else if (arg.rfind("--scale=", 0) == 0) {
      parse_positive_size_arg("--scale", arg.c_str() + std::strlen("--scale="), &cfg.scale);
    } else if (arg == "--output" && i + 1 < argc) {
      cfg.output_path = argv[++i];
    } else if (arg.rfind("--output=", 0) == 0) {
      cfg.output_path = arg.substr(std::strlen("--output="));
    } else if (arg == "--topic-queue-capacity" && i + 1 < argc) {
      parse_positive_size_arg("--topic-queue-capacity", argv[++i], &cfg.topic_queue_capacity);
    } else if (arg.rfind("--topic-queue-capacity=", 0) == 0) {
      parse_positive_size_arg(
        "--topic-queue-capacity",
        arg.c_str() + std::strlen("--topic-queue-capacity="),
        &cfg.topic_queue_capacity
      );
    } else if (arg == "--batch-max-messages" && i + 1 < argc) {
      parse_positive_size_arg("--batch-max-messages", argv[++i], &cfg.writer_batch_max_messages);
    } else if (arg.rfind("--batch-max-messages=", 0) == 0) {
      parse_positive_size_arg(
        "--batch-max-messages",
        arg.c_str() + std::strlen("--batch-max-messages="),
        &cfg.writer_batch_max_messages
      );
    } else if (arg == "--batch-max-bytes" && i + 1 < argc) {
      parse_nonnegative_size_arg("--batch-max-bytes", argv[++i], &cfg.writer_batch_max_bytes);
    } else if (arg.rfind("--batch-max-bytes=", 0) == 0) {
      parse_nonnegative_size_arg(
        "--batch-max-bytes",
        arg.c_str() + std::strlen("--batch-max-bytes="),
        &cfg.writer_batch_max_bytes
      );
    } else if (arg == "--flush-interval-ms" && i + 1 < argc) {
      size_t value = 0;
      parse_nonnegative_size_arg("--flush-interval-ms", argv[++i], &value);
      if (value > static_cast<size_t>(std::numeric_limits<int>::max())) {
        throw std::runtime_error("--flush-interval-ms is too large");
      }
      cfg.writer_batch_flush_interval_ms = static_cast<int>(value);
    } else if (arg.rfind("--flush-interval-ms=", 0) == 0) {
      size_t value = 0;
      parse_nonnegative_size_arg(
        "--flush-interval-ms", arg.c_str() + std::strlen("--flush-interval-ms="), &value
      );
      if (value > static_cast<size_t>(std::numeric_limits<int>::max())) {
        throw std::runtime_error("--flush-interval-ms is too large");
      }
      cfg.writer_batch_flush_interval_ms = static_cast<int>(value);
    } else if (arg == "--writer-queue-capacity" && i + 1 < argc) {
      parse_positive_size_arg("--writer-queue-capacity", argv[++i], &cfg.writer_queue_capacity);
    } else if (arg.rfind("--writer-queue-capacity=", 0) == 0) {
      parse_positive_size_arg(
        "--writer-queue-capacity",
        arg.c_str() + std::strlen("--writer-queue-capacity="),
        &cfg.writer_queue_capacity
      );
    } else if (arg == "--help" || arg == "-h") {
      std::cout << "Usage: " << argv[0]
                << " [--scale N] [--output PATH] [--topic-queue-capacity N]\n"
                << "       [--batch-max-messages N] [--batch-max-bytes N]\n"
                << "       [--flush-interval-ms N] [--writer-queue-capacity N]\n";
      std::exit(0);
    } else {
      throw std::runtime_error("unknown argument: " + arg);
    }
  }

  return cfg;
}

std::vector<TopicProfile> make_profiles(size_t scale) {
  return {
    {"/camera/front/image_raw",
     "sensor_msgs/msg/Image",
     "std_msgs/Header header\nuint32 height\nuint32 width\nstring encoding\nuint8[] data\n",
     64 * 1024,
     128 * scale,
     0},
    {"/points/front",
     "sensor_msgs/msg/PointCloud2",
     "std_msgs/Header header\nuint32 height\nuint32 width\nuint8[] data\n",
     128 * 1024,
     64 * scale,
     0},
    {"/imu/data",
     "sensor_msgs/msg/Imu",
     "std_msgs/Header header\nfloat64[9] orientation_covariance\n"
     "float64[9] angular_velocity_covariance\nfloat64[9] linear_acceleration_covariance\n",
     256,
     2000 * scale,
     0},
    {"/tf",
     "tf2_msgs/msg/TFMessage",
     "geometry_msgs/TransformStamped[] transforms\n",
     512,
     1000 * scale,
     0},
  };
}

std::vector<uint8_t> make_seed_payload(size_t bytes, uint8_t salt) {
  std::vector<uint8_t> payload(bytes);
  for (size_t i = 0; i < bytes; ++i) {
    payload[i] = static_cast<uint8_t>((i * 31 + salt * 17 + (i >> 7)) & 0xFF);
  }
  return payload;
}

MessageItem make_message(
  const TopicProfile& profile, const std::vector<uint8_t>& seed, size_t seq
) {
  const uint64_t now_ns = steady_clock_ns();
  MessageItem item;
  item.timestamp_ns = static_cast<int64_t>(now_ns);
  item.publish_time_ns = now_ns - 1000;
  item.receive_time_ns = now_ns;
  item.message_type = profile.type;
  item.raw_data = axon::memory::BufferPool::instance().acquire(profile.payload_bytes);
  item.raw_data.assign(seed.data(), seed.size());
  if (item.raw_data.size() > 0) {
    item.raw_data.data()[item.raw_data.size() - 1] =
      static_cast<uint8_t>((item.raw_data.data()[item.raw_data.size() - 1] + seq) & 0xFF);
  }
  return item;
}

double ratio(uint64_t numerator, uint64_t denominator) {
  if (denominator == 0) {
    return 0.0;
  }
  return static_cast<double>(numerator) / static_cast<double>(denominator);
}

double per_second(double value, double seconds) {
  if (seconds <= 0.0) {
    return 0.0;
  }
  return value / seconds;
}

void update_atomic_max(std::atomic<uint64_t>& target, uint64_t value) {
  uint64_t current = target.load(std::memory_order_relaxed);
  while (current < value && !target.compare_exchange_weak(
                              current, value, std::memory_order_relaxed, std::memory_order_relaxed
                            )) {
  }
}

void monitor_queue_depths(const WorkerThreadPool& pool, QueueMonitor& monitor) {
  while (monitor.running.load(std::memory_order_acquire)) {
    uint64_t max_topic_depth = 0;
    uint64_t total_topic_depth = 0;
    const auto depths = pool.get_queue_depths();
    for (const auto& [topic, depth] : depths) {
      (void)topic;
      max_topic_depth = std::max<uint64_t>(max_topic_depth, depth.depth);
      total_topic_depth += depth.depth;
    }
    update_atomic_max(monitor.max_topic_queue_depth, max_topic_depth);
    update_atomic_max(monitor.max_total_topic_queue_depth, total_topic_depth);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

void print_usage_json(
  const Config& cfg, const std::vector<TopicProfile>& profiles,
  const WorkerThreadPool::Config& pool_cfg, const WorkerThreadPool::AggregateStats& aggregate,
  const WorkerThreadPool::WriterBatchStatsSnapshot& writer_stats,
  const std::unordered_map<std::string, WorkerThreadPool::QueueDepthInfo>& queue_depths,
  const axon::memory::BufferPoolStats& buffer_pool_stats, const ResourceUsage& usage,
  const QueueMonitor& monitor, uint64_t offered_messages, uint64_t queued_messages,
  uint64_t push_rejected_messages, uint64_t offered_bytes, double producer_seconds,
  double total_seconds, uintmax_t output_bytes
) {
  uint64_t total_topic_queue_capacity = 0;
  for (const auto& [topic, depth] : queue_depths) {
    (void)topic;
    total_topic_queue_capacity += depth.capacity;
  }

  const double total_mib = static_cast<double>(aggregate.total_bytes_written) / (1024.0 * 1024.0);
  const double offered_mib = static_cast<double>(offered_bytes) / (1024.0 * 1024.0);
  const double avg_write_duration_ms =
    writer_stats.batches_written == 0 ? 0.0
                                      : static_cast<double>(writer_stats.total_write_duration_ns) /
                                          static_cast<double>(writer_stats.batches_written) / 1e6;

  std::cout << std::fixed << std::setprecision(6);
  std::cout << "{\n";
  std::cout << "  \"benchmark\": \"recorder_writer_throughput\",\n";
  std::cout << "  \"output_path\": \"" << json_escape(cfg.output_path.string()) << "\",\n";
  std::cout << "  \"output_bytes\": " << output_bytes << ",\n";
  std::cout << "  \"profile\": {\n";
  std::cout << "    \"scale\": " << cfg.scale << ",\n";
  std::cout << "    \"topics\": [\n";
  for (size_t i = 0; i < profiles.size(); ++i) {
    const auto& p = profiles[i];
    std::cout << "      {\"topic\": \"" << json_escape(p.topic) << "\", \"type\": \""
              << json_escape(p.type) << "\", \"payload_bytes\": " << p.payload_bytes
              << ", \"messages\": " << p.messages << "}";
    std::cout << (i + 1 == profiles.size() ? "\n" : ",\n");
  }
  std::cout << "    ]\n";
  std::cout << "  },\n";
  std::cout << "  \"writer_config\": {\n";
  std::cout << "    \"topic_queue_capacity\": " << pool_cfg.queue_capacity_per_topic << ",\n";
  std::cout << "    \"writer_batch_max_messages\": " << pool_cfg.writer_batch_max_messages << ",\n";
  std::cout << "    \"writer_batch_max_bytes\": " << pool_cfg.writer_batch_max_bytes << ",\n";
  std::cout << "    \"writer_batch_flush_interval_ms\": " << pool_cfg.writer_batch_flush_interval_ms
            << ",\n";
  std::cout << "    \"writer_queue_capacity\": " << pool_cfg.writer_queue_capacity << "\n";
  std::cout << "  },\n";
  std::cout << "  \"results\": {\n";
  std::cout << "    \"offered_messages\": " << offered_messages << ",\n";
  std::cout << "    \"offered_bytes\": " << offered_bytes << ",\n";
  std::cout << "    \"accepted_messages\": " << queued_messages << ",\n";
  std::cout << "    \"push_rejected_messages\": " << push_rejected_messages << ",\n";
  std::cout << "    \"worker_received_messages\": " << aggregate.total_received << ",\n";
  std::cout << "    \"written_messages\": " << aggregate.total_written << ",\n";
  std::cout << "    \"dropped_messages\": " << aggregate.total_dropped << ",\n";
  std::cout << "    \"written_bytes\": " << aggregate.total_bytes_written << ",\n";
  std::cout << "    \"producer_seconds\": " << producer_seconds << ",\n";
  std::cout << "    \"total_seconds\": " << total_seconds << ",\n";
  std::cout << "    \"producer_mib_per_sec\": " << per_second(offered_mib, producer_seconds)
            << ",\n";
  std::cout << "    \"written_mib_per_sec\": " << per_second(total_mib, total_seconds) << ",\n";
  std::cout << "    \"written_messages_per_sec\": "
            << per_second(static_cast<double>(aggregate.total_written), total_seconds) << ",\n";
  std::cout << "    \"drop_rate_per_sec\": "
            << per_second(static_cast<double>(aggregate.total_dropped), total_seconds) << ",\n";
  std::cout << "    \"drop_ratio\": " << ratio(aggregate.total_dropped, aggregate.total_received)
            << "\n";
  std::cout << "  },\n";
  std::cout << "  \"queue_pressure\": {\n";
  std::cout << "    \"max_topic_queue_depth\": "
            << monitor.max_topic_queue_depth.load(std::memory_order_relaxed) << ",\n";
  std::cout << "    \"max_total_topic_queue_depth\": "
            << monitor.max_total_topic_queue_depth.load(std::memory_order_relaxed) << ",\n";
  std::cout << "    \"total_topic_queue_capacity\": " << total_topic_queue_capacity << ",\n";
  std::cout << "    \"max_topic_queue_pressure\": "
            << ratio(
                 monitor.max_total_topic_queue_depth.load(std::memory_order_relaxed),
                 total_topic_queue_capacity
               )
            << ",\n";
  std::cout << "    \"writer_queue_max_depth\": " << writer_stats.max_queue_depth << ",\n";
  std::cout << "    \"writer_queue_capacity\": " << writer_stats.queue_capacity << ",\n";
  std::cout << "    \"writer_queue_pressure\": "
            << ratio(writer_stats.max_queue_depth, writer_stats.queue_capacity) << ",\n";
  std::cout << "    \"writer_queue_overflows\": " << writer_stats.queue_overflows << "\n";
  std::cout << "  },\n";
  std::cout << "  \"writer_batch\": {\n";
  std::cout << "    \"enabled\": " << (writer_stats.enabled ? "true" : "false") << ",\n";
  std::cout << "    \"batches_written\": " << writer_stats.batches_written << ",\n";
  std::cout << "    \"messages_written\": " << writer_stats.messages_written << ",\n";
  std::cout << "    \"bytes_written\": " << writer_stats.bytes_written << ",\n";
  std::cout << "    \"partial_failures\": " << writer_stats.partial_failures << ",\n";
  std::cout << "    \"flush_by_messages\": " << writer_stats.flush_by_messages << ",\n";
  std::cout << "    \"flush_by_bytes\": " << writer_stats.flush_by_bytes << ",\n";
  std::cout << "    \"flush_by_time\": " << writer_stats.flush_by_time << ",\n";
  std::cout << "    \"flush_by_stop\": " << writer_stats.flush_by_stop << ",\n";
  std::cout << "    \"avg_write_duration_ms\": " << avg_write_duration_ms << ",\n";
  std::cout << "    \"max_write_duration_ms\": "
            << (static_cast<double>(writer_stats.max_write_duration_ns) / 1e6) << ",\n";
  std::cout << "    \"max_batch_messages\": " << writer_stats.max_batch_messages << ",\n";
  std::cout << "    \"max_batch_bytes\": " << writer_stats.max_batch_bytes << "\n";
  std::cout << "  },\n";
  std::cout << "  \"buffer_pool\": {\n";
  std::cout << "    \"acquires\": " << buffer_pool_stats.acquires << ",\n";
  std::cout << "    \"hits\": " << buffer_pool_stats.hits << ",\n";
  std::cout << "    \"misses\": " << buffer_pool_stats.misses << ",\n";
  std::cout << "    \"oversized\": " << buffer_pool_stats.oversized << ",\n";
  std::cout << "    \"releases\": " << buffer_pool_stats.releases << ",\n";
  std::cout << "    \"resident_bytes\": " << buffer_pool_stats.resident_bytes << ",\n";
  std::cout << "    \"hit_rate\": " << buffer_pool_stats.hit_rate() << "\n";
  std::cout << "  },\n";
  std::cout << "  \"resource_usage\": {\n";
  std::cout << "    \"user_cpu_seconds\": " << usage.user_cpu_seconds << ",\n";
  std::cout << "    \"system_cpu_seconds\": " << usage.system_cpu_seconds << ",\n";
  std::cout << "    \"max_rss_kib\": " << usage.max_rss_kib << "\n";
  std::cout << "  }\n";
  std::cout << "}\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    Config cfg = parse_args(argc, argv);
    std::vector<TopicProfile> profiles = make_profiles(cfg.scale);
    if (!cfg.output_path.parent_path().empty()) {
      fs::create_directories(cfg.output_path.parent_path());
    }
    fs::remove(cfg.output_path);

    McapWriterOptions writer_options;
    writer_options.compression = Compression::None;
    writer_options.chunk_size = 8 * 1024 * 1024;
    writer_options.enable_statistics = true;

    McapWriterWrapper writer;
    if (!writer.open(cfg.output_path.string(), writer_options)) {
      std::cerr << "failed to open MCAP output\n";
      return 2;
    }

    std::unordered_map<std::string, uint16_t> channels;
    for (auto& profile : profiles) {
      uint16_t schema_id = writer.register_schema(profile.type, "ros2msg", profile.schema);
      if (schema_id == 0) {
        std::cerr << "failed to register schema for " << profile.type << "\n";
        return 2;
      }
      profile.channel_id = writer.register_channel(profile.topic, "cdr", schema_id);
      if (profile.channel_id == 0) {
        std::cerr << "failed to register channel for " << profile.topic << "\n";
        return 2;
      }
      channels.emplace(profile.topic, profile.channel_id);
    }

    WorkerThreadPool::Config pool_cfg;
    pool_cfg.queue_capacity_per_topic = cfg.topic_queue_capacity;
    pool_cfg.worker_idle_sleep_us = 10;
    pool_cfg.use_writer_batching = true;
    pool_cfg.writer_batch_max_messages = cfg.writer_batch_max_messages;
    pool_cfg.writer_batch_max_bytes = cfg.writer_batch_max_bytes;
    pool_cfg.writer_batch_flush_interval_ms = cfg.writer_batch_flush_interval_ms;
    pool_cfg.writer_queue_capacity = cfg.writer_queue_capacity;

    WorkerThreadPool pool(pool_cfg);
    std::atomic<uint64_t> write_failures{0};
    pool.set_latency_batch_handler(
      [&](const std::vector<WorkerThreadPool::BatchMessageView>& messages) -> size_t {
        std::vector<BatchItem> items;
        items.reserve(messages.size());
        for (const auto& message : messages) {
          if (message.topic == nullptr) {
            break;
          }
          const auto channel_it = channels.find(*message.topic);
          if (channel_it == channels.end()) {
            break;
          }
          BatchItem item;
          item.channel_id = channel_it->second;
          item.sequence = message.sequence;
          item.log_time_ns = static_cast<uint64_t>(message.timestamp_ns);
          item.publish_time_ns = message.publish_time_ns;
          item.data = message.data;
          item.data_size = message.data_size;
          items.push_back(item);
        }

        size_t written = 0;
        const bool ok = writer.write_batch(items.data(), items.size(), &written);
        if (!ok || written != messages.size()) {
          write_failures.fetch_add(1, std::memory_order_relaxed);
        }
        return written;
      }
    );

    auto should_not_run = [](
                            const std::string&,
                            const std::string&,
                            int64_t,
                            const uint8_t*,
                            size_t,
                            uint32_t,
                            uint64_t,
                            uint64_t,
                            uint64_t,
                            uint64_t
                          ) {
      return false;
    };
    for (const auto& profile : profiles) {
      if (!pool.create_topic_worker(profile.topic, should_not_run)) {
        std::cerr << "failed to create topic worker for " << profile.topic << "\n";
        return 2;
      }
    }

    std::vector<std::vector<uint8_t>> seeds;
    seeds.reserve(profiles.size());
    for (size_t i = 0; i < profiles.size(); ++i) {
      seeds.push_back(make_seed_payload(profiles[i].payload_bytes, static_cast<uint8_t>(i + 1)));
    }

    axon::memory::BufferPool::instance().reset_stats();
    pool.start();
    QueueMonitor queue_monitor;
    queue_monitor.running.store(true, std::memory_order_release);
    std::thread monitor_thread(monitor_queue_depths, std::cref(pool), std::ref(queue_monitor));

    uint64_t offered_messages = 0;
    uint64_t queued_messages = 0;
    uint64_t push_rejected_messages = 0;
    uint64_t offered_bytes = 0;
    auto producer_start = std::chrono::steady_clock::now();
    size_t remaining = 0;
    for (const auto& profile : profiles) {
      remaining += profile.messages;
    }

    size_t round = 0;
    while (remaining > 0) {
      for (size_t i = 0; i < profiles.size(); ++i) {
        auto& profile = profiles[i];
        if (round >= profile.messages) {
          continue;
        }
        MessageItem item = make_message(profile, seeds[i], round);
        offered_messages += 1;
        offered_bytes += item.raw_data.size();
        if (pool.try_push(profile.topic, std::move(item))) {
          queued_messages += 1;
        } else {
          push_rejected_messages += 1;
        }
        --remaining;
      }
      ++round;
    }
    auto producer_end = std::chrono::steady_clock::now();

    pool.stop();
    queue_monitor.running.store(false, std::memory_order_release);
    if (monitor_thread.joinable()) {
      monitor_thread.join();
    }
    writer.close();
    auto total_end = std::chrono::steady_clock::now();

    std::error_code ec;
    uintmax_t output_bytes = fs::file_size(cfg.output_path, ec);
    if (ec) {
      output_bytes = 0;
    }

    const auto aggregate = pool.get_aggregate_stats();
    const auto writer_stats = pool.get_writer_batch_stats();
    const auto queue_depths = pool.get_queue_depths();
    const auto buffer_pool_stats = axon::memory::BufferPool::instance().stats();
    const auto usage = get_resource_usage();

    print_usage_json(
      cfg,
      profiles,
      pool_cfg,
      aggregate,
      writer_stats,
      queue_depths,
      buffer_pool_stats,
      usage,
      queue_monitor,
      offered_messages,
      queued_messages,
      push_rejected_messages,
      offered_bytes,
      seconds_between(producer_start, producer_end),
      seconds_between(producer_start, total_end),
      output_bytes
    );

    if (write_failures.load(std::memory_order_relaxed) > 0 || writer_stats.partial_failures > 0) {
      return 3;
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "bench_recorder_writer_throughput: " << e.what() << "\n";
    return 2;
  }
}
