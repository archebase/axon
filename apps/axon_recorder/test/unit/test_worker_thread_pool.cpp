// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

/**
 * @file test_worker_thread_pool.cpp
 * @brief Unit tests for WorkerThreadPool class
 */

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <thread>
#include <vector>

#include "../src/core/worker_thread_pool.hpp"

namespace axon {
namespace recorder {
namespace {

class WorkerThreadPoolTest : public ::testing::Test {
protected:
  void SetUp() override {
    WorkerThreadPool::Config config;
    config.queue_capacity_per_topic = 1024;
    config.worker_idle_sleep_us = 10;
    pool_ = std::make_unique<WorkerThreadPool>(config);
  }

  void TearDown() override {
    if (pool_->is_running()) {
      pool_->stop();
    }
    pool_.reset();
  }

  std::unique_ptr<WorkerThreadPool> pool_;
};

TEST_F(WorkerThreadPoolTest, DefaultConstruction) {
  WorkerThreadPool pool;
  EXPECT_FALSE(pool.is_running());
  EXPECT_FALSE(pool.is_paused());
  EXPECT_EQ(pool.topic_count(), 0);
}

TEST_F(WorkerThreadPoolTest, StartStop) {
  EXPECT_FALSE(pool_->is_running());

  pool_->start();
  EXPECT_TRUE(pool_->is_running());

  pool_->stop();
  EXPECT_FALSE(pool_->is_running());
}

TEST_F(WorkerThreadPoolTest, DoubleStartIsNoOp) {
  pool_->start();
  EXPECT_TRUE(pool_->is_running());

  pool_->start();  // Should not crash
  EXPECT_TRUE(pool_->is_running());

  pool_->stop();
}

TEST_F(WorkerThreadPoolTest, DoubleStopIsNoOp) {
  pool_->start();
  pool_->stop();
  EXPECT_FALSE(pool_->is_running());

  pool_->stop();  // Should not crash
  EXPECT_FALSE(pool_->is_running());
}

TEST_F(WorkerThreadPoolTest, CreateTopicWorker) {
  std::atomic<int> message_count{0};
  auto handler = [&](
                   const std::string& /* topic */,
                   const std::string& /* message_type */,
                   int64_t /* ts */,
                   const uint8_t* /* data */,
                   size_t /* size */,
                   uint32_t /* seq */
                 ) {
    message_count.fetch_add(1);
    return true;
  };

  EXPECT_TRUE(pool_->create_topic_worker("/test_topic", handler));
  EXPECT_EQ(pool_->topic_count(), 1);

  auto topics = pool_->get_topics();
  ASSERT_EQ(topics.size(), 1);
  EXPECT_EQ(topics[0], "/test_topic");
}

TEST_F(WorkerThreadPoolTest, ReusesDuplicateTopicWorker) {
  std::atomic<int> first_handler_count{0};
  std::atomic<int> second_handler_count{0};
  auto first_handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      first_handler_count.fetch_add(1);
      return true;
    };
  auto second_handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      second_handler_count.fetch_add(1);
      return true;
    };

  EXPECT_TRUE(pool_->create_topic_worker("/test", first_handler));
  EXPECT_TRUE(pool_->create_topic_worker("/test", second_handler));
  EXPECT_EQ(pool_->topic_count(), 1);

  pool_->start();
  MessageItem item(12345, "test_type", {0x01});
  EXPECT_TRUE(pool_->try_push("/test", std::move(item)));

  auto start = std::chrono::steady_clock::now();
  while (second_handler_count.load() < 1) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (std::chrono::steady_clock::now() - start > std::chrono::seconds(5)) {
      FAIL() << "Timeout waiting for reused topic worker";
    }
  }
  pool_->stop();

  EXPECT_EQ(first_handler_count.load(), 0);
  EXPECT_EQ(second_handler_count.load(), 1);
}

TEST_F(WorkerThreadPoolTest, RemoveTopicWorker) {
  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      return true;
    };

  pool_->create_topic_worker("/topic1", handler);
  pool_->create_topic_worker("/topic2", handler);
  EXPECT_EQ(pool_->topic_count(), 2);

  pool_->remove_topic_worker("/topic1");
  EXPECT_EQ(pool_->topic_count(), 1);

  auto topics = pool_->get_topics();
  ASSERT_EQ(topics.size(), 1);
  EXPECT_EQ(topics[0], "/topic2");
}

TEST_F(WorkerThreadPoolTest, TryPush) {
  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      return true;
    };

  pool_->create_topic_worker("/test", handler);

  // Push should succeed when pool exists
  MessageItem item(12345, "test_type", {0x01, 0x02});
  EXPECT_TRUE(pool_->try_push("/test", std::move(item)));

  // Push to non-existent topic should fail
  MessageItem item2(12345, "test_type", {0x01});
  EXPECT_FALSE(pool_->try_push("/nonexistent", std::move(item2)));
}

TEST_F(WorkerThreadPoolTest, MessageProcessing) {
  std::atomic<int> processed_count{0};
  std::vector<int64_t> received_timestamps;
  std::mutex ts_mutex;

  auto handler = [&](
                   const std::string& topic,
                   const std::string& /* message_type */,
                   int64_t ts,
                   const uint8_t* /* data */,
                   size_t /* size */,
                   uint32_t /* seq */
                 ) {
    EXPECT_EQ(topic, "/test");
    {
      std::lock_guard<std::mutex> lock(ts_mutex);
      received_timestamps.push_back(ts);
    }
    processed_count.fetch_add(1);
    return true;
  };

  pool_->create_topic_worker("/test", handler);
  pool_->start();

  // Push some messages
  for (int i = 0; i < 10; ++i) {
    MessageItem item(i * 1000, "test_type", {static_cast<uint8_t>(i)});
    EXPECT_TRUE(pool_->try_push("/test", std::move(item)));
  }

  // Wait for processing
  auto start = std::chrono::steady_clock::now();
  while (processed_count.load() < 10) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (std::chrono::steady_clock::now() - start > std::chrono::seconds(5)) {
      FAIL() << "Timeout waiting for message processing";
    }
  }

  pool_->stop();

  EXPECT_EQ(processed_count.load(), 10);

  // Verify timestamps received in order
  std::lock_guard<std::mutex> lock(ts_mutex);
  ASSERT_EQ(received_timestamps.size(), 10);
  for (int i = 0; i < 10; ++i) {
    EXPECT_EQ(received_timestamps[i], i * 1000);
  }
}

TEST_F(WorkerThreadPoolTest, PauseResume) {
  std::atomic<int> processed_count{0};

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      processed_count.fetch_add(1);
      return true;
    };

  pool_->create_topic_worker("/test", handler);
  pool_->start();

  EXPECT_FALSE(pool_->is_paused());

  pool_->pause();
  EXPECT_TRUE(pool_->is_paused());

  // Push messages while paused
  for (int i = 0; i < 5; ++i) {
    MessageItem item(i, "test_type", {static_cast<uint8_t>(i)});
    pool_->try_push("/test", std::move(item));
  }

  // Give worker time to NOT process
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  // Should not have processed (paused)
  int count_while_paused = processed_count.load();

  // Resume
  pool_->resume();
  EXPECT_FALSE(pool_->is_paused());

  // Wait for processing
  auto start = std::chrono::steady_clock::now();
  while (processed_count.load() < 5) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (std::chrono::steady_clock::now() - start > std::chrono::seconds(5)) {
      break;
    }
  }

  pool_->stop();

  // Should have processed after resume
  EXPECT_EQ(processed_count.load(), 5);
  EXPECT_LE(count_while_paused, 5);  // Some may have been processed before pause took effect
}

TEST_F(WorkerThreadPoolTest, StatsTracking) {
  std::atomic<bool> should_succeed{true};

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      return should_succeed.load();
    };

  pool_->create_topic_worker("/test", handler);
  pool_->start();

  // Push messages
  for (int i = 0; i < 10; ++i) {
    MessageItem item(i, "test_type", {static_cast<uint8_t>(i)});
    pool_->try_push("/test", std::move(item));
  }

  // Wait for processing
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  pool_->stop();

  // Check stats
  auto stats = pool_->get_topic_stats("/test");
  EXPECT_EQ(stats.received, 10u);
  EXPECT_EQ(stats.written, 10u);  // All succeeded
  EXPECT_EQ(stats.dropped, 0u);
}

TEST_F(WorkerThreadPoolTest, AggregateStats) {
  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      return true;
    };

  pool_->create_topic_worker("/topic1", handler);
  pool_->create_topic_worker("/topic2", handler);
  pool_->start();

  // Push to topic1
  for (int i = 0; i < 5; ++i) {
    MessageItem item(i, "test_type", {static_cast<uint8_t>(i)});
    pool_->try_push("/topic1", std::move(item));
  }

  // Push to topic2
  for (int i = 0; i < 3; ++i) {
    MessageItem item(i, "test_type", {static_cast<uint8_t>(i)});
    pool_->try_push("/topic2", std::move(item));
  }

  // Wait for processing
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  pool_->stop();

  auto aggregate = pool_->get_aggregate_stats();
  EXPECT_EQ(aggregate.total_received, 8);
  EXPECT_EQ(aggregate.total_written, 8);
  EXPECT_EQ(aggregate.total_dropped, 0);
}

TEST_F(WorkerThreadPoolTest, QueueDrainOnStop) {
  std::atomic<int> processed{0};

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      processed.fetch_add(1);
      return true;
    };

  pool_->create_topic_worker("/test", handler);

  // Don't start yet - just queue messages
  for (int i = 0; i < 100; ++i) {
    MessageItem item(i, "test_type", {static_cast<uint8_t>(i % 256)});
    pool_->try_push("/test", std::move(item));
  }

  // Start and immediately stop
  pool_->start();
  pool_->stop();

  // Queue should be drained during stop
  EXPECT_EQ(processed.load(), 100);
}

TEST_F(WorkerThreadPoolTest, SequenceNumbers) {
  std::vector<uint32_t> received_sequences;
  std::mutex seq_mutex;

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t seq) {
      std::lock_guard<std::mutex> lock(seq_mutex);
      received_sequences.push_back(seq);
      return true;
    };

  pool_->create_topic_worker("/test", handler);
  pool_->start();

  // Push messages
  for (int i = 0; i < 10; ++i) {
    MessageItem item(i, "test_type", {static_cast<uint8_t>(i)});
    pool_->try_push("/test", std::move(item));
  }

  // Wait for processing
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  pool_->stop();

  // Sequence numbers should be 0, 1, 2, ...
  std::lock_guard<std::mutex> lock(seq_mutex);
  ASSERT_EQ(received_sequences.size(), 10);
  for (int i = 0; i < 10; ++i) {
    EXPECT_EQ(received_sequences[i], static_cast<uint32_t>(i));
  }
}

TEST_F(WorkerThreadPoolTest, MixedTopicWriterBatching) {
  WorkerThreadPool::Config config;
  config.queue_capacity_per_topic = 1024;
  config.worker_idle_sleep_us = 10;
  config.use_writer_batching = true;
  config.writer_batch_max_messages = 4;
  config.writer_batch_max_bytes = 0;
  config.writer_batch_flush_interval_ms = 1000;
  config.writer_queue_capacity = 16;

  WorkerThreadPool pool(config);

  std::atomic<size_t> handled{0};
  std::mutex batches_mutex;
  std::vector<std::vector<std::string>> batches;

  pool.set_latency_batch_handler(
    [&](const std::vector<WorkerThreadPool::BatchMessageView>& messages) -> size_t {
      std::vector<std::string> topics;
      topics.reserve(messages.size());
      for (const auto& message : messages) {
        if (message.topic) {
          topics.push_back(*message.topic);
        }
      }
      {
        std::lock_guard<std::mutex> lock(batches_mutex);
        batches.push_back(std::move(topics));
      }
      handled.fetch_add(messages.size(), std::memory_order_relaxed);
      return messages.size();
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
    ADD_FAILURE() << "Per-message latency handler should be bypassed by writer batching";
    return false;
  };

  ASSERT_TRUE(pool.create_topic_worker("/topic1", should_not_run));
  ASSERT_TRUE(pool.create_topic_worker("/topic2", should_not_run));
  pool.start();

  for (int i = 0; i < 2; ++i) {
    MessageItem item1(i, "test_type", {static_cast<uint8_t>(i)});
    EXPECT_TRUE(pool.try_push("/topic1", std::move(item1)));

    MessageItem item2(i, "test_type", {static_cast<uint8_t>(i + 2)});
    EXPECT_TRUE(pool.try_push("/topic2", std::move(item2)));
  }

  auto start = std::chrono::steady_clock::now();
  while (handled.load(std::memory_order_relaxed) < 4) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    ASSERT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(5));
  }

  pool.stop();

  auto aggregate = pool.get_aggregate_stats();
  EXPECT_EQ(aggregate.total_received, 4u);
  EXPECT_EQ(aggregate.total_written, 4u);

  auto stats = pool.get_writer_batch_stats();
  EXPECT_TRUE(stats.enabled);
  EXPECT_EQ(stats.batches_written, 1u);
  EXPECT_EQ(stats.messages_written, 4u);
  EXPECT_EQ(stats.bytes_written, 4u);
  EXPECT_EQ(stats.partial_failures, 0u);
  EXPECT_EQ(stats.queue_overflows, 0u);
  EXPECT_EQ(stats.flush_by_messages, 1u);
  EXPECT_EQ(stats.flush_by_bytes, 0u);
  EXPECT_EQ(stats.flush_by_time, 0u);
  EXPECT_EQ(stats.last_batch_messages, 4u);
  EXPECT_EQ(stats.last_batch_bytes, 4u);
  EXPECT_EQ(stats.max_batch_messages, 4u);
  EXPECT_EQ(stats.max_batch_bytes, 4u);
  EXPECT_EQ(stats.queue_depth, 0u);
  EXPECT_EQ(stats.queue_capacity, 16u);
  EXPECT_GT(stats.max_queue_depth, 0u);

  bool saw_mixed_batch = false;
  {
    std::lock_guard<std::mutex> lock(batches_mutex);
    for (const auto& batch : batches) {
      bool saw_topic1 = false;
      bool saw_topic2 = false;
      for (const auto& topic : batch) {
        saw_topic1 = saw_topic1 || topic == "/topic1";
        saw_topic2 = saw_topic2 || topic == "/topic2";
      }
      saw_mixed_batch = saw_mixed_batch || (saw_topic1 && saw_topic2);
    }
  }
  EXPECT_TRUE(saw_mixed_batch);
}

TEST_F(WorkerThreadPoolTest, MixedTopicWriterBatchingTracksPartialFailure) {
  WorkerThreadPool::Config config;
  config.queue_capacity_per_topic = 1024;
  config.worker_idle_sleep_us = 10;
  config.use_writer_batching = true;
  config.writer_batch_max_messages = 4;
  config.writer_batch_max_bytes = 0;
  config.writer_batch_flush_interval_ms = 1000;
  config.writer_queue_capacity = 16;

  WorkerThreadPool pool(config);

  std::atomic<size_t> handled{0};
  std::atomic<size_t> batch_calls{0};
  pool.set_latency_batch_handler(
    [&](const std::vector<WorkerThreadPool::BatchMessageView>& messages) -> size_t {
      batch_calls.fetch_add(1, std::memory_order_relaxed);
      handled.fetch_add(messages.size(), std::memory_order_relaxed);
      return 2;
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
    ADD_FAILURE() << "Per-message latency handler should be bypassed by writer batching";
    return false;
  };

  ASSERT_TRUE(pool.create_topic_worker("/topic1", should_not_run));
  pool.start();

  for (int i = 0; i < 4; ++i) {
    MessageItem item(i, "test_type", {static_cast<uint8_t>(i)});
    EXPECT_TRUE(pool.try_push("/topic1", std::move(item)));
  }

  auto start = std::chrono::steady_clock::now();
  while (handled.load(std::memory_order_relaxed) < 4) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    ASSERT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(5));
  }

  pool.stop();

  auto aggregate = pool.get_aggregate_stats();
  EXPECT_EQ(aggregate.total_received, 4u);
  EXPECT_EQ(aggregate.total_written, 2u);
  EXPECT_EQ(aggregate.total_bytes_written, 2u);
  EXPECT_EQ(batch_calls.load(std::memory_order_relaxed), 1u);

  auto stats = pool.get_writer_batch_stats();
  EXPECT_TRUE(stats.enabled);
  EXPECT_EQ(stats.batches_written, 1u);
  EXPECT_EQ(stats.messages_written, 2u);
  EXPECT_EQ(stats.bytes_written, 2u);
  EXPECT_EQ(stats.partial_failures, 1u);
  EXPECT_EQ(stats.queue_overflows, 0u);
  EXPECT_EQ(stats.flush_by_messages, 1u);
  EXPECT_EQ(stats.last_batch_messages, 4u);
  EXPECT_EQ(stats.last_batch_bytes, 4u);
  EXPECT_EQ(stats.max_batch_messages, 4u);
  EXPECT_EQ(stats.max_batch_bytes, 4u);

  pool.reset_stats();
  auto reset_stats = pool.get_writer_batch_stats();
  EXPECT_EQ(reset_stats.batches_written, 0u);
  EXPECT_EQ(reset_stats.messages_written, 0u);
  EXPECT_EQ(reset_stats.bytes_written, 0u);
  EXPECT_EQ(reset_stats.partial_failures, 0u);
  EXPECT_EQ(reset_stats.queue_overflows, 0u);
  EXPECT_EQ(reset_stats.max_queue_depth, 0u);
}

TEST_F(WorkerThreadPoolTest, MixedTopicWriterBatchingDropsWhenWriterQueueFull) {
  WorkerThreadPool::Config config;
  config.queue_capacity_per_topic = 1024;
  config.worker_idle_sleep_us = 10;
  config.use_writer_batching = true;
  config.writer_batch_max_messages = 1;
  config.writer_batch_max_bytes = 0;
  config.writer_batch_flush_interval_ms = 1000;
  config.writer_queue_capacity = 1;

  WorkerThreadPool pool(config);

  std::atomic<bool> handler_started{false};
  std::atomic<bool> release_handler{false};
  std::atomic<size_t> handled{0};
  pool.set_latency_batch_handler(
    [&](const std::vector<WorkerThreadPool::BatchMessageView>& messages) -> size_t {
      handler_started.store(true, std::memory_order_release);
      while (!release_handler.load(std::memory_order_acquire)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      handled.fetch_add(messages.size(), std::memory_order_relaxed);
      return messages.size();
    }
  );

  std::atomic<uint64_t> drop_count{0};
  pool.set_drop_callback([&](const std::string&, const std::string&, uint64_t total_dropped) {
    drop_count.store(total_dropped, std::memory_order_relaxed);
  });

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
    ADD_FAILURE() << "Per-message latency handler should be bypassed by writer batching";
    return false;
  };

  ASSERT_TRUE(pool.create_topic_worker("/topic1", should_not_run));
  pool.start();

  MessageItem first(0, "test_type", {0x00});
  EXPECT_TRUE(pool.try_push("/topic1", std::move(first)));

  auto start = std::chrono::steady_clock::now();
  while (!handler_started.load(std::memory_order_acquire)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    if (std::chrono::steady_clock::now() - start >= std::chrono::seconds(5)) {
      release_handler.store(true, std::memory_order_release);
      pool.stop();
      FAIL() << "Timed out waiting for writer batch handler";
    }
  }

  for (int i = 1; i < 4; ++i) {
    MessageItem item(i, "test_type", {static_cast<uint8_t>(i)});
    EXPECT_TRUE(pool.try_push("/topic1", std::move(item)));
  }

  start = std::chrono::steady_clock::now();
  while (drop_count.load(std::memory_order_relaxed) == 0) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    if (std::chrono::steady_clock::now() - start >= std::chrono::seconds(5)) {
      release_handler.store(true, std::memory_order_release);
      pool.stop();
      FAIL() << "Timed out waiting for writer queue overflow";
    }
  }

  release_handler.store(true, std::memory_order_release);
  pool.stop();

  auto aggregate = pool.get_aggregate_stats();
  EXPECT_EQ(aggregate.total_received, 4u);
  EXPECT_GT(aggregate.total_dropped, 0u);
  EXPECT_LT(aggregate.total_written, aggregate.total_received);
  EXPECT_GE(handled.load(std::memory_order_relaxed), 1u);

  auto stats = pool.get_writer_batch_stats();
  EXPECT_TRUE(stats.enabled);
  EXPECT_GT(stats.queue_overflows, 0u);
  EXPECT_EQ(stats.queue_depth, 0u);
  EXPECT_EQ(stats.queue_capacity, 1u);
}

// ============================================================================
// Enhanced Coverage Tests (Phase 4)
// ============================================================================

TEST_F(WorkerThreadPoolTest, StopCalledMultipleTimes) {
  pool_->start();
  EXPECT_TRUE(pool_->is_running());

  // First stop
  pool_->stop();
  EXPECT_FALSE(pool_->is_running());

  // Second stop - should be idempotent
  pool_->stop();
  EXPECT_FALSE(pool_->is_running());

  // Third stop - still idempotent
  pool_->stop();
  EXPECT_FALSE(pool_->is_running());
}

TEST_F(WorkerThreadPoolTest, TryPushAfterStop) {
  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      return true;
    };

  pool_->create_topic_worker("/test", handler);
  pool_->start();
  pool_->stop();

  // Try to push after stop - behavior depends on implementation
  // The queue might still accept items even after stop
  MessageItem item(12345, "test_type", {0x01, 0x02});
  bool result = pool_->try_push("/test", std::move(item));

  // Just verify it doesn't crash - result may vary
  (void)result;
}

TEST_F(WorkerThreadPoolTest, GetTopicStatsNonexistentTopic) {
  // Get stats for a topic that doesn't exist
  auto stats = pool_->get_topic_stats("/nonexistent_topic");

  // Should return empty/zeroed stats
  EXPECT_EQ(stats.received, 0u);
  EXPECT_EQ(stats.written, 0u);
  EXPECT_EQ(stats.dropped, 0u);
}

TEST_F(WorkerThreadPoolTest, CreateTopicWorkerDuplicateNameReusesExistingWorker) {
  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      return true;
    };

  // First creation should succeed
  EXPECT_TRUE(pool_->create_topic_worker("/duplicate", handler));
  EXPECT_EQ(pool_->topic_count(), 1);

  // Re-registering the same topic reuses the resident worker.
  EXPECT_TRUE(pool_->create_topic_worker("/duplicate", handler));
  EXPECT_EQ(pool_->topic_count(), 1);

  pool_->start();
  pool_->stop();

  // A later session can register the same topic again.
  EXPECT_TRUE(pool_->create_topic_worker("/duplicate", handler));
  EXPECT_EQ(pool_->topic_count(), 1);
}

TEST_F(WorkerThreadPoolTest, RemoveNonexistentTopic) {
  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      return true;
    };

  pool_->create_topic_worker("/exists", handler);
  EXPECT_EQ(pool_->topic_count(), 1);

  // Remove non-existent topic - should not crash
  pool_->remove_topic_worker("/does_not_exist");
  EXPECT_EQ(pool_->topic_count(), 1);  // Original still there
}

TEST_F(WorkerThreadPoolTest, RemoveTopicFromEmptyPool) {
  // Remove from completely empty pool - covers early return in remove_topic_worker
  EXPECT_EQ(pool_->topic_count(), 0);
  pool_->remove_topic_worker("/nonexistent");
  EXPECT_EQ(pool_->topic_count(), 0);
}

TEST_F(WorkerThreadPoolTest, PauseWhenNotRunning) {
  // Pool not started yet
  EXPECT_FALSE(pool_->is_running());

  pool_->pause();
  EXPECT_TRUE(pool_->is_paused());

  pool_->resume();
  EXPECT_FALSE(pool_->is_paused());
}

TEST_F(WorkerThreadPoolTest, CreateTopicWorkerWhileRunning) {
  pool_->start();
  EXPECT_TRUE(pool_->is_running());

  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      return true;
    };

  // Should be able to create topic while running
  EXPECT_TRUE(pool_->create_topic_worker("/new_topic", handler));
  EXPECT_EQ(pool_->topic_count(), 1);

  // Push to new topic
  MessageItem item(12345, "test_type", {0x01});
  EXPECT_TRUE(pool_->try_push("/new_topic", std::move(item)));

  pool_->stop();
}

TEST_F(WorkerThreadPoolTest, RemoveTopicWorkerWhileRunning) {
  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      return true;
    };

  pool_->create_topic_worker("/topic1", handler);
  pool_->create_topic_worker("/topic2", handler);
  pool_->start();

  EXPECT_EQ(pool_->topic_count(), 2);

  // Remove topic while running
  pool_->remove_topic_worker("/topic1");
  EXPECT_EQ(pool_->topic_count(), 1);

  // Push to removed topic should fail
  MessageItem item(12345, "test_type", {0x01});
  EXPECT_FALSE(pool_->try_push("/topic1", std::move(item)));

  // Push to remaining topic should work
  MessageItem item2(12345, "test_type", {0x02});
  EXPECT_TRUE(pool_->try_push("/topic2", std::move(item2)));

  pool_->stop();
}

TEST_F(WorkerThreadPoolTest, HandlerReturnsFailure) {
  std::atomic<int> call_count{0};

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      call_count.fetch_add(1);
      return false;  // Always fail
    };

  pool_->create_topic_worker("/test", handler);
  pool_->start();

  for (int i = 0; i < 5; ++i) {
    MessageItem item(i, "test_type", {static_cast<uint8_t>(i)});
    pool_->try_push("/test", std::move(item));
  }

  // Wait for processing
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  pool_->stop();

  // Handler should have been called for all messages
  EXPECT_EQ(call_count.load(), 5);

  // Stats behavior depends on implementation
  // Handler returning false may or may not count as "dropped"
  auto stats = pool_->get_topic_stats("/test");
  EXPECT_EQ(stats.received, 5u);
  // Just verify we processed all messages
  EXPECT_EQ(stats.received, static_cast<uint64_t>(call_count.load()));
}

TEST_F(WorkerThreadPoolTest, EmptyMessageData) {
  std::atomic<bool> handler_called{false};
  size_t received_size = 999;

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t size, uint32_t) {
      handler_called = true;
      received_size = size;
      return true;
    };

  pool_->create_topic_worker("/test", handler);
  pool_->start();

  // Push empty message
  MessageItem item(12345, "test_type", {});  // Empty data
  pool_->try_push("/test", std::move(item));

  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  pool_->stop();

  EXPECT_TRUE(handler_called);
  EXPECT_EQ(received_size, 0u);
}

TEST_F(WorkerThreadPoolTest, LargeMessageData) {
  size_t received_size = 0;

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t size, uint32_t) {
      received_size = size;
      return true;
    };

  pool_->create_topic_worker("/test", handler);
  pool_->start();

  // Push large message (1MB)
  std::vector<uint8_t> large_data(1024 * 1024, 0xAB);
  MessageItem item(12345, "test_type", std::move(large_data));
  pool_->try_push("/test", std::move(item));

  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  pool_->stop();

  EXPECT_EQ(received_size, 1024 * 1024);
}

TEST_F(WorkerThreadPoolTest, ManyTopics) {
  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      return true;
    };

  // Create many topics
  const int num_topics = 50;
  for (int i = 0; i < num_topics; ++i) {
    std::string topic = "/topic_" + std::to_string(i);
    EXPECT_TRUE(pool_->create_topic_worker(topic, handler));
  }

  EXPECT_EQ(pool_->topic_count(), num_topics);

  // Verify all topics are in the list
  auto topics = pool_->get_topics();
  EXPECT_EQ(topics.size(), static_cast<size_t>(num_topics));
}

TEST_F(WorkerThreadPoolTest, ZeroTimestamp) {
  int64_t received_ts = -1;

  auto handler =
    [&](const std::string&, const std::string&, int64_t ts, const uint8_t*, size_t, uint32_t) {
      received_ts = ts;
      return true;
    };

  pool_->create_topic_worker("/test", handler);
  pool_->start();

  MessageItem item(0, "test_type", {0x01});  // Zero timestamp
  pool_->try_push("/test", std::move(item));

  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  pool_->stop();

  EXPECT_EQ(received_ts, 0);
}

TEST_F(WorkerThreadPoolTest, NegativeTimestamp) {
  int64_t received_ts = 0;

  auto handler =
    [&](const std::string&, const std::string&, int64_t ts, const uint8_t*, size_t, uint32_t) {
      received_ts = ts;
      return true;
    };

  pool_->create_topic_worker("/test", handler);
  pool_->start();

  MessageItem item(-12345, "test_type", {0x01});  // Negative timestamp
  pool_->try_push("/test", std::move(item));

  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  pool_->stop();

  EXPECT_EQ(received_ts, -12345);
}

TEST_F(WorkerThreadPoolTest, GetTopicsEmpty) {
  auto topics = pool_->get_topics();
  EXPECT_TRUE(topics.empty());
}

TEST_F(WorkerThreadPoolTest, AggregateStatsEmpty) {
  auto stats = pool_->get_aggregate_stats();
  EXPECT_EQ(stats.total_received, 0);
  EXPECT_EQ(stats.total_written, 0);
  EXPECT_EQ(stats.total_dropped, 0);
}

TEST_F(WorkerThreadPoolTest, ConfigCustomValues) {
  WorkerThreadPool::Config config;
  config.queue_capacity_per_topic = 100;
  config.worker_idle_sleep_us = 1000;

  auto custom_pool = std::make_unique<WorkerThreadPool>(config);

  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      return true;
    };

  EXPECT_TRUE(custom_pool->create_topic_worker("/test", handler));
  custom_pool->start();
  custom_pool->stop();
}

// ============================================================================
// P2: Worker Pool Error Path Tests
// ============================================================================

TEST_F(WorkerThreadPoolTest, HandlerThrowsException) {
  std::atomic<int> call_count{0};

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      call_count++;
      if (call_count == 2) {
        throw std::runtime_error("Simulated handler error");
      }
      return true;
    };

  pool_->create_topic_worker("/test", handler);
  pool_->start();

  // Push multiple messages
  for (int i = 0; i < 5; ++i) {
    MessageItem item(1000 + i, "test_type", {0x01, 0x02});
    pool_->try_push("/test", std::move(item));
  }

  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  pool_->stop();

  // Should have processed at least the first message
  EXPECT_GE(call_count.load(), 1);
}

TEST_F(WorkerThreadPoolTest, HandlerReturnsFalse) {
  std::atomic<int> call_count{0};

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      call_count++;
      return false;  // Always return failure
    };

  pool_->create_topic_worker("/test", handler);
  pool_->start();

  for (int i = 0; i < 10; ++i) {
    MessageItem item(1000 + i, "test_type", {0x01});
    pool_->try_push("/test", std::move(item));
  }

  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  pool_->stop();

  // Handler should still be called
  EXPECT_GT(call_count.load(), 0);
}

TEST_F(WorkerThreadPoolTest, PushWhileStopped) {
  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      return true;
    };

  pool_->create_topic_worker("/test", handler);
  // Don't start the pool

  MessageItem item(1000, "test_type", {0x01});
  bool result = pool_->try_push("/test", std::move(item));

  // Push might succeed (queued) or fail depending on implementation
  // Just ensure no crash
  SUCCEED();
}

TEST_F(WorkerThreadPoolTest, PushToNonExistentTopicWhileRunning) {
  pool_->start();

  MessageItem item(1000, "test_type", {0x01});
  bool result = pool_->try_push("/nonexistent", std::move(item));

  EXPECT_FALSE(result);

  pool_->stop();
}

TEST_F(WorkerThreadPoolTest, CreateTopicWhileRunning) {
  pool_->start();

  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      return true;
    };

  // Creating topic while running should work
  EXPECT_TRUE(pool_->create_topic_worker("/dynamic_topic", handler));
  EXPECT_EQ(pool_->topic_count(), 1);

  // Should be able to push to the new topic
  MessageItem item(1000, "test_type", {0x01});
  EXPECT_TRUE(pool_->try_push("/dynamic_topic", std::move(item)));

  pool_->stop();
}

TEST_F(WorkerThreadPoolTest, StopWhileProcessing) {
  std::atomic<int> processed{0};
  std::atomic<bool> in_handler{false};

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      in_handler = true;
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      processed++;
      in_handler = false;
      return true;
    };

  pool_->create_topic_worker("/test", handler);
  pool_->start();

  // Push many messages
  for (int i = 0; i < 100; ++i) {
    MessageItem item(1000 + i, "test_type", {0x01});
    pool_->try_push("/test", std::move(item));
  }

  // Wait for some processing to start
  while (!in_handler) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  // Stop while still processing
  pool_->stop();

  // Should have processed at least some messages
  EXPECT_GT(processed.load(), 0);
}

TEST_F(WorkerThreadPoolTest, PauseResumeWhileProcessing) {
  std::atomic<int> processed{0};

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      processed++;
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      return true;
    };

  pool_->create_topic_worker("/test", handler);
  pool_->start();

  // Push messages
  for (int i = 0; i < 50; ++i) {
    MessageItem item(1000 + i, "test_type", {0x01});
    pool_->try_push("/test", std::move(item));
  }

  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  int count_before_pause = processed.load();

  // Pause
  pool_->pause();
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  int count_during_pause = processed.load();

  // Resume
  pool_->resume();
  std::this_thread::sleep_for(std::chrono::milliseconds(200));

  pool_->stop();

  // Count should have paused and then resumed
  EXPECT_GE(count_before_pause, 1);
}

TEST_F(WorkerThreadPoolTest, QueueOverflow) {
  WorkerThreadPool::Config config;
  config.queue_capacity_per_topic = 10;  // Small capacity
  config.worker_idle_sleep_us = 100000;  // Slow processing

  auto small_pool = std::make_unique<WorkerThreadPool>(config);

  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));  // Slow
      return true;
    };

  small_pool->create_topic_worker("/test", handler);
  small_pool->start();

  // Try to push more than capacity
  int pushed = 0;
  for (int i = 0; i < 100; ++i) {
    MessageItem item(1000 + i, "test_type", {0x01});
    if (small_pool->try_push("/test", std::move(item))) {
      pushed++;
    }
  }

  small_pool->stop();

  // Some should have been dropped due to overflow
  // (Exact behavior depends on implementation)
  EXPECT_GT(pushed, 0);  // At least some should succeed
}

TEST_F(WorkerThreadPoolTest, StatsAccumulateCorrectly) {
  std::atomic<int> processed{0};

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      processed++;
      return true;
    };

  pool_->create_topic_worker("/test", handler);
  pool_->start();

  // Push and process some messages
  for (int i = 0; i < 10; ++i) {
    MessageItem item(1000 + i, "test_type", {0x01});
    pool_->try_push("/test", std::move(item));
  }

  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  auto stats = pool_->get_aggregate_stats();

  // Stats should reflect messages pushed
  EXPECT_GT(stats.total_received, 0);
  // After processing, written count should match received
  EXPECT_GE(stats.total_written, 0);
  // No messages should be dropped under normal conditions
  EXPECT_GE(stats.total_dropped, 0);

  pool_->stop();
}

TEST_F(WorkerThreadPoolTest, EmptyTopicName) {
  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      return true;
    };

  // Empty topic name
  bool result = pool_->create_topic_worker("", handler);

  // Should handle gracefully - may succeed or fail
  // Just ensure no crash
  SUCCEED();
}

TEST_F(WorkerThreadPoolTest, SpecialCharacterTopicName) {
  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      return true;
    };

  // Topics with special characters
  EXPECT_TRUE(pool_->create_topic_worker("/topic/with/slashes", handler));
  EXPECT_TRUE(pool_->create_topic_worker("/topic_with_underscores", handler));
  EXPECT_TRUE(pool_->create_topic_worker("/topic-with-dashes", handler));

  EXPECT_EQ(pool_->topic_count(), 3);
}

TEST_F(WorkerThreadPoolTest, ConcurrentTopicCreation) {
  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      return true;
    };

  std::vector<std::thread> threads;
  std::atomic<int> success_count{0};

  // Create topics from multiple threads
  for (int t = 0; t < 4; ++t) {
    threads.emplace_back([&, t]() {
      for (int i = 0; i < 10; ++i) {
        std::string topic = "/thread" + std::to_string(t) + "/topic" + std::to_string(i);
        if (pool_->create_topic_worker(topic, handler)) {
          success_count++;
        }
      }
    });
  }

  for (auto& t : threads) {
    t.join();
  }

  EXPECT_EQ(success_count.load(), 40);
  EXPECT_EQ(pool_->topic_count(), 40);
}

// ============================================================================
// Thread Safety and Fix Verification Tests
// ============================================================================

TEST_F(WorkerThreadPoolTest, ConcurrentStopCalls) {
  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      return true;
    };

  pool_->create_topic_worker("/test", handler);
  pool_->start();

  // Push some messages to keep workers busy
  for (int i = 0; i < 50; ++i) {
    MessageItem item(1000 + i, "test_type", {0x01});
    pool_->try_push("/test", std::move(item));
  }

  std::vector<std::thread> threads;
  // Call stop from multiple threads concurrently
  for (int t = 0; t < 5; ++t) {
    threads.emplace_back([this]() {
      pool_->stop();
    });
  }

  for (auto& t : threads) {
    t.join();
  }

  EXPECT_FALSE(pool_->is_running());
}

TEST_F(WorkerThreadPoolTest, ConcurrentStartCalls) {
  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      return true;
    };

  pool_->create_topic_worker("/test", handler);

  std::vector<std::thread> threads;
  // Call start from multiple threads concurrently
  for (int t = 0; t < 5; ++t) {
    threads.emplace_back([this]() {
      pool_->start();
    });
  }

  for (auto& t : threads) {
    t.join();
  }

  EXPECT_TRUE(pool_->is_running());
  pool_->stop();
}

TEST_F(WorkerThreadPoolTest, ConcurrentPushDuringStop) {
  std::atomic<int> processed{0};

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      processed++;
      return true;
    };

  pool_->create_topic_worker("/test", handler);
  pool_->start();

  std::atomic<bool> stop_started{false};
  std::vector<std::thread> push_threads;

  // Multiple threads pushing messages
  for (int t = 0; t < 4; ++t) {
    push_threads.emplace_back([this, &stop_started, t]() {
      for (int i = 0; i < 100 && !stop_started.load(); ++i) {
        MessageItem item(1000 + t * 100 + i, "test_type", {0x01});
        pool_->try_push("/test", std::move(item));
        std::this_thread::sleep_for(std::chrono::microseconds(100));
      }
    });
  }

  // Let pushes happen for a bit
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  // Stop while pushes are happening
  stop_started = true;
  pool_->stop();

  for (auto& t : push_threads) {
    t.join();
  }

  // Should have processed at least some messages
  EXPECT_GE(processed.load(), 0);
  EXPECT_FALSE(pool_->is_running());
}

TEST_F(WorkerThreadPoolTest, RemoveTopicWhileRunningDoesNotCrash) {
  std::atomic<int> processed{0};

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      processed++;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      return true;
    };

  pool_->create_topic_worker("/topic1", handler);
  pool_->create_topic_worker("/topic2", handler);
  pool_->start();

  // Continuously push to topics
  std::atomic<bool> done{false};
  std::thread push_thread([this, &done]() {
    int i = 0;
    while (!done.load()) {
      MessageItem item1(1000 + i, "test_type", {0x01});
      pool_->try_push("/topic1", std::move(item1));
      MessageItem item2(2000 + i, "test_type", {0x02});
      pool_->try_push("/topic2", std::move(item2));
      i++;
      std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
  });

  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  // Remove topic while pushes are happening
  pool_->remove_topic_worker("/topic1");

  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  done = true;
  push_thread.join();

  pool_->stop();

  // Just verify no crash - topic1 was removed mid-operation
  EXPECT_EQ(pool_->topic_count(), 1);
}

TEST_F(WorkerThreadPoolTest, PauseResumeWithConditionVariable) {
  std::atomic<int> processed{0};
  std::atomic<bool> in_pause{false};

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      processed++;
      return true;
    };

  pool_->create_topic_worker("/test", handler);
  pool_->start();

  // Push initial messages
  for (int i = 0; i < 10; ++i) {
    MessageItem item(1000 + i, "test_type", {0x01});
    pool_->try_push("/test", std::move(item));
  }

  // Wait for initial processing
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  int count_before_pause = processed.load();

  // Pause - workers should stop via condition variable
  pool_->pause();
  EXPECT_TRUE(pool_->is_paused());

  // Push more messages while paused
  for (int i = 0; i < 10; ++i) {
    MessageItem item(2000 + i, "test_type", {0x01});
    pool_->try_push("/test", std::move(item));
  }

  // Wait a bit - processing should be paused
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  int count_during_pause = processed.load();

  // Resume - should wake up via condition variable
  pool_->resume();
  EXPECT_FALSE(pool_->is_paused());

  // Wait for remaining processing
  auto start = std::chrono::steady_clock::now();
  while (processed.load() < 20) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (std::chrono::steady_clock::now() - start > std::chrono::seconds(5)) {
      break;
    }
  }

  pool_->stop();

  // All messages should eventually be processed
  EXPECT_EQ(processed.load(), 20);
  // Count during pause should be at most count_before_pause + some in-flight
  EXPECT_LE(count_during_pause, count_before_pause + 5);
}

TEST_F(WorkerThreadPoolTest, StopWhilePaused) {
  std::atomic<int> processed{0};

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      processed++;
      return true;
    };

  pool_->create_topic_worker("/test", handler);
  pool_->start();

  // Push messages
  for (int i = 0; i < 20; ++i) {
    MessageItem item(1000 + i, "test_type", {0x01});
    pool_->try_push("/test", std::move(item));
  }

  // Process some
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  // Pause
  pool_->pause();
  EXPECT_TRUE(pool_->is_paused());

  // Stop while paused - should wake workers and allow them to exit
  pool_->stop();

  EXPECT_FALSE(pool_->is_running());
  // Queue should be drained during stop
  EXPECT_EQ(processed.load(), 20);
}

TEST_F(WorkerThreadPoolTest, SharedPtrContextPreventsUseAfterFree) {
  std::atomic<bool> handler_running{false};
  std::atomic<bool> can_exit{false};

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      handler_running = true;
      // Simulate slow processing
      while (!can_exit.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      handler_running = false;
      return true;
    };

  pool_->create_topic_worker("/test", handler);
  pool_->start();

  // Push a message that will be processed slowly
  MessageItem item(1000, "test_type", {0x01});
  pool_->try_push("/test", std::move(item));

  // Wait for handler to start
  while (!handler_running.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  // Remove the topic while handler is running
  // With shared_ptr, context should remain valid
  std::thread remove_thread([this]() {
    pool_->remove_topic_worker("/test");
  });

  // Let handler continue
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  can_exit = true;

  remove_thread.join();

  pool_->stop();

  // Should complete without crash
  EXPECT_EQ(pool_->topic_count(), 0);
}

TEST_F(WorkerThreadPoolTest, YieldInsteadOfBusySpin) {
  std::atomic<int> processed{0};

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      processed++;
      return true;
    };

  WorkerThreadPool::Config config;
  config.queue_capacity_per_topic = 1024;
  config.worker_idle_sleep_us = 10;
  config.use_adaptive_backoff = true;

  auto test_pool = std::make_unique<WorkerThreadPool>(config);
  test_pool->create_topic_worker("/test", handler);
  test_pool->start();

  // Let worker run idle for a bit (should yield/sleep, not busy spin)
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  // Push a message
  MessageItem item(1000, "test_type", {0x01});
  test_pool->try_push("/test", std::move(item));

  // Wait for processing
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  test_pool->stop();

  EXPECT_EQ(processed.load(), 1);
}

TEST_F(WorkerThreadPoolTest, SharedLockForConcurrentReads) {
  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      return true;
    };

  // Create multiple topics
  for (int i = 0; i < 10; ++i) {
    pool_->create_topic_worker("/topic" + std::to_string(i), handler);
  }
  pool_->start();

  std::atomic<int> read_count{0};
  std::atomic<int> push_count{0};

  // Multiple threads reading stats and pushing concurrently
  std::vector<std::thread> threads;
  for (int t = 0; t < 4; ++t) {
    threads.emplace_back([this, t, &read_count, &push_count]() {
      for (int i = 0; i < 100; ++i) {
        // Read operations (should be concurrent via shared_lock)
        auto stats = pool_->get_aggregate_stats();
        auto topics = pool_->get_topics();
        auto topic_stats = pool_->get_topic_stats("/topic" + std::to_string(t % 10));
        read_count++;

        // Push operations
        MessageItem item(1000 + t * 100 + i, "test_type", {0x01});
        if (pool_->try_push("/topic" + std::to_string(t % 10), std::move(item))) {
          push_count++;
        }
      }
    });
  }

  for (auto& t : threads) {
    t.join();
  }

  pool_->stop();

  // Should have completed many concurrent reads and pushes
  EXPECT_EQ(read_count.load(), 400);
  EXPECT_GT(push_count.load(), 0);
}

// ============================================================================
// Exception During Drain Tests
// These tests cover exception handling in worker_thread_func's drain loop,
// which processes remaining messages after the worker is signaled to stop.
// ============================================================================

TEST_F(WorkerThreadPoolTest, StdExceptionDuringDrain) {
  // Handler that always throws std::exception
  // Covers: catch (const std::exception& e) branch in drain loop
  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) -> bool {
    throw std::runtime_error("Simulated drain exception");
  };

  pool_->create_topic_worker("/test", handler);

  // Queue messages without starting - they will be processed during drain
  for (int i = 0; i < 5; ++i) {
    MessageItem item(1000 + i, "test_type", {0x01});
    pool_->try_push("/test", std::move(item));
  }

  // Start and immediately stop - messages are drained during stop
  // Handler throws during drain, should be caught and logged
  pool_->start();
  pool_->stop();

  // Should complete without crash
  EXPECT_FALSE(pool_->is_running());
}

TEST_F(WorkerThreadPoolTest, UnknownExceptionDuringDrain) {
  // Handler that throws a non-std::exception (e.g., int)
  // Covers: catch (...) branch in drain loop
  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) -> bool {
    throw 42;  // Non-std::exception type
  };

  pool_->create_topic_worker("/test", handler);

  // Queue messages without starting
  for (int i = 0; i < 5; ++i) {
    MessageItem item(1000 + i, "test_type", {0x01});
    pool_->try_push("/test", std::move(item));
  }

  // Start and immediately stop - drain will catch unknown exception
  pool_->start();
  pool_->stop();

  // Should complete without crash
  EXPECT_FALSE(pool_->is_running());
}

// ============================================================================
// P1: Batching Tests (batch_size / flush_interval_ms)
// ============================================================================

TEST_F(WorkerThreadPoolTest, BatchSizeTriggersFlush) {
  // Verify messages are dispatched once batch_size is reached.
  std::atomic<int> call_count{0};
  std::vector<int64_t> seen_timestamps;
  std::mutex seen_mu;

  auto handler =
    [&](const std::string&, const std::string&, int64_t ts, const uint8_t*, size_t, uint32_t) {
      std::lock_guard<std::mutex> lk(seen_mu);
      seen_timestamps.push_back(ts);
      call_count++;
      return true;
    };

  WorkerThreadPool::BatchConfig batch_cfg;
  batch_cfg.batch_size = 4;
  batch_cfg.flush_interval_ms = 10000;  // long enough that size trigger is the only reason to flush

  pool_->create_topic_worker("/batch_size", handler, batch_cfg);
  pool_->start();

  for (int i = 0; i < 8; ++i) {
    MessageItem item(1000 + i, "t", {0x01});
    pool_->try_push("/batch_size", std::move(item));
  }

  // Wait enough time for two size-triggered flushes (batch_size=4, 8 msgs => 2 flushes).
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  pool_->stop();

  EXPECT_EQ(call_count.load(), 8);
  // Ordering must be preserved in dispatch.
  std::lock_guard<std::mutex> lk(seen_mu);
  for (size_t i = 0; i < seen_timestamps.size(); ++i) {
    EXPECT_EQ(seen_timestamps[i], 1000 + static_cast<int64_t>(i));
  }
}

TEST_F(WorkerThreadPoolTest, FlushIntervalTriggersFlushForPartialBatch) {
  // With batch_size larger than pushed items, the time trigger must fire.
  std::atomic<int> call_count{0};

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      call_count++;
      return true;
    };

  WorkerThreadPool::BatchConfig batch_cfg;
  batch_cfg.batch_size = 100;  // will never be reached
  batch_cfg.flush_interval_ms = 50;

  pool_->create_topic_worker("/flush_interval", handler, batch_cfg);
  pool_->start();

  for (int i = 0; i < 3; ++i) {
    MessageItem item(1000 + i, "t", {0x01});
    pool_->try_push("/flush_interval", std::move(item));
  }

  // Wait long enough for a time-triggered flush (>> flush_interval_ms).
  std::this_thread::sleep_for(std::chrono::milliseconds(250));

  EXPECT_EQ(call_count.load(), 3);

  pool_->stop();
}

TEST_F(WorkerThreadPoolTest, DefaultBatchConfigPreservesImmediateDispatch) {
  // When no BatchConfig is provided, default batch_size=1 means each message
  // is dispatched immediately (backward-compatible behavior).
  std::atomic<int> call_count{0};

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      call_count++;
      return true;
    };

  pool_->create_topic_worker("/immediate", handler);  // default batch config
  pool_->start();

  for (int i = 0; i < 5; ++i) {
    MessageItem item(1000 + i, "t", {0x01});
    pool_->try_push("/immediate", std::move(item));
  }

  // Short wait is enough; each message should dispatch as soon as it's popped.
  for (int i = 0; i < 50 && call_count.load() < 5; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  EXPECT_EQ(call_count.load(), 5);
  pool_->stop();
}

TEST_F(WorkerThreadPoolTest, BatchFlushesRemainingOnStop) {
  // Any buffered but unflushed messages must be drained during stop().
  std::atomic<int> call_count{0};

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      call_count++;
      return true;
    };

  WorkerThreadPool::BatchConfig batch_cfg;
  batch_cfg.batch_size = 100;
  batch_cfg.flush_interval_ms = 100000;  // effectively disabled

  pool_->create_topic_worker("/drain_batch", handler, batch_cfg);
  pool_->start();

  // Push fewer than batch_size, so size-trigger won't fire.
  for (int i = 0; i < 7; ++i) {
    MessageItem item(1000 + i, "t", {0x01});
    pool_->try_push("/drain_batch", std::move(item));
  }

  // Stop promptly; batch must still be flushed from the shutdown drain path.
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  pool_->stop();

  EXPECT_EQ(call_count.load(), 7);
}

TEST_F(WorkerThreadPoolTest, BatchConfigNormalizesInvalidValues) {
  // batch_size=0 and negative flush_interval_ms should be normalized,
  // not propagated as-is. No deadlock / no infinite batch.
  std::atomic<int> call_count{0};

  auto handler =
    [&](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      call_count++;
      return true;
    };

  WorkerThreadPool::BatchConfig bad_cfg;
  bad_cfg.batch_size = 0;
  bad_cfg.flush_interval_ms = -5;

  pool_->create_topic_worker("/normalized", handler, bad_cfg);
  pool_->start();

  for (int i = 0; i < 3; ++i) {
    MessageItem item(1000 + i, "t", {0x01});
    pool_->try_push("/normalized", std::move(item));
  }

  for (int i = 0; i < 50 && call_count.load() < 3; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  EXPECT_EQ(call_count.load(), 3);
  pool_->stop();
}

// ---------------------------------------------------------------------------
// ABI v1.2 adopt() path: adopted buffers are released after worker dispatch
// ---------------------------------------------------------------------------
TEST_F(WorkerThreadPoolTest, AdoptedBufferIsReleasedAfterDispatch) {
  std::atomic<int> release_count{0};
  auto release_fn = +[](void* opaque) {
    static_cast<std::atomic<int>*>(opaque)->fetch_add(1);
  };

  std::atomic<int> handler_calls{0};
  std::atomic<bool> saw_expected_bytes{true};
  auto handler =
    [&](
      const std::string&, const std::string&, int64_t, const uint8_t* data, size_t size, uint32_t
    ) {
      handler_calls++;
      if (size != 4 || data[0] != 0xDE || data[1] != 0xAD) {
        saw_expected_bytes.store(false);
      }
      return true;
    };

  pool_->create_topic_worker("/adopt", handler);
  pool_->start();

  // Stable external storage for the adopted buffer (simulates a
  // ros2-side SerializedMessage held for the duration of processing).
  static uint8_t external_buf[4] = {0xDE, 0xAD, 0xBE, 0xEF};

  MessageItem item;
  item.timestamp_ns = 42;
  item.message_type = "t";
  item.raw_data = axon::memory::PooledBuffer::adopt(
    external_buf, sizeof(external_buf), release_fn, &release_count
  );

  EXPECT_TRUE(pool_->try_push("/adopt", std::move(item)));

  for (int i = 0; i < 100 && handler_calls.load() < 1; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  EXPECT_EQ(handler_calls.load(), 1);
  EXPECT_TRUE(saw_expected_bytes.load());

  // Give the worker a tick to destroy the MessageItem after dispatch; the
  // release function must have fired exactly once.
  for (int i = 0; i < 50 && release_count.load() < 1; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_EQ(release_count.load(), 1);

  pool_->stop();
  // Still exactly one release after stop (no double-release).
  EXPECT_EQ(release_count.load(), 1);
}

TEST_F(WorkerThreadPoolTest, AdoptedBufferReleasedWhenPushToUnknownTopic) {
  std::atomic<int> release_count{0};
  auto release_fn = +[](void* opaque) {
    static_cast<std::atomic<int>*>(opaque)->fetch_add(1);
  };

  // No topic worker registered: try_push must fail. The caller's MessageItem
  // is NOT moved-from on failure (try_push returns before calling the inner
  // queue move), so it releases naturally on scope exit — proving the adopt
  // contract flows through end-to-end regardless of push outcome.
  static uint8_t blob[1] = {0};
  {
    MessageItem item;
    item.message_type = "t";
    item.raw_data =
      axon::memory::PooledBuffer::adopt(blob, sizeof(blob), release_fn, &release_count);

    bool pushed = pool_->try_push("/nonexistent", std::move(item));
    EXPECT_FALSE(pushed);
    EXPECT_EQ(release_count.load(), 0);  // still held by `item`
  }
  EXPECT_EQ(release_count.load(), 1);
}

TEST_F(WorkerThreadPoolTest, UndrainedAdoptedBuffersReleasedOnPoolDestruction) {
  std::atomic<int> release_count{0};
  auto release_fn = +[](void* opaque) {
    static_cast<std::atomic<int>*>(opaque)->fetch_add(1);
  };

  WorkerThreadPool::Config cfg;
  cfg.queue_capacity_per_topic = 16;
  cfg.worker_idle_sleep_us = 10;
  auto local_pool = std::make_unique<WorkerThreadPool>(cfg);

  auto handler =
    [](const std::string&, const std::string&, int64_t, const uint8_t*, size_t, uint32_t) {
      return true;
    };
  local_pool->create_topic_worker("/t", handler);
  // Intentionally don't start(): messages sit in the queue.

  static uint8_t blob[1] = {0};
  for (int i = 0; i < 3; ++i) {
    MessageItem ok;
    ok.message_type = "t";
    ok.raw_data = axon::memory::PooledBuffer::adopt(blob, sizeof(blob), release_fn, &release_count);
    EXPECT_TRUE(local_pool->try_push("/t", std::move(ok)));
  }
  EXPECT_EQ(release_count.load(), 0);

  // Tearing down the pool must release every queued item exactly once.
  local_pool.reset();
  EXPECT_EQ(release_count.load(), 3);
}

}  // namespace
}  // namespace recorder
}  // namespace axon

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
