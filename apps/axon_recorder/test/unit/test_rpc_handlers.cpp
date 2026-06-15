// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

/**
 * Unit tests for RPC Handlers
 */

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include <atomic>
#include <chrono>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "../../src/config/task_config.hpp"
#include "../../src/http/rpc_handlers.hpp"

using namespace axon::recorder;

// ============================================================================
// Test Fixtures
// ============================================================================

class RpcHandlersTest : public ::testing::Test {
protected:
  RpcCallbacks create_mock_callbacks() {
    RpcCallbacks callbacks;

    // Set up state callback
    callbacks.get_state = [this]() -> std::string {
      return current_state_;
    };

    // Set up stats callback
    callbacks.get_stats = [this]() -> nlohmann::json {
      return test_stats_;
    };

    // Set up task config callback
    callbacks.get_task_config = [this]() -> const TaskConfig* {
      return current_config_.has_value() ? &current_config_.value() : nullptr;
    };

    callbacks.get_last_error = [this]() -> std::string {
      return last_error_;
    };

    return callbacks;
  }

  void SetUp() override {
    current_state_ = "idle";
    test_stats_ = {{"messages_received", 1000}, {"messages_written", 995}, {"messages_dropped", 5}};
    begin_recording_called = false;
    finish_recording_called = false;
    pause_recording_called = false;
    resume_recording_called = false;
    cancel_recording_called = false;
    clear_config_called = false;
    quit_called = false;
    last_task_id.clear();
    last_error_.clear();
  }

  std::string current_state_;
  nlohmann::json test_stats_;
  std::optional<TaskConfig> current_config_;
  std::string last_error_;

  // Track callback invocations
  std::atomic<bool> begin_recording_called;
  std::atomic<bool> finish_recording_called;
  std::atomic<bool> pause_recording_called;
  std::atomic<bool> resume_recording_called;
  std::atomic<bool> cancel_recording_called;
  std::atomic<bool> clear_config_called;
  std::atomic<bool> quit_called;
  std::string last_task_id;
};

// ============================================================================
// handle_rpc_begin Tests
// ============================================================================

TEST_F(RpcHandlersTest, BeginSuccess) {
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.begin_recording = [&](const std::string& task_id) -> bool {
    begin_recording_called = true;
    last_task_id = task_id;
    current_state_ = "recording";
    return true;
  };

  nlohmann::json params;
  params["task_id"] = "test_task_123";

  RpcResponse response = handle_rpc_begin(callbacks, params);

  EXPECT_TRUE(response.success);
  EXPECT_EQ("Recording started successfully", response.message);
  EXPECT_EQ("recording", response.data["state"]);
  EXPECT_EQ("test_task_123", response.data["task_id"]);
  EXPECT_TRUE(begin_recording_called);
  EXPECT_EQ("test_task_123", last_task_id);
}

TEST_F(RpcHandlersTest, BeginMissingTaskId) {
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.begin_recording = [&](const std::string&) -> bool {
    return true;
  };

  nlohmann::json params;

  RpcResponse response = handle_rpc_begin(callbacks, params);

  EXPECT_FALSE(response.success);
  EXPECT_EQ("Missing required parameter: task_id", response.message);
  EXPECT_EQ("idle", response.data["state"]);
  EXPECT_FALSE(begin_recording_called);
}

TEST_F(RpcHandlersTest, BeginInvalidTaskIdType) {
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.begin_recording = [&](const std::string&) -> bool {
    return true;
  };

  nlohmann::json params;
  params["task_id"] = 12345;  // Number instead of string

  RpcResponse response = handle_rpc_begin(callbacks, params);

  EXPECT_FALSE(response.success);
  EXPECT_EQ("task_id must be a string", response.message);
  EXPECT_FALSE(begin_recording_called);
}

TEST_F(RpcHandlersTest, BeginCallbackNotRegistered) {
  RpcCallbacks callbacks = create_mock_callbacks();
  // Don't set begin_recording callback

  nlohmann::json params;
  params["task_id"] = "test_task_123";

  RpcResponse response = handle_rpc_begin(callbacks, params);

  EXPECT_FALSE(response.success);
  EXPECT_EQ("Begin recording callback not registered", response.message);
}

TEST_F(RpcHandlersTest, BeginCallbackFails) {
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.begin_recording = [&](const std::string& task_id) -> bool {
    begin_recording_called = true;
    last_task_id = task_id;
    return false;  // Simulate failure
  };

  nlohmann::json params;
  params["task_id"] = "test_task_123";

  RpcResponse response = handle_rpc_begin(callbacks, params);

  EXPECT_FALSE(response.success);
  EXPECT_EQ("Failed to start recording", response.message);
  EXPECT_EQ("idle", response.data["state"]);
  EXPECT_TRUE(begin_recording_called);
}

// ============================================================================
// handle_rpc_finish Tests
// ============================================================================

TEST_F(RpcHandlersTest, FinishSuccess) {
  current_state_ = "recording";
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.finish_recording = [&](const std::string& task_id) -> bool {
    finish_recording_called = true;
    last_task_id = task_id;
    current_state_ = "idle";
    return true;
  };

  nlohmann::json params;
  params["task_id"] = "test_task_123";

  RpcResponse response = handle_rpc_finish(callbacks, params);

  EXPECT_TRUE(response.success);
  EXPECT_EQ("Recording finished successfully", response.message);
  EXPECT_EQ("idle", response.data["state"]);
  EXPECT_EQ("test_task_123", response.data["task_id"]);
  EXPECT_TRUE(finish_recording_called);
}

TEST_F(RpcHandlersTest, FinishMissingTaskId) {
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.finish_recording = [&](const std::string&) -> bool {
    return true;
  };

  nlohmann::json params;

  RpcResponse response = handle_rpc_finish(callbacks, params);

  EXPECT_FALSE(response.success);
  EXPECT_EQ("Missing required parameter: task_id", response.message);
  EXPECT_FALSE(finish_recording_called);
}

TEST_F(RpcHandlersTest, FinishInvalidTaskIdType) {
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.finish_recording = [&](const std::string&) -> bool {
    return true;
  };

  nlohmann::json params;
  params["task_id"] = 12345;

  RpcResponse response = handle_rpc_finish(callbacks, params);

  EXPECT_FALSE(response.success);
  EXPECT_EQ("task_id must be a string", response.message);
  EXPECT_FALSE(finish_recording_called);
}

// ============================================================================
// handle_rpc_pause Tests
// ============================================================================

TEST_F(RpcHandlersTest, PauseSuccess) {
  current_state_ = "recording";
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.pause_recording = [&]() -> bool {
    pause_recording_called = true;
    current_state_ = "paused";
    return true;
  };

  nlohmann::json params;

  RpcResponse response = handle_rpc_pause(callbacks, params);

  EXPECT_TRUE(response.success);
  EXPECT_EQ("Recording paused successfully", response.message);
  EXPECT_EQ("paused", response.data["state"]);
  EXPECT_TRUE(pause_recording_called);
}

TEST_F(RpcHandlersTest, PauseCallbackFails) {
  current_state_ = "recording";
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.pause_recording = [&]() -> bool {
    pause_recording_called = true;
    return false;
  };

  nlohmann::json params;

  RpcResponse response = handle_rpc_pause(callbacks, params);

  EXPECT_FALSE(response.success);
  EXPECT_EQ("Failed to pause recording", response.message);
  EXPECT_EQ("recording", response.data["state"]);
}

TEST_F(RpcHandlersTest, PauseCallbackNotRegistered) {
  RpcCallbacks callbacks = create_mock_callbacks();
  // Don't set pause_recording callback

  nlohmann::json params;

  RpcResponse response = handle_rpc_pause(callbacks, params);

  EXPECT_FALSE(response.success);
  EXPECT_EQ("Pause recording callback not registered", response.message);
}

// ============================================================================
// handle_rpc_resume Tests
// ============================================================================

TEST_F(RpcHandlersTest, ResumeSuccess) {
  current_state_ = "paused";
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.resume_recording = [&]() -> bool {
    resume_recording_called = true;
    current_state_ = "recording";
    return true;
  };

  nlohmann::json params;

  RpcResponse response = handle_rpc_resume(callbacks, params);

  EXPECT_TRUE(response.success);
  EXPECT_EQ("Recording resumed successfully", response.message);
  EXPECT_EQ("recording", response.data["state"]);
  EXPECT_TRUE(resume_recording_called);
}

TEST_F(RpcHandlersTest, ResumeCallbackFails) {
  current_state_ = "paused";
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.resume_recording = [&]() -> bool {
    resume_recording_called = true;
    return false;
  };

  nlohmann::json params;

  RpcResponse response = handle_rpc_resume(callbacks, params);

  EXPECT_FALSE(response.success);
  EXPECT_EQ("Failed to resume recording", response.message);
}

// ============================================================================
// handle_rpc_cancel Tests
// ============================================================================

TEST_F(RpcHandlersTest, CancelSuccess) {
  current_state_ = "recording";
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.cancel_recording = [&]() -> bool {
    cancel_recording_called = true;
    current_state_ = "idle";
    return true;
  };

  nlohmann::json params;

  RpcResponse response = handle_rpc_cancel(callbacks, params);

  EXPECT_TRUE(response.success);
  EXPECT_EQ("Recording cancelled successfully", response.message);
  EXPECT_EQ("idle", response.data["state"]);
  EXPECT_TRUE(cancel_recording_called);
}

TEST_F(RpcHandlersTest, CancelCallbackFails) {
  current_state_ = "recording";
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.cancel_recording = [&]() -> bool {
    cancel_recording_called = true;
    return false;
  };

  nlohmann::json params;

  RpcResponse response = handle_rpc_cancel(callbacks, params);

  EXPECT_FALSE(response.success);
  EXPECT_EQ("Failed to cancel recording", response.message);
}

// ============================================================================
// handle_rpc_clear Tests
// ============================================================================

TEST_F(RpcHandlersTest, ClearSuccess) {
  current_state_ = "ready";
  current_config_ = TaskConfig{};
  current_config_->task_id = "test_task";
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.clear_config = [&]() -> bool {
    clear_config_called = true;
    current_config_.reset();
    current_state_ = "idle";
    return true;
  };

  nlohmann::json params;

  RpcResponse response = handle_rpc_clear(callbacks, params);

  EXPECT_TRUE(response.success);
  EXPECT_EQ("Configuration cleared successfully", response.message);
  EXPECT_EQ("idle", response.data["state"]);
  EXPECT_TRUE(clear_config_called);
}

// ============================================================================
// handle_rpc_config Tests
// ============================================================================

TEST_F(RpcHandlersTest, ConfigSuccess) {
  current_state_ = "idle";
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.set_config = [&](const std::string& task_id, const nlohmann::json& config) -> bool {
    current_config_ = TaskConfig{};
    current_config_->task_id = task_id;
    current_config_->device_id = config.value("device_id", "");
    current_config_->topics = config.value("topics", std::vector<std::string>{});
    current_state_ = "ready";
    return true;
  };

  nlohmann::json params;
  params["task_config"] = {
    {"task_id", "new_task_123"},
    {"device_id", "robot_01"},
    {"topics", {"/camera/image", "/lidar/scan"}}
  };

  RpcResponse response = handle_rpc_config(callbacks, params);

  EXPECT_TRUE(response.success);
  EXPECT_EQ("Task configuration set successfully", response.message);
  EXPECT_EQ("ready", response.data["state"]);
  EXPECT_EQ("new_task_123", response.data["task_id"]);
}

TEST_F(RpcHandlersTest, ConfigAcceptsTopicQos) {
  current_state_ = "idle";
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.set_config = [&](const std::string& task_id, const nlohmann::json& config) -> bool {
    EXPECT_EQ(task_id, "new_task_123");
    if (!config["topics"][0].is_object()) {
      return false;
    }
    EXPECT_EQ(config["topics"][0]["name"], "/camera/image");
    EXPECT_EQ(config["topics"][0]["qos"]["depth"], 32);
    EXPECT_EQ(config["topic_qos"][0]["name"], "/lidar/scan");
    EXPECT_EQ(config["topic_qos"][0]["qos"]["mode"], "auto");
    EXPECT_EQ(config["topic_qos"][0]["qos"]["reliability"], "auto");
    current_state_ = "ready";
    return true;
  };

  nlohmann::json params;
  nlohmann::json topics = nlohmann::json::array();
  topics.push_back(
    {{"name", "/camera/image"},
     {"qos", {{"depth", 32}, {"reliability", ""}, {"durability", ""}, {"history", ""}}}}
  );
  nlohmann::json topic_qos = nlohmann::json::array();
  topic_qos.push_back(
    {{"name", "/lidar/scan"}, {"qos", {{"mode", "auto"}, {"reliability", "auto"}}}}
  );
  params["task_config"] = {
    {"task_id", "new_task_123"},
    {"device_id", "robot_01"},
    {"topics", topics},
    {"topic_qos", topic_qos}
  };

  RpcResponse response = handle_rpc_config(callbacks, params);

  EXPECT_TRUE(response.success);
  EXPECT_EQ("Task configuration set successfully", response.message);
}

TEST_F(RpcHandlersTest, ConfigMissingTaskConfig) {
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.set_config = [&](const std::string&, const nlohmann::json&) -> bool {
    return true;
  };

  nlohmann::json params;

  RpcResponse response = handle_rpc_config(callbacks, params);

  EXPECT_FALSE(response.success);
  EXPECT_EQ("Missing 'task_config' in request parameters", response.message);
}

TEST_F(RpcHandlersTest, ConfigInvalidTaskIdType) {
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.set_config = [&](const std::string&, const nlohmann::json&) -> bool {
    return true;
  };

  nlohmann::json params;
  params["task_config"] = {
    {"task_id", 12345}  // Number instead of string
  };

  RpcResponse response = handle_rpc_config(callbacks, params);

  EXPECT_FALSE(response.success);
  EXPECT_EQ("Task configuration validation failed", response.message);
  ASSERT_TRUE(response.data.contains("validation_errors"));
  EXPECT_EQ("task_id", response.data["validation_errors"][0]["field"]);
  EXPECT_EQ("invalid_type", response.data["validation_errors"][0]["code"]);
}

TEST_F(RpcHandlersTest, ConfigCallbackFails) {
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.set_config = [&](const std::string&, const nlohmann::json&) -> bool {
    return false;
  };

  nlohmann::json params;
  params["task_config"] = {{"task_id", "new_task_123"}, {"device_id", "robot_01"}};

  RpcResponse response = handle_rpc_config(callbacks, params);

  EXPECT_FALSE(response.success);
  EXPECT_EQ("Failed to set task configuration", response.message);
}

TEST_F(RpcHandlersTest, ConfigParseException) {
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.set_config = [&](const std::string&, const nlohmann::json&) -> bool {
    throw std::runtime_error("Parse error");
  };

  nlohmann::json params;
  params["task_config"] = {{"task_id", "new_task_123"}, {"device_id", "robot_01"}};

  RpcResponse response = handle_rpc_config(callbacks, params);

  EXPECT_FALSE(response.success);
  EXPECT_TRUE(response.message.find("Failed to parse task config") != std::string::npos);
}

TEST_F(RpcHandlersTest, ConfigMissingDeviceIdReturnsFieldError) {
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.set_config = [&](const std::string&, const nlohmann::json&) -> bool {
    return true;
  };

  nlohmann::json params;
  params["task_config"] = {{"task_id", "new_task_123"}};

  RpcResponse response = handle_rpc_config(callbacks, params);

  EXPECT_FALSE(response.success);
  EXPECT_EQ("Task configuration validation failed", response.message);
  ASSERT_TRUE(response.data.contains("validation_errors"));
  bool saw_device_error = false;
  for (const auto& error : response.data["validation_errors"]) {
    if (error["field"] == "device_id" && error["code"] == "missing_required") {
      saw_device_error = true;
    }
  }
  EXPECT_TRUE(saw_device_error);
}

// ============================================================================
// handle_rpc_quit Tests
// ============================================================================

TEST_F(RpcHandlersTest, QuitSuccess) {
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.quit = [&]() -> void {
    quit_called = true;
  };

  nlohmann::json params;

  RpcResponse response = handle_rpc_quit(callbacks, params);

  EXPECT_TRUE(response.success);
  EXPECT_EQ("Program quitting. Recording stopped and data saved.", response.message);
  EXPECT_EQ("idle", response.data["state"]);
  EXPECT_TRUE(quit_called);
}

TEST_F(RpcHandlersTest, QuitWithoutCallback) {
  RpcCallbacks callbacks = create_mock_callbacks();
  // Don't set quit callback

  nlohmann::json params;

  // Should not crash, just succeed without calling anything
  RpcResponse response = handle_rpc_quit(callbacks, params);

  EXPECT_TRUE(response.success);
}

// ============================================================================
// handle_rpc_get_state Tests
// ============================================================================

TEST_F(RpcHandlersTest, GetStateSuccess) {
  current_state_ = "recording";
  current_config_ = TaskConfig{};
  current_config_->task_id = "test_task_123";
  current_config_->device_id = "robot_01";
  current_config_->scene = "warehouse";
  current_config_->topics = {"/camera/image", "/lidar/scan"};
  TopicQosConfig topic_qos;
  topic_qos.topic_name = "/lidar/scan";
  topic_qos.qos.mode = "auto";
  topic_qos.qos.auto_mode = true;
  topic_qos.qos.depth = 64;
  topic_qos.qos.reliability = "best_effort";
  current_config_->topic_qos.push_back(topic_qos);

  RpcCallbacks callbacks = create_mock_callbacks();

  nlohmann::json params;

  RpcResponse response = handle_rpc_get_state(callbacks, params);

  EXPECT_TRUE(response.success);
  EXPECT_EQ("State retrieved successfully", response.message);
  EXPECT_EQ("recording", response.data["state"]);
  EXPECT_EQ("test_task_123", response.data["task_config"]["task_id"]);
  EXPECT_EQ("robot_01", response.data["task_config"]["device_id"]);
  EXPECT_EQ("warehouse", response.data["task_config"]["scene"]);
  EXPECT_EQ("/lidar/scan", response.data["task_config"]["topic_qos"][0]["name"]);
  EXPECT_EQ("auto", response.data["task_config"]["topic_qos"][0]["qos"]["mode"]);
  EXPECT_EQ(64, response.data["task_config"]["topic_qos"][0]["qos"]["depth"]);
  EXPECT_TRUE(response.data.contains("version"));
}

TEST_F(RpcHandlersTest, GetStateNoConfig) {
  current_state_ = "idle";
  current_config_.reset();

  RpcCallbacks callbacks = create_mock_callbacks();

  nlohmann::json params;

  RpcResponse response = handle_rpc_get_state(callbacks, params);

  EXPECT_TRUE(response.success);
  EXPECT_EQ("idle", response.data["state"]);
  EXPECT_FALSE(response.data.contains("task_config"));
}

TEST_F(RpcHandlersTest, GetStateWithStatsRunning) {
  current_state_ = "recording";
  test_stats_ = {{"messages_written", 1000}, {"messages_received", 1000}};

  RpcCallbacks callbacks = create_mock_callbacks();

  nlohmann::json params;

  RpcResponse response = handle_rpc_get_state(callbacks, params);

  EXPECT_TRUE(response.success);
  EXPECT_TRUE(response.data["running"]);
}

TEST_F(RpcHandlersTest, GetStateNotRunning) {
  current_state_ = "ready";
  test_stats_ = {{"messages_written", 0}, {"messages_received", 0}};

  RpcCallbacks callbacks = create_mock_callbacks();

  nlohmann::json params;

  RpcResponse response = handle_rpc_get_state(callbacks, params);

  EXPECT_TRUE(response.success);
  EXPECT_FALSE(response.data["running"]);
}

TEST_F(RpcHandlersTest, GetStateStatsException) {
  current_state_ = "ready";
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.get_stats = [&]() -> nlohmann::json {
    throw std::runtime_error("Stats error");
  };

  nlohmann::json params;

  RpcResponse response = handle_rpc_get_state(callbacks, params);

  EXPECT_TRUE(response.success);
  EXPECT_FALSE(response.data["running"]);
}

// ============================================================================
// handle_rpc_get_stats Tests
// ============================================================================

TEST_F(RpcHandlersTest, GetStatsSuccess) {
  test_stats_ = {
    {"messages_received", 5000},
    {"messages_written", 4950},
    {"messages_dropped", 50},
    {"bytes_written", 1024000},
    {"disk_usage", {{"state", "normal"}, {"total_used_bytes", 1024}}}
  };

  RpcCallbacks callbacks = create_mock_callbacks();

  nlohmann::json params;

  RpcResponse response = handle_rpc_get_stats(callbacks, params);

  EXPECT_TRUE(response.success);
  EXPECT_EQ("Statistics retrieved successfully", response.message);
  EXPECT_EQ(5000, response.data["messages_received"]);
  EXPECT_EQ(4950, response.data["messages_written"]);
  EXPECT_EQ(50, response.data["messages_dropped"]);
  EXPECT_EQ(1024000, response.data["bytes_written"]);
}

TEST_F(RpcHandlersTest, GetStatusReturnsStatsSnapshotWithDiskUsage) {
  test_stats_ = {
    {"state", "recording"},
    {"messages_written", 99},
    {"disk_usage", {{"state", "warn"}, {"total_used_bytes", 4096}}}
  };

  RpcCallbacks callbacks = create_mock_callbacks();

  RpcResponse response = handle_rpc_get_status(callbacks, nlohmann::json::object());

  EXPECT_TRUE(response.success);
  EXPECT_EQ("Status retrieved successfully", response.message);
  EXPECT_EQ("recording", response.data["state"]);
  EXPECT_EQ("warn", response.data["disk_usage"]["state"]);
  EXPECT_EQ(4096, response.data["disk_usage"]["total_used_bytes"]);
}

TEST_F(RpcHandlersTest, GetStatsCallbackNotRegistered) {
  RpcCallbacks callbacks = create_mock_callbacks();
  // Clear the get_stats callback to simulate "not registered"
  callbacks.get_stats = nullptr;

  nlohmann::json params;

  RpcResponse response = handle_rpc_get_stats(callbacks, params);

  EXPECT_FALSE(response.success);
  EXPECT_EQ("Get stats callback not registered", response.message);
}

TEST_F(RpcHandlersTest, GetStatsCallbackException) {
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.get_stats = [&]() -> nlohmann::json {
    throw std::runtime_error("Stats collection failed");
  };

  nlohmann::json params;

  RpcResponse response = handle_rpc_get_stats(callbacks, params);

  EXPECT_FALSE(response.success);
  EXPECT_TRUE(response.message.find("Failed to get statistics") != std::string::npos);
}

// ============================================================================
// Task management and log-level RPC tests
// ============================================================================

TEST_F(RpcHandlersTest, ListTasksReturnsCurrentActiveTask) {
  current_state_ = "ready";
  current_config_ = TaskConfig{};
  current_config_->task_id = "task_001";
  current_config_->device_id = "robot_01";
  test_stats_ = {{"duration_sec", 3.5}, {"messages_written", 42}, {"bytes_written", 2048}};

  RpcCallbacks callbacks = create_mock_callbacks();
  RpcResponse response = handle_rpc_list_tasks(callbacks, nlohmann::json::object());

  EXPECT_TRUE(response.success);
  ASSERT_EQ(1, response.data["tasks"].size());
  EXPECT_EQ("task_001", response.data["tasks"][0]["task_id"]);
  EXPECT_EQ("ready", response.data["tasks"][0]["state"]);
  EXPECT_EQ(42, response.data["tasks"][0]["message_count"]);
}

TEST_F(RpcHandlersTest, ListTasksOmitsIdleCachedConfig) {
  current_state_ = "idle";
  current_config_ = TaskConfig{};
  current_config_->task_id = "stale_task";

  RpcCallbacks callbacks = create_mock_callbacks();
  RpcResponse response = handle_rpc_list_tasks(callbacks, nlohmann::json::object());

  EXPECT_TRUE(response.success);
  EXPECT_EQ(0, response.data["count"]);
  EXPECT_TRUE(response.data["tasks"].empty());
}

TEST_F(RpcHandlersTest, GetTaskStatusReturnsFoundForCurrentTask) {
  current_state_ = "recording";
  current_config_ = TaskConfig{};
  current_config_->task_id = "task_status_001";
  current_config_->device_id = "robot_01";

  RpcCallbacks callbacks = create_mock_callbacks();
  RpcResponse response = handle_rpc_get_task_status(callbacks, {{"task_id", "task_status_001"}});

  EXPECT_TRUE(response.success);
  EXPECT_TRUE(response.data["found"]);
  EXPECT_EQ("recording", response.data["task"]["state"]);
}

TEST_F(RpcHandlersTest, BatchBeginReportsPerTaskResults) {
  current_state_ = "ready";
  current_config_ = TaskConfig{};
  current_config_->task_id = "task_a";
  current_config_->device_id = "robot_01";

  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.begin_recording = [&](const std::string& task_id) -> bool {
    begin_recording_called = true;
    current_state_ = "recording";
    return task_id == "task_a";
  };

  RpcResponse response = handle_rpc_batch_begin(callbacks, {{"task_ids", {"task_a", "task_b"}}});

  EXPECT_FALSE(response.success);
  EXPECT_EQ(1, response.data["succeeded"]);
  EXPECT_EQ(1, response.data["failed"]);
  ASSERT_EQ(2, response.data["results"].size());
  EXPECT_TRUE(response.data["results"][0]["success"]);
  EXPECT_FALSE(response.data["results"][1]["success"]);
}

TEST_F(RpcHandlersTest, ListResolvedTopicsSuccess) {
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.list_resolved_topics = []() -> nlohmann::json {
    return nlohmann::json::array(
      {{{"topic", "/odom"},
        {"message_type", "nav_msgs/msg/Odometry"},
        {"source", "static"},
        {"required", false},
        {"qos", nlohmann::json::object()}}}
    );
  };

  RpcResponse response = handle_rpc_list_resolved_topics(callbacks, nlohmann::json::object());

  EXPECT_TRUE(response.success);
  EXPECT_EQ("Resolved topics retrieved successfully", response.message);
  ASSERT_EQ(response.data["resolved_topics"].size(), 1);
  EXPECT_EQ("/odom", response.data["resolved_topics"][0]["topic"]);
}

TEST_F(RpcHandlersTest, SubscribeTopicRequiresReadyState) {
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.subscribe_topic = [](const nlohmann::json&, nlohmann::json&) -> bool {
    return true;
  };

  RpcResponse response = handle_rpc_subscribe_topic(callbacks, {{"topic", "/odom"}});

  EXPECT_FALSE(response.success);
  EXPECT_EQ("subscribe_topic is only allowed in READY state", response.message);
  EXPECT_EQ("idle", response.data["state"]);
}

TEST_F(RpcHandlersTest, DynamicTopicEditsRejectRecordingAndPausedStates) {
  RpcCallbacks callbacks = create_mock_callbacks();
  bool subscribe_called = false;
  bool unsubscribe_called = false;
  callbacks.subscribe_topic = [&](const nlohmann::json&, nlohmann::json&) -> bool {
    subscribe_called = true;
    return true;
  };
  callbacks.unsubscribe_topic = [&](const nlohmann::json&, nlohmann::json&) -> bool {
    unsubscribe_called = true;
    return true;
  };

  for (const std::string state : {"recording", "paused"}) {
    current_state_ = state;

    RpcResponse subscribe = handle_rpc_subscribe_topic(
      callbacks, {{"topic", "/odom"}, {"message_type", "nav_msgs/Odometry"}}
    );
    EXPECT_FALSE(subscribe.success);
    EXPECT_EQ("subscribe_topic is only allowed in READY state", subscribe.message);
    EXPECT_EQ(state, subscribe.data["state"]);

    RpcResponse unsubscribe = handle_rpc_unsubscribe_topic(callbacks, {{"topic", "/odom"}});
    EXPECT_FALSE(unsubscribe.success);
    EXPECT_EQ("unsubscribe_topic is only allowed in READY state", unsubscribe.message);
    EXPECT_EQ(state, unsubscribe.data["state"]);
  }

  EXPECT_FALSE(subscribe_called);
  EXPECT_FALSE(unsubscribe_called);
}

TEST_F(RpcHandlersTest, SubscribeTopicValidatesParams) {
  current_state_ = "ready";
  RpcCallbacks callbacks = create_mock_callbacks();

  RpcResponse missing = handle_rpc_subscribe_topic(callbacks, nlohmann::json::object());
  EXPECT_FALSE(missing.success);
  EXPECT_EQ("Missing required parameter: topic", missing.message);

  RpcResponse bad_type =
    handle_rpc_subscribe_topic(callbacks, {{"topic", "/odom"}, {"message_type", 42}});
  EXPECT_FALSE(bad_type.success);
  EXPECT_EQ("message_type must be a string", bad_type.message);

  RpcResponse bad_qos =
    handle_rpc_subscribe_topic(callbacks, {{"topic", "/odom"}, {"qos", "best_effort"}});
  EXPECT_FALSE(bad_qos.success);
  EXPECT_EQ("qos must be an object", bad_qos.message);
}

TEST_F(RpcHandlersTest, SubscribeTopicSuccess) {
  current_state_ = "ready";
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.subscribe_topic = [](const nlohmann::json& params, nlohmann::json& result) -> bool {
    EXPECT_EQ("/camera/image_raw", params["topic"]);
    EXPECT_EQ("sensor_msgs/msg/Image", params["message_type"]);
    result["resolved_topics"] = nlohmann::json::array(
      {{{"topic", "/camera/image_raw"},
        {"message_type", "sensor_msgs/msg/Image"},
        {"source", "manual"},
        {"required", false},
        {"qos", {{"depth", 4}}}}}
    );
    return true;
  };

  RpcResponse response = handle_rpc_subscribe_topic(
    callbacks,
    {{"topic", "/camera/image_raw"},
     {"message_type", "sensor_msgs/msg/Image"},
     {"qos", {{"depth", 4}}}}
  );

  EXPECT_TRUE(response.success);
  EXPECT_EQ("Topic subscribed successfully", response.message);
  EXPECT_EQ("ready", response.data["state"]);
  ASSERT_EQ(response.data["resolved_topics"].size(), 1);
  EXPECT_EQ("manual", response.data["resolved_topics"][0]["source"]);
}

TEST_F(RpcHandlersTest, UnsubscribeTopicSuccess) {
  current_state_ = "ready";
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.unsubscribe_topic = [](const nlohmann::json& params, nlohmann::json& result) -> bool {
    EXPECT_EQ("/debug/raw_pointcloud", params["topic"]);
    result["resolved_topics"] = nlohmann::json::array();
    return true;
  };

  RpcResponse response =
    handle_rpc_unsubscribe_topic(callbacks, {{"topic", "/debug/raw_pointcloud"}});

  EXPECT_TRUE(response.success);
  EXPECT_EQ("Topic unsubscribed successfully", response.message);
  EXPECT_EQ("ready", response.data["state"]);
  EXPECT_TRUE(response.data["resolved_topics"].empty());
}

TEST_F(RpcHandlersTest, UnsubscribeTopicCallbackFailureUsesLastError) {
  current_state_ = "ready";
  last_error_ = "Topic is not in resolved topic set: /missing";
  RpcCallbacks callbacks = create_mock_callbacks();
  callbacks.unsubscribe_topic = [](const nlohmann::json&, nlohmann::json&) -> bool {
    return false;
  };

  RpcResponse response = handle_rpc_unsubscribe_topic(callbacks, {{"topic", "/missing"}});

  EXPECT_FALSE(response.success);
  EXPECT_EQ("Topic is not in resolved topic set: /missing", response.message);
  EXPECT_EQ("ready", response.data["state"]);
}

TEST_F(RpcHandlersTest, GetAndSetLogLevels) {
  RpcCallbacks callbacks = create_mock_callbacks();
  std::string console_level = "info";
  std::string file_level = "debug";
  callbacks.get_log_levels = [&]() -> nlohmann::json {
    return {{"console_level", console_level}, {"file_level", file_level}};
  };
  callbacks.set_log_levels = [&](const nlohmann::json& params, nlohmann::json& result) -> bool {
    if (params.contains("console_level")) {
      console_level = params["console_level"];
    }
    if (params.contains("file_level")) {
      file_level = params["file_level"];
    }
    result = {{"console_level", console_level}, {"file_level", file_level}};
    return true;
  };

  RpcResponse response = handle_rpc_get_log_levels(callbacks, nlohmann::json::object());
  EXPECT_TRUE(response.success);
  EXPECT_EQ("info", response.data["console_level"]);

  response =
    handle_rpc_set_log_levels(callbacks, {{"console_level", "warn"}, {"file_level", "error"}});
  EXPECT_TRUE(response.success);
  EXPECT_EQ("warn", response.data["console_level"]);
  EXPECT_EQ("error", response.data["file_level"]);
}

// ============================================================================
// RpcResponse::to_json Tests
// ============================================================================

TEST(RpcResponseToJson, SuccessWithAllFields) {
  RpcResponse response;
  response.success = true;
  response.message = "Operation successful";
  response.data = {{"key1", "value1"}, {"key2", 42}};

  nlohmann::json json = response.to_json();

  EXPECT_TRUE(json["success"]);
  EXPECT_EQ("Operation successful", json["message"]);
  EXPECT_EQ("value1", json["data"]["key1"]);
  EXPECT_EQ(42, json["data"]["key2"]);
}

TEST(RpcResponseToJson, SuccessWithNullData) {
  RpcResponse response;
  response.success = true;
  response.message = "OK";
  // data is null by default

  nlohmann::json json = response.to_json();

  EXPECT_TRUE(json["success"]);
  EXPECT_EQ("OK", json["message"]);
  EXPECT_FALSE(json.contains("data"));
}

TEST(RpcResponseToJson, ErrorWithMessage) {
  RpcResponse response;
  response.success = false;
  response.message = "Operation failed";

  nlohmann::json json = response.to_json();

  EXPECT_FALSE(json["success"]);
  EXPECT_EQ("Operation failed", json["message"]);
}
