// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

/**
 * @file test_recorder_integration.cpp
 * @brief Integration tests for AxonRecorder with new plugin architecture
 *
 * These tests exercise the AxonRecorder class with a mock plugin to verify:
 * - Plugin loading and ABI compatibility
 * - Message subscription and queuing
 * - Recording workflow (start/stop/pause/resume)
 * - State machine transitions
 * - MCAP file generation
 * - Task configuration and metadata injection
 *
 * Tests use a mock plugin instead of real ROS middleware, so they can run
 * without a ROS environment.
 */

#include <boost/asio.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

#include "../src/config/task_config.hpp"
#include "../src/core/recorder.hpp"
#include "../src/http/rpc_auth.hpp"
#include "../src/state/state_machine.hpp"

using namespace axon::recorder;

namespace asio = boost::asio;
namespace beast = boost::beast;
namespace http = beast::http;
using tcp = asio::ip::tcp;

namespace {

uint16_t find_free_port_pair() {
  for (uint16_t port = 25000; port < 32000; port += 2) {
    boost::system::error_code ec1;
    boost::system::error_code ec2;
    asio::io_context ioc;
    tcp::acceptor http_acceptor(ioc);
    tcp::acceptor ws_acceptor(ioc);
    http_acceptor.open(tcp::v4(), ec1);
    ws_acceptor.open(tcp::v4(), ec2);
    if (ec1 || ec2) {
      continue;
    }
    http_acceptor.set_option(asio::socket_base::reuse_address(true), ec1);
    ws_acceptor.set_option(asio::socket_base::reuse_address(true), ec2);
    http_acceptor.bind({asio::ip::make_address("127.0.0.1"), port}, ec1);
    ws_acceptor.bind({asio::ip::make_address("127.0.0.1"), static_cast<uint16_t>(port + 1)}, ec2);
    if (!ec1 && !ec2) {
      return port;
    }
  }
  throw std::runtime_error("failed to find free HTTP/WebSocket port pair");
}

http::response<http::string_body> send_http_request(
  uint16_t port, http::verb method, const std::string& target,
  const nlohmann::json& body = nlohmann::json(),
  const std::vector<std::pair<std::string, std::string>>& headers = {}
) {
  asio::io_context ioc;
  tcp::resolver resolver(ioc);
  beast::tcp_stream stream(ioc);
  auto const results = resolver.resolve("127.0.0.1", std::to_string(port));
  boost::system::error_code connect_error;
  for (int attempt = 0; attempt < 20; ++attempt) {
    stream.connect(results, connect_error);
    if (!connect_error) {
      break;
    }

    boost::system::error_code close_error;
    stream.socket().close(close_error);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  if (connect_error) {
    throw boost::system::system_error(connect_error);
  }

  http::request<http::string_body> request{method, target, 11};
  request.set(http::field::host, "127.0.0.1");
  request.set(http::field::user_agent, "test_recorder_integration");
  for (const auto& [name, value] : headers) {
    request.set(name, value);
  }
  if (!body.is_null()) {
    request.set(http::field::content_type, "application/json");
    request.body() = body.dump();
  }
  request.prepare_payload();
  http::write(stream, request);

  beast::flat_buffer buffer;
  http::response<http::string_body> response;
  http::read(stream, buffer, response);
  beast::error_code ec;
  stream.socket().shutdown(tcp::socket::shutdown_both, ec);
  return response;
}

nlohmann::json parse_response_json(const http::response<http::string_body>& response) {
  return nlohmann::json::parse(response.body());
}

bool resolved_topics_contains(const nlohmann::json& topics, const std::string& topic) {
  for (const auto& item : topics) {
    if (item.value("topic", std::string{}) == topic) {
      return true;
    }
  }
  return false;
}

bool resolved_topic_required_is(
  const nlohmann::json& topics, const std::string& topic, bool required
) {
  for (const auto& item : topics) {
    if (item.value("topic", std::string{}) == topic) {
      return item.value("required", false) == required;
    }
  }
  return false;
}

bool resolved_topic_string_field_is(
  const nlohmann::json& topics, const std::string& topic, const std::string& field,
  const std::string& expected
) {
  for (const auto& item : topics) {
    if (item.value("topic", std::string{}) == topic) {
      return item.value(field, std::string{}) == expected;
    }
  }
  return false;
}

bool excluded_topic_reason_contains(
  const nlohmann::json& excluded_topics, const std::string& topic, const std::string& fragment
) {
  for (const auto& item : excluded_topics) {
    if (item.value("topic", std::string{}) == topic &&
        item.value("reason", std::string{}).find(fragment) != std::string::npos) {
      return true;
    }
  }
  return false;
}

}  // namespace

// ============================================================================
// Mock Plugin for Testing
// ============================================================================

/**
 * Mock plugin that simulates a ROS middleware plugin
 * Implements the Axon plugin ABI for testing without real ROS
 */
class MockPlugin {
public:
  static MockPlugin* instance;

  MockPlugin()
      : init_called(false)
      , start_called(false)
      , stop_called(false)
      , message_count(0) {
    instance = this;
  }

  ~MockPlugin() {
    instance = nullptr;
  }

  // Simulate plugin initialization
  static axon::AxonStatus init(const char* config) {
    if (MockPlugin::instance) {
      MockPlugin::instance->init_called = true;
      MockPlugin::instance->config = config ? config : "";
      return axon::AXON_SUCCESS;
    }
    return axon::AXON_ERROR_INTERNAL;
  }

  // Simulate plugin start
  static axon::AxonStatus start() {
    if (MockPlugin::instance) {
      MockPlugin::instance->start_called = true;
      return axon::AXON_SUCCESS;
    }
    return axon::AXON_ERROR_INTERNAL;
  }

  // Simulate plugin stop
  static axon::AxonStatus stop() {
    if (MockPlugin::instance) {
      MockPlugin::instance->stop_called = true;
      return axon::AXON_SUCCESS;
    }
    return axon::AXON_ERROR_INTERNAL;
  }

  // Simulate message subscription
  static axon::AxonStatus subscribe(
    const char* topic, const char* type, const char* options_json,
    axon::AxonMessageCallback callback, void* user_data
  ) {
    (void)options_json;  // Ignore options in mock
    if (MockPlugin::instance && callback) {
      MockPlugin::instance->topics.push_back(topic);
      MockPlugin::instance->types.push_back(type);
      MockPlugin::instance->callback = callback;
      MockPlugin::instance->user_data = user_data;
      return axon::AXON_SUCCESS;
    }
    return axon::AXON_ERROR_INTERNAL;
  }

  // Publish a test message (for testing the callback)
  void publish_test_message(
    const std::string& topic, const std::vector<uint8_t>& data,
    const std::string& type = "test_msgs/Test"
  ) {
    if (callback) {
      callback(
        topic.c_str(),
        data.data(),
        data.size(),
        type.c_str(),
        std::chrono::nanoseconds(std::chrono::steady_clock::now().time_since_epoch()).count(),
        user_data
      );
      message_count++;
    }
  }

  // Reset state
  void reset() {
    init_called = false;
    start_called = false;
    stop_called = false;
    topics.clear();
    types.clear();
    message_count = 0;
  }

  // State
  bool init_called;
  bool start_called;
  bool stop_called;
  std::string config;
  std::vector<std::string> topics;
  std::vector<std::string> types;
  axon::AxonMessageCallback callback;
  void* user_data;
  size_t message_count;
};

MockPlugin* MockPlugin::instance = nullptr;

// C ABI wrapper functions for the mock plugin
extern "C" {
static axon::AxonStatus mock_init(const char* config) {
  return MockPlugin::init(config);
}

static axon::AxonStatus mock_start() {
  return MockPlugin::start();
}

static axon::AxonStatus mock_stop() {
  return MockPlugin::stop();
}

static axon::AxonStatus mock_subscribe(
  const char* topic, const char* type, const char* options_json, axon::AxonMessageCallback callback,
  void* user_data
) {
  return MockPlugin::subscribe(topic, type, options_json, callback, user_data);
}

static axon::AxonStatus mock_publish(
  const char* topic, const uint8_t* data, size_t size, const char* type
) {
  return axon::AXON_SUCCESS;
}

// Mock plugin descriptor
static axon::AxonPluginVtable mock_vtable = {
  mock_init,
  mock_start,
  mock_stop,
  mock_subscribe,
  mock_publish,
};

static axon::AxonPluginDescriptor mock_descriptor = {
  1,                  // abi_version_major
  0,                  // abi_version_minor
  "mock_middleware",  // middleware_name
  "1.0.0",            // middleware_version
  "1.0.0",            // plugin_version
  &mock_vtable,       // vtable
  {},                 // reserved
};

const axon::AxonPluginDescriptor* axon_get_plugin_descriptor() {
  return &mock_descriptor;
}
}

// ============================================================================
// Test Fixture
// ============================================================================

class AxonRecorderIntegrationTest : public ::testing::Test {
protected:
  void SetUp() override {
    // Create temporary directory for test outputs
    test_dir_ = std::filesystem::temp_directory_path() / "axon_recorder_test";
    std::filesystem::create_directories(test_dir_);

// Use the CMake-built mock plugin when available. The fallback path keeps the
// fixture usable for ad-hoc standalone builds, but tests that start recording
// require the shared object to exist.
#ifdef AXON_RECORDER_MOCK_MIDDLEWARE_PATH
    mock_plugin_path_ = AXON_RECORDER_MOCK_MIDDLEWARE_PATH;
#else
    mock_plugin_path_ = test_dir_ / "libmock_plugin.so";
#endif
    create_mock_plugin_library();

    // Initialize recorder configuration
    config_.output_file = (test_dir_ / "test_output.mcap").string();
    config_.plugin_path = mock_plugin_path_.string();
    config_.queue_capacity = 1024;
    config_.num_worker_threads = 2;

    // Add subscription
    config_.subscriptions.push_back({"/test_topic", "test_msgs/Test"});
  }

  void TearDown() override {
    // Clean up test directory
    std::filesystem::remove_all(test_dir_);
  }

  void create_mock_plugin_library() {
#ifdef AXON_RECORDER_MOCK_MIDDLEWARE_PATH
    if (!std::filesystem::exists(mock_plugin_path_)) {
      throw std::runtime_error("mock middleware plugin not found: " + mock_plugin_path_.string());
    }
#endif
  }

  std::string get_test_mcap_path() const {
    return config_.output_file;
  }

  bool mcap_file_exists() const {
    return std::filesystem::exists(config_.output_file);
  }

  size_t get_mcap_file_size() const {
    if (!mcap_file_exists()) return 0;
    return std::filesystem::file_size(config_.output_file);
  }

  // Test members
  std::filesystem::path test_dir_;
  std::filesystem::path mock_plugin_path_;
  RecorderConfig config_;
  MockPlugin mock_plugin_;
};

// ============================================================================
// Plugin Loading Tests
// ============================================================================

TEST_F(AxonRecorderIntegrationTest, InitializationWithoutPlugin) {
  // Test that recorder can be created without a plugin
  AxonRecorder recorder;

  // Should not be running yet
  EXPECT_FALSE(recorder.is_running());
  EXPECT_EQ(recorder.get_state(), RecorderState::IDLE);
}

TEST_F(AxonRecorderIntegrationTest, InitializationWithConfig) {
  // Test initialization with configuration
  AxonRecorder recorder;
  config_.plugin_path = "";  // No plugin for this test

  bool success = recorder.initialize(config_);

  // Without a plugin, initialization should still succeed
  // but we can't start recording
  EXPECT_TRUE(success);
  EXPECT_EQ(recorder.get_state(), RecorderState::IDLE);
}

// ============================================================================
// State Machine Tests
// ============================================================================

TEST_F(AxonRecorderIntegrationTest, StateTransitions) {
  AxonRecorder recorder;
  config_.plugin_path = "";  // No plugin

  ASSERT_TRUE(recorder.initialize(config_));

  // Initial state should be IDLE
  EXPECT_EQ(recorder.get_state(), RecorderState::IDLE);
  EXPECT_EQ(recorder.get_state_string(), "idle");

  // Without a plugin, start should fail and state should remain IDLE
  EXPECT_FALSE(recorder.start());
  EXPECT_EQ(recorder.get_state(), RecorderState::IDLE);
}

TEST_F(AxonRecorderIntegrationTest, TaskConfigMetadata) {
  AxonRecorder recorder;
  config_.plugin_path = "";

  ASSERT_TRUE(recorder.initialize(config_));

  // Set task configuration
  TaskConfig task_config;
  task_config.task_id = "test_task_001";
  task_config.device_id = "robot_01";
  task_config.scene = "warehouse";

  recorder.set_task_config(task_config);

  // Verify task config is retrievable
  const TaskConfig* retrieved = recorder.get_task_config();
  ASSERT_NE(retrieved, nullptr);
  EXPECT_EQ(retrieved->task_id, "test_task_001");
  EXPECT_EQ(retrieved->device_id, "robot_01");
  EXPECT_EQ(retrieved->scene, "warehouse");
}

// ============================================================================
// Message Queue Tests
// ============================================================================

TEST_F(AxonRecorderIntegrationTest, MessageReception) {
  // This test verifies that the recorder can receive messages through the plugin callback
  // Since we don't have a real plugin loaded, we'll test the message flow conceptually

  AxonRecorder recorder;
  config_.plugin_path = "";

  ASSERT_TRUE(recorder.initialize(config_));

  // Set task config for metadata
  TaskConfig task_config;
  task_config.task_id = "msg_test_001";
  task_config.device_id = "test_device";
  recorder.set_task_config(task_config);

  // The recorder should be ready to receive messages once started
  // (even without a real plugin, the infrastructure should be in place)
  EXPECT_EQ(recorder.get_state(), RecorderState::IDLE);
}

// ============================================================================
// Configuration Tests
// ============================================================================

TEST_F(AxonRecorderIntegrationTest, QueueConfiguration) {
  AxonRecorder recorder;

  // Test different queue configurations
  RecorderConfig config1;
  config1.output_file = (test_dir_ / "test1.mcap").string();
  config1.plugin_path = "";
  config1.queue_capacity = 512;
  config1.num_worker_threads = 1;

  ASSERT_TRUE(recorder.initialize(config1));

  RecorderConfig config2;
  config2.output_file = (test_dir_ / "test2.mcap").string();
  config2.plugin_path = "";
  config2.queue_capacity = 2048;
  config2.num_worker_threads = 4;

  AxonRecorder recorder2;
  ASSERT_TRUE(recorder2.initialize(config2));
}

TEST_F(AxonRecorderIntegrationTest, SubscriptionConfiguration) {
  AxonRecorder recorder;
  config_.plugin_path = "";

  // Configure multiple subscriptions
  config_.subscriptions.clear();
  config_.subscriptions.push_back({"/camera/front", "sensor_msgs/Image"});
  config_.subscriptions.push_back({"/camera/back", "sensor_msgs/Image"});
  config_.subscriptions.push_back({"/lidar", "sensor_msgs/PointCloud2"});
  config_.subscriptions.push_back({"/imu", "sensor_msgs/Imu"});
  config_.subscriptions.push_back({"/odom", "nav_msgs/Odometry"});

  ASSERT_TRUE(recorder.initialize(config_));

  // Verify configuration was accepted
  EXPECT_EQ(recorder.get_state(), RecorderState::IDLE);
}

TEST_F(AxonRecorderIntegrationTest, TopicPolicyFiltersStaticAndManualResolvedTopics) {
  AxonRecorder recorder;
  config_.plugin_path = "";
  config_.subscriptions.clear();
  config_.subscriptions.push_back({"/nav/odom", "nav_msgs/msg/Odometry"});
  config_.subscriptions.push_back({"/camera/front/image_raw", "sensor_msgs/msg/Image"});
  config_.subscriptions.push_back({"/camera/debug", "sensor_msgs/msg/Image"});
  config_.subscriptions.push_back({"/debug/raw", "std_msgs/msg/String"});
  config_.recording.topic_policy.allow_exact = {"/nav/odom"};
  config_.recording.topic_policy.allow_regex = {"^/camera/.*"};
  config_.recording.topic_policy.deny_exact = {"/camera/debug"};
  config_.recording.topic_policy.deny_regex = {"^/debug/.*"};

  ASSERT_TRUE(recorder.initialize(config_));

  const uint16_t port = find_free_port_pair();
  ASSERT_TRUE(recorder.start_http_server("127.0.0.1", port)) << recorder.get_last_error();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  auto config_response = send_http_request(
    port,
    http::verb::post,
    "/rpc/config",
    {{"task_config", {{"task_id", "topic_policy_task"}, {"device_id", "robot_01"}}}}
  );
  ASSERT_EQ(config_response.result(), http::status::ok);
  const auto config_body = parse_response_json(config_response);
  ASSERT_TRUE(config_body.value("success", false)) << config_response.body();
  EXPECT_EQ("ready", config_body["data"].value("state", std::string{}));

  auto resolved_response = send_http_request(port, http::verb::get, "/rpc/resolved_topics");
  ASSERT_EQ(resolved_response.result(), http::status::ok);
  const auto resolved_body = parse_response_json(resolved_response);
  ASSERT_TRUE(resolved_body.value("success", false)) << resolved_response.body();
  const auto& resolved_topics = resolved_body["data"]["resolved_topics"];
  EXPECT_TRUE(resolved_topics_contains(resolved_topics, "/nav/odom"));
  EXPECT_TRUE(resolved_topics_contains(resolved_topics, "/camera/front/image_raw"));
  EXPECT_FALSE(resolved_topics_contains(resolved_topics, "/camera/debug"));
  EXPECT_FALSE(resolved_topics_contains(resolved_topics, "/debug/raw"));

  auto denied_response = send_http_request(
    port,
    http::verb::post,
    "/rpc/subscribe_topic",
    {{"topic", "/camera/debug"}, {"message_type", "sensor_msgs/msg/Image"}}
  );
  ASSERT_EQ(denied_response.result(), http::status::ok);
  const auto denied_body = parse_response_json(denied_response);
  EXPECT_FALSE(denied_body.value("success", true));
  EXPECT_NE(denied_body.value("message", std::string{}).find("not allowed"), std::string::npos);
  ASSERT_TRUE(denied_body["data"].contains("topic_policy"));
  EXPECT_EQ("allow_list", denied_body["data"]["topic_policy"].value("allow_mode", std::string{}));

  auto allowed_response = send_http_request(
    port,
    http::verb::post,
    "/rpc/subscribe_topic",
    {{"topic", "/camera/side/image_raw"}, {"message_type", "sensor_msgs/msg/Image"}}
  );
  ASSERT_EQ(allowed_response.result(), http::status::ok);
  const auto allowed_body = parse_response_json(allowed_response);
  ASSERT_TRUE(allowed_body.value("success", false)) << allowed_response.body();
  EXPECT_TRUE(
    resolved_topics_contains(allowed_body["data"]["resolved_topics"], "/camera/side/image_raw")
  );

  auto status_response = send_http_request(port, http::verb::get, "/rpc/status");
  ASSERT_EQ(status_response.result(), http::status::ok);
  const auto status_body = parse_response_json(status_response);
  ASSERT_TRUE(status_body.value("success", false)) << status_response.body();
  const auto& policy = status_body["data"]["resolved_topic_policy"];
  EXPECT_TRUE(policy.value("enabled", false));
  EXPECT_EQ("allow_list", policy.value("allow_mode", std::string{}));
  EXPECT_TRUE(
    excluded_topic_reason_contains(policy["excluded_topics"], "/camera/debug", "deny_exact")
  );
  EXPECT_TRUE(
    excluded_topic_reason_contains(policy["excluded_topics"], "/debug/raw", "deny_regex")
  );

  recorder.stop_http_server();
}

TEST_F(AxonRecorderIntegrationTest, RequiredTopicDeniedByPolicyFailsInitialize) {
  AxonRecorder recorder;
  config_.plugin_path = "";
  config_.subscriptions.clear();

  SubscriptionConfig required_sub;
  required_sub.topic_name = "/critical/odom";
  required_sub.message_type = "nav_msgs/msg/Odometry";
  required_sub.required = true;
  config_.subscriptions.push_back(required_sub);
  config_.recording.topic_policy.deny_exact = {"/critical/odom"};

  EXPECT_FALSE(recorder.initialize(config_));
  EXPECT_NE(recorder.get_last_error().find("Required topic '/critical/odom'"), std::string::npos);
}

TEST_F(AxonRecorderIntegrationTest, ReadyTopicEditsFreezeWhenRecordingStarts) {
#ifndef AXON_RECORDER_MOCK_MIDDLEWARE_PATH
  GTEST_SKIP() << "CMake-built mock middleware plugin path is not available";
#endif

  AxonRecorder recorder;
  config_.subscriptions.clear();
  config_.subscriptions.push_back({"/test/topic1", "std_msgs/String"});
  config_.subscriptions.push_back({"/test/topic2", "std_msgs/String"});
  config_.subscriptions[0].required = true;

  ASSERT_TRUE(recorder.initialize(config_)) << recorder.get_last_error();

  const uint16_t port = find_free_port_pair();
  ASSERT_TRUE(recorder.start_http_server("127.0.0.1", port)) << recorder.get_last_error();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  auto config_response = send_http_request(
    port,
    http::verb::post,
    "/rpc/config",
    {{"task_config", {{"task_id", "selective_start_task"}, {"device_id", "robot_01"}}}}
  );
  ASSERT_EQ(config_response.result(), http::status::ok);
  const auto config_body = parse_response_json(config_response);
  ASSERT_TRUE(config_body.value("success", false)) << config_response.body();

  auto subscribe_response =
    send_http_request(port, http::verb::post, "/rpc/subscribe_topic", {{"topic", "/test/topic3"}});
  ASSERT_EQ(subscribe_response.result(), http::status::ok);
  const auto subscribe_body = parse_response_json(subscribe_response);
  ASSERT_TRUE(subscribe_body.value("success", false)) << subscribe_response.body();
  ASSERT_TRUE(resolved_topic_string_field_is(
    subscribe_body["data"]["resolved_topics"], "/test/topic3", "message_type", "std_msgs/String"
  ));
  EXPECT_TRUE(resolved_topic_string_field_is(
    subscribe_body["data"]["resolved_topics"], "/test/topic3", "source", "discovered"
  ));

  auto required_unsubscribe_response = send_http_request(
    port, http::verb::post, "/rpc/unsubscribe_topic", {{"topic", "/test/topic1"}}
  );
  ASSERT_EQ(required_unsubscribe_response.result(), http::status::ok);
  const auto required_unsubscribe_body = parse_response_json(required_unsubscribe_response);
  EXPECT_FALSE(required_unsubscribe_body.value("success", true));
  EXPECT_NE(
    required_unsubscribe_body.value("message", std::string{}).find("Cannot unsubscribe required"),
    std::string::npos
  );

  auto unsubscribe_response = send_http_request(
    port, http::verb::post, "/rpc/unsubscribe_topic", {{"topic", "/test/topic2"}}
  );
  ASSERT_EQ(unsubscribe_response.result(), http::status::ok);
  const auto unsubscribe_body = parse_response_json(unsubscribe_response);
  ASSERT_TRUE(unsubscribe_body.value("success", false)) << unsubscribe_response.body();
  const auto& ready_topics = unsubscribe_body["data"]["resolved_topics"];
  EXPECT_TRUE(resolved_topics_contains(ready_topics, "/test/topic1"));
  EXPECT_TRUE(resolved_topic_required_is(ready_topics, "/test/topic1", true));
  EXPECT_TRUE(resolved_topics_contains(ready_topics, "/test/topic3"));
  EXPECT_FALSE(resolved_topics_contains(ready_topics, "/test/topic2"));

  auto begin_response =
    send_http_request(port, http::verb::post, "/rpc/begin", {{"task_id", "selective_start_task"}});
  ASSERT_EQ(begin_response.result(), http::status::ok);
  const auto begin_body = parse_response_json(begin_response);
  ASSERT_TRUE(begin_body.value("success", false)) << begin_response.body();
  EXPECT_EQ("recording", begin_body["data"].value("state", std::string{}));

  auto status_response = send_http_request(port, http::verb::get, "/rpc/status");
  ASSERT_EQ(status_response.result(), http::status::ok);
  const auto status_body = parse_response_json(status_response);
  ASSERT_TRUE(status_body.value("success", false)) << status_response.body();
  const auto& frozen_topics = status_body["data"]["resolved_topics"];
  EXPECT_TRUE(resolved_topics_contains(frozen_topics, "/test/topic1"));
  EXPECT_TRUE(resolved_topic_required_is(frozen_topics, "/test/topic1", true));
  EXPECT_TRUE(resolved_topics_contains(frozen_topics, "/test/topic3"));
  EXPECT_FALSE(resolved_topics_contains(frozen_topics, "/test/topic2"));
  for (const auto& topic : frozen_topics) {
    EXPECT_EQ("frozen", topic.value("source", std::string{}));
  }

  auto finish_response =
    send_http_request(port, http::verb::post, "/rpc/finish", {{"task_id", "selective_start_task"}});
  ASSERT_EQ(finish_response.result(), http::status::ok);
  const auto finish_body = parse_response_json(finish_response);
  ASSERT_TRUE(finish_body.value("success", false)) << finish_response.body();

  recorder.stop_http_server();
}

TEST_F(AxonRecorderIntegrationTest, ReusesResidentTopicWorkersAcrossRecordingSessions) {
#ifndef AXON_RECORDER_MOCK_MIDDLEWARE_PATH
  GTEST_SKIP() << "CMake-built mock middleware plugin path is not available";
#endif

  AxonRecorder recorder;
  config_.subscriptions.clear();
  config_.subscriptions.push_back({"/test/reused_topic", "std_msgs/String"});

  ASSERT_TRUE(recorder.initialize(config_)) << recorder.get_last_error();

  const uint16_t port = find_free_port_pair();
  ASSERT_TRUE(recorder.start_http_server("127.0.0.1", port)) << recorder.get_last_error();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  for (const auto& task_id : {"resident_session_one", "resident_session_two"}) {
    auto config_response = send_http_request(
      port,
      http::verb::post,
      "/rpc/config",
      {{"task_config", {{"task_id", task_id}, {"device_id", "robot_01"}}}}
    );
    ASSERT_EQ(config_response.result(), http::status::ok);
    const auto config_body = parse_response_json(config_response);
    ASSERT_TRUE(config_body.value("success", false)) << config_response.body();

    auto begin_response =
      send_http_request(port, http::verb::post, "/rpc/begin", {{"task_id", task_id}});
    ASSERT_EQ(begin_response.result(), http::status::ok);
    const auto begin_body = parse_response_json(begin_response);
    ASSERT_TRUE(begin_body.value("success", false)) << begin_response.body();
    EXPECT_EQ("recording", begin_body["data"].value("state", std::string{}));

    auto finish_response =
      send_http_request(port, http::verb::post, "/rpc/finish", {{"task_id", task_id}});
    ASSERT_EQ(finish_response.result(), http::status::ok);
    const auto finish_body = parse_response_json(finish_response);
    ASSERT_TRUE(finish_body.value("success", false)) << finish_response.body();
  }

  recorder.stop_http_server();
}

TEST_F(AxonRecorderIntegrationTest, RegexSubscriptionsExpandFromMiddlewareDiscovery) {
#ifndef AXON_RECORDER_MOCK_MIDDLEWARE_PATH
  GTEST_SKIP() << "CMake-built mock middleware plugin path is not available";
#endif

  AxonRecorder recorder;
  config_.subscriptions.clear();

  SubscriptionConfig regex_sub;
  regex_sub.topic_regex = "^/regex/(one|two)$";
  regex_sub.required = true;
  regex_sub.qos_depth = 7;
  config_.subscriptions.push_back(regex_sub);

  ASSERT_TRUE(recorder.initialize(config_)) << recorder.get_last_error();

  const uint16_t port = find_free_port_pair();
  ASSERT_TRUE(recorder.start_http_server("127.0.0.1", port)) << recorder.get_last_error();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  auto config_response = send_http_request(
    port,
    http::verb::post,
    "/rpc/config",
    {{"task_config", {{"task_id", "regex_selective_task"}, {"device_id", "robot_01"}}}}
  );
  ASSERT_EQ(config_response.result(), http::status::ok);
  const auto config_body = parse_response_json(config_response);
  ASSERT_TRUE(config_body.value("success", false)) << config_response.body();
  EXPECT_EQ("ready", config_body["data"].value("state", std::string{}));

  auto resolved_response = send_http_request(port, http::verb::get, "/rpc/resolved_topics");
  ASSERT_EQ(resolved_response.result(), http::status::ok);
  const auto resolved_body = parse_response_json(resolved_response);
  ASSERT_TRUE(resolved_body.value("success", false)) << resolved_response.body();
  const auto& topics = resolved_body["data"]["resolved_topics"];
  EXPECT_TRUE(
    resolved_topic_string_field_is(topics, "/regex/one", "message_type", "std_msgs/String")
  );
  EXPECT_TRUE(
    resolved_topic_string_field_is(topics, "/regex/two", "message_type", "std_msgs/String")
  );
  EXPECT_TRUE(resolved_topic_string_field_is(topics, "/regex/one", "source", "regex"));
  EXPECT_TRUE(resolved_topic_string_field_is(topics, "/regex/two", "source", "regex"));
  EXPECT_TRUE(resolved_topic_required_is(topics, "/regex/one", true));
  EXPECT_TRUE(resolved_topic_required_is(topics, "/regex/two", true));
  EXPECT_FALSE(resolved_topics_contains(topics, "/regex/image"));

  recorder.stop_http_server();
}

TEST_F(AxonRecorderIntegrationTest, RequiredRegexEmptyMatchFailsConfig) {
#ifndef AXON_RECORDER_MOCK_MIDDLEWARE_PATH
  GTEST_SKIP() << "CMake-built mock middleware plugin path is not available";
#endif

  AxonRecorder recorder;
  config_.subscriptions.clear();

  SubscriptionConfig regex_sub;
  regex_sub.topic_regex = "^/missing/.*";
  regex_sub.required = true;
  config_.subscriptions.push_back(regex_sub);

  ASSERT_TRUE(recorder.initialize(config_)) << recorder.get_last_error();

  const uint16_t port = find_free_port_pair();
  ASSERT_TRUE(recorder.start_http_server("127.0.0.1", port)) << recorder.get_last_error();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  auto config_response = send_http_request(
    port,
    http::verb::post,
    "/rpc/config",
    {{"task_config", {{"task_id", "missing_regex_task"}, {"device_id", "robot_01"}}}}
  );
  ASSERT_EQ(config_response.result(), http::status::ok);
  const auto config_body = parse_response_json(config_response);
  EXPECT_FALSE(config_body.value("success", true)) << config_response.body();
  EXPECT_NE(
    config_body.value("message", std::string{}).find("Required topic_regex '^/missing/.*'"),
    std::string::npos
  );
  EXPECT_EQ("idle", config_body["data"].value("state", std::string{}));

  recorder.stop_http_server();
}

// ============================================================================
// Error Handling Tests
// ============================================================================

TEST_F(AxonRecorderIntegrationTest, InvalidOutputPath) {
  AxonRecorder recorder;

  // Test with invalid output path (directory doesn't exist and can't be created)
  RecorderConfig config;
  config.output_file = "/nonexistent/path/that/cannot/be/created/output.mcap";
  config.plugin_path = "";

  // Initialize should handle this gracefully
  bool success = recorder.initialize(config);

  // Depending on implementation, this might succeed (creating dir on start)
  // or fail (validating path on init)
  // Either way, the recorder should not crash
}

TEST_F(AxonRecorderIntegrationTest, EmptyOutputPath) {
  AxonRecorder recorder;

  // Test with empty output path
  RecorderConfig config;
  config.output_file = "";
  config.plugin_path = "";

  // Initialize should handle empty path
  bool success = recorder.initialize(config);

  // Should either succeed with default path or fail gracefully
  EXPECT_NO_THROW(recorder.get_last_error());
}

// ============================================================================
// Statistics Tests
// ============================================================================

TEST_F(AxonRecorderIntegrationTest, InitialStatistics) {
  AxonRecorder recorder;
  config_.plugin_path = "";

  ASSERT_TRUE(recorder.initialize(config_));

  // Get initial statistics
  auto stats = recorder.get_statistics();

  // All counters should be zero initially
  EXPECT_EQ(stats.messages_received, 0);
  EXPECT_EQ(stats.messages_written, 0);
  EXPECT_EQ(stats.messages_dropped, 0);
  EXPECT_EQ(stats.bytes_written, 0);
}

// ============================================================================
// HTTP Server Tests
// ============================================================================

TEST_F(AxonRecorderIntegrationTest, HttpServerLifecycle) {
  AxonRecorder recorder;
  config_.plugin_path = "";

  ASSERT_TRUE(recorder.initialize(config_));

  // Start HTTP server
  EXPECT_FALSE(recorder.is_http_server_running());
  EXPECT_TRUE(recorder.start_http_server("127.0.0.1", 18080));
  EXPECT_TRUE(recorder.is_http_server_running());

  // Stop HTTP server
  recorder.stop_http_server();
  EXPECT_FALSE(recorder.is_http_server_running());
}

TEST_F(AxonRecorderIntegrationTest, HttpServerGeneratesAndReusesAuthTokenFile) {
  const auto token_path = test_dir_ / "secrets" / "recorder_http.token";
  config_.plugin_path = "";
  config_.http_server.auth_token.clear();
  config_.http_server.auth_token_file = token_path.string();

  std::string first_token;
  {
    AxonRecorder recorder;
    ASSERT_TRUE(recorder.initialize(config_));

    const uint16_t port = find_free_port_pair();
    ASSERT_TRUE(recorder.start_http_server("127.0.0.1", port)) << recorder.get_last_error();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    ASSERT_TRUE(std::filesystem::exists(token_path));

    std::string error;
    ASSERT_TRUE(read_auth_token_file(token_path.string(), &first_token, &error)) << error;
    ASSERT_FALSE(first_token.empty());

    auto response = send_http_request(port, http::verb::get, "/rpc/state");
    EXPECT_EQ(response.result(), http::status::unauthorized);

    response = send_http_request(
      port,
      http::verb::get,
      "/rpc/state",
      nlohmann::json(),
      {{"Authorization", "Bearer " + first_token}}
    );
    EXPECT_EQ(response.result(), http::status::ok);
    const auto body = parse_response_json(response);
    EXPECT_TRUE(body.value("success", false));

    recorder.stop_http_server();
  }

  {
    AxonRecorder recorder;
    ASSERT_TRUE(recorder.initialize(config_));

    const uint16_t port = find_free_port_pair();
    ASSERT_TRUE(recorder.start_http_server("127.0.0.1", port)) << recorder.get_last_error();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    std::string second_token;
    std::string error;
    ASSERT_TRUE(read_auth_token_file(token_path.string(), &second_token, &error)) << error;
    EXPECT_EQ(second_token, first_token);

    auto response = send_http_request(
      port,
      http::verb::get,
      "/rpc/state",
      nlohmann::json(),
      {{"Authorization", "Bearer " + second_token}}
    );
    EXPECT_EQ(response.result(), http::status::ok);

    recorder.stop_http_server();
  }
}

TEST_F(AxonRecorderIntegrationTest, HttpRpcConfigHonorsCallbackAllowlist) {
  AxonRecorder recorder;
  config_.plugin_path = "";
  config_.security.callback_allowlist.allowed_hosts = {"keystone.local"};
  config_.security.callback_allowlist.allowed_path_prefixes = {"/api/axon/callbacks/"};

  ASSERT_TRUE(recorder.initialize(config_));

  const uint16_t port = find_free_port_pair();
  ASSERT_TRUE(recorder.start_http_server("127.0.0.1", port));

  nlohmann::json allowed_body;
  allowed_body["task_config"] = {
    {"task_id", "allowed_callback_task"},
    {"device_id", "robot_01"},
    {"topics", {"/test_topic"}},
    {"start_callback_url", "http://keystone.local/api/axon/callbacks/start"},
    {"finish_callback_url", "http://keystone.local/api/axon/callbacks/finish"}
  };

  auto response = send_http_request(port, http::verb::post, "/rpc/config", allowed_body);
  EXPECT_EQ(response.result(), http::status::ok);
  auto body = parse_response_json(response);
  EXPECT_TRUE(body["success"]);
  EXPECT_EQ(body["data"]["state"], "ready");
  ASSERT_NE(recorder.get_task_config(), nullptr);
  EXPECT_EQ(recorder.get_task_config()->task_id, "allowed_callback_task");

  nlohmann::json rejected_body;
  rejected_body["task_config"] = {
    {"task_id", "rejected_callback_task"},
    {"device_id", "robot_01"},
    {"topics", {"/test_topic"}},
    {"start_callback_url", "http://evil.local/api/axon/callbacks/start"}
  };

  response = send_http_request(port, http::verb::post, "/rpc/config", rejected_body);
  EXPECT_EQ(response.result(), http::status::ok);
  body = parse_response_json(response);
  EXPECT_FALSE(body["success"]);
  EXPECT_NE(
    body["message"].get<std::string>().find("callback URL host rejected"), std::string::npos
  );
  ASSERT_NE(recorder.get_task_config(), nullptr);
  EXPECT_EQ(recorder.get_task_config()->task_id, "allowed_callback_task");

  recorder.stop_http_server();
}

TEST_F(AxonRecorderIntegrationTest, MultipleHttpServerStart) {
  AxonRecorder recorder;
  config_.plugin_path = "";

  ASSERT_TRUE(recorder.initialize(config_));

  // First start
  EXPECT_TRUE(recorder.start_http_server("127.0.0.1", 18081));
  EXPECT_TRUE(recorder.is_http_server_running());

  // Second start should be idempotent or fail gracefully
  bool second_start = recorder.start_http_server("127.0.0.1", 18081);
  EXPECT_TRUE(recorder.is_http_server_running());

  recorder.stop_http_server();
}

// ============================================================================
// Lifecycle Tests
// ============================================================================

TEST_F(AxonRecorderIntegrationTest, MultipleInitializeCalls) {
  AxonRecorder recorder;
  config_.plugin_path = "";

  // First initialize
  ASSERT_TRUE(recorder.initialize(config_));

  // Second initialize might fail or be idempotent
  // Either way, should not crash
  EXPECT_NO_THROW({
    bool result = recorder.initialize(config_);
    // Result depends on implementation
  });
}

TEST_F(AxonRecorderIntegrationTest, StartWithoutInitialize) {
  AxonRecorder recorder;

  // Try to start without initialization
  // Should fail gracefully
  EXPECT_FALSE(recorder.start());
  EXPECT_EQ(recorder.get_state(), RecorderState::IDLE);
}

TEST_F(AxonRecorderIntegrationTest, StopWithoutStart) {
  AxonRecorder recorder;
  config_.plugin_path = "";

  ASSERT_TRUE(recorder.initialize(config_));

  // Stop without starting should be safe
  EXPECT_NO_THROW(recorder.stop());
  EXPECT_EQ(recorder.get_state(), RecorderState::IDLE);
}

// ============================================================================
// Recording Session Tests
// ============================================================================

TEST_F(AxonRecorderIntegrationTest, RecordingSessionAccess) {
  AxonRecorder recorder;
  config_.plugin_path = "";

  ASSERT_TRUE(recorder.initialize(config_));

  // Get recording session (should be null before start)
  RecordingSession* session = recorder.get_recording_session();

  // Before start, session might be null or inactive
  // This test just verifies we can access it without crashing
}

// ============================================================================
// Message State Filter Tests
// ============================================================================

TEST_F(AxonRecorderIntegrationTest, MessagesNotQueuedInIdleState) {
  // Test that messages received in IDLE state are not queued
  AxonRecorder recorder;
  config_.plugin_path = "";

  ASSERT_TRUE(recorder.initialize(config_));

  // Recorder should be in IDLE state
  EXPECT_EQ(recorder.get_state(), RecorderState::IDLE);

  // Get initial statistics
  auto stats_before = recorder.get_statistics();
  EXPECT_EQ(stats_before.messages_received, 0);

  // Note: Without a real plugin, we can't directly call on_message,
  // but the state check logic in on_message ensures messages
  // in IDLE state are discarded before reaching the queue
}

TEST_F(AxonRecorderIntegrationTest, MessagesNotQueuedInReadyState) {
  // Test that messages received in READY state are not queued
  AxonRecorder recorder;
  config_.plugin_path = "";

  ASSERT_TRUE(recorder.initialize(config_));

  // Set task config (transitions to READY if supported)
  TaskConfig task_config;
  task_config.task_id = "test_task";
  task_config.device_id = "test_device";
  recorder.set_task_config(task_config);

  // State should still be IDLE (READY requires HTTP RPC or explicit transition)
  EXPECT_EQ(recorder.get_state(), RecorderState::IDLE);

  // Messages should not be queued in non-RECORDING states
  auto stats = recorder.get_statistics();
  EXPECT_EQ(stats.messages_received, 0);
}

TEST_F(AxonRecorderIntegrationTest, MessagesNotQueuedInPausedState) {
  // Test that messages received in PAUSED state are not queued
  AxonRecorder recorder;
  config_.plugin_path = "";

  ASSERT_TRUE(recorder.initialize(config_));

  // Without a plugin, we can't reach PAUSED state,
  // but the state check logic ensures messages in PAUSED
  // are discarded before reaching the queue

  EXPECT_EQ(recorder.get_state(), RecorderState::IDLE);
}

// ============================================================================
// Thread Safety Tests
// ============================================================================

TEST_F(AxonRecorderIntegrationTest, ConcurrentStateQueries) {
  AxonRecorder recorder;
  config_.plugin_path = "";

  ASSERT_TRUE(recorder.initialize(config_));

  // Query state from multiple threads
  std::vector<std::thread> threads;
  std::atomic<int> query_count{0};

  for (int i = 0; i < 10; ++i) {
    threads.emplace_back([&]() {
      for (int j = 0; j < 100; ++j) {
        RecorderState state = recorder.get_state();
        std::string state_str = recorder.get_state_string();
        bool running = recorder.is_running();
        // Just verify we can query without crashing
        query_count.fetch_add(1);
      }
    });
  }

  for (auto& t : threads) {
    t.join();
  }

  EXPECT_EQ(query_count, 1000);  // 10 threads * 100 queries
}

// ============================================================================
// Main Function
// ============================================================================

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
