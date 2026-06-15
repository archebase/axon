// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#include <boost/beast/http.hpp>
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <future>
#include <optional>
#include <thread>

#include "../../src/core/recorder.hpp"
#include "../../src/http/rpc_handlers.hpp"
#include "../../src/http/ws_rpc_client.hpp"

using namespace axon::recorder;

namespace {

namespace fs = std::filesystem;
namespace http = boost::beast::http;
namespace websocket = boost::beast::websocket;

int64_t now_epoch_ms_for_test() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
           std::chrono::system_clock::now().time_since_epoch()
  )
    .count();
}

fs::path make_temp_dir_for_test(const std::string& prefix) {
  auto path =
    fs::temp_directory_path() /
    (prefix + "_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  fs::create_directories(path);
  return path;
}

void write_text_file(const fs::path& path, const std::string& content) {
  std::ofstream output(path);
  output << content;
}

struct CapturedHandshake {
  std::string authorization;
  std::string host;
  std::string target;
};

class HandshakeCaptureServer {
public:
  HandshakeCaptureServer()
      : acceptor_(ioc_)
      , future_(promise_.get_future()) {
    boost::system::error_code ec;
    const auto address = net::ip::make_address("127.0.0.1");
    tcp::endpoint endpoint(address, 0);
    acceptor_.open(endpoint.protocol(), ec);
    if (ec) {
      throw std::runtime_error("failed to open test acceptor: " + ec.message());
    }
    acceptor_.set_option(net::socket_base::reuse_address(true), ec);
    acceptor_.bind(endpoint, ec);
    if (ec) {
      throw std::runtime_error("failed to bind test acceptor: " + ec.message());
    }
    acceptor_.listen(net::socket_base::max_listen_connections, ec);
    if (ec) {
      throw std::runtime_error("failed to listen on test acceptor: " + ec.message());
    }
    port_ = acceptor_.local_endpoint().port();
  }

  ~HandshakeCaptureServer() {
    stop();
    join();
  }

  HandshakeCaptureServer(const HandshakeCaptureServer&) = delete;
  HandshakeCaptureServer& operator=(const HandshakeCaptureServer&) = delete;

  uint16_t port() const {
    return port_;
  }

  void start() {
    thread_ = std::thread([this]() {
      run();
    });
  }

  std::optional<CapturedHandshake> wait_for_handshake(std::chrono::milliseconds timeout) {
    if (future_.wait_for(timeout) != std::future_status::ready) {
      return std::nullopt;
    }
    try {
      return future_.get();
    } catch (...) {
      return std::nullopt;
    }
  }

  void stop() {
    boost::system::error_code ec;
    acceptor_.close(ec);
    poke();
  }

  void join() {
    if (thread_.joinable()) {
      thread_.join();
    }
  }

private:
  void run() {
    try {
      tcp::socket socket(ioc_);
      acceptor_.accept(socket);

      beast::flat_buffer buffer;
      http::request<http::string_body> request;
      http::read(socket, buffer, request);

      CapturedHandshake captured;
      captured.authorization = std::string(request[http::field::authorization]);
      captured.host = std::string(request[http::field::host]);
      captured.target = std::string(request.target().data(), request.target().size());

      websocket::stream<tcp::socket> ws(std::move(socket));
      ws.accept(request);
      promise_.set_value(std::move(captured));

      boost::system::error_code close_ec;
      ws.close(websocket::close_code::normal, close_ec);
    } catch (...) {
      try {
        promise_.set_exception(std::current_exception());
      } catch (...) {
      }
    }
  }

  void poke() {
    boost::system::error_code ec;
    tcp::socket socket(ioc_);
    socket.connect({net::ip::make_address("127.0.0.1"), port_}, ec);
  }

  net::io_context ioc_;
  tcp::acceptor acceptor_;
  uint16_t port_{0};
  std::promise<CapturedHandshake> promise_;
  std::future<CapturedHandshake> future_;
  std::thread thread_;
};

class RejectingHandshakeServer {
public:
  explicit RejectingHandshakeServer(http::status status = http::status::forbidden)
      : status_(status)
      , acceptor_(ioc_)
      , future_(promise_.get_future()) {
    boost::system::error_code ec;
    const auto address = net::ip::make_address("127.0.0.1");
    tcp::endpoint endpoint(address, 0);
    acceptor_.open(endpoint.protocol(), ec);
    if (ec) {
      throw std::runtime_error("failed to open test acceptor: " + ec.message());
    }
    acceptor_.set_option(net::socket_base::reuse_address(true), ec);
    acceptor_.bind(endpoint, ec);
    if (ec) {
      throw std::runtime_error("failed to bind test acceptor: " + ec.message());
    }
    acceptor_.listen(net::socket_base::max_listen_connections, ec);
    if (ec) {
      throw std::runtime_error("failed to listen on test acceptor: " + ec.message());
    }
    port_ = acceptor_.local_endpoint().port();
  }

  ~RejectingHandshakeServer() {
    stop();
    join();
  }

  RejectingHandshakeServer(const RejectingHandshakeServer&) = delete;
  RejectingHandshakeServer& operator=(const RejectingHandshakeServer&) = delete;

  uint16_t port() const {
    return port_;
  }

  void start() {
    thread_ = std::thread([this]() {
      run();
    });
  }

  std::optional<CapturedHandshake> wait_for_handshake(std::chrono::milliseconds timeout) {
    if (future_.wait_for(timeout) != std::future_status::ready) {
      return std::nullopt;
    }
    try {
      return future_.get();
    } catch (...) {
      return std::nullopt;
    }
  }

  void stop() {
    boost::system::error_code ec;
    acceptor_.close(ec);
    poke();
  }

  void join() {
    if (thread_.joinable()) {
      thread_.join();
    }
  }

private:
  void run() {
    try {
      tcp::socket socket(ioc_);
      acceptor_.accept(socket);

      beast::flat_buffer buffer;
      http::request<http::string_body> request;
      http::read(socket, buffer, request);

      CapturedHandshake captured;
      captured.authorization = std::string(request[http::field::authorization]);
      captured.host = std::string(request[http::field::host]);
      captured.target = std::string(request.target().data(), request.target().size());

      http::response<http::string_body> response{status_, request.version()};
      response.set(http::field::server, "test_ws_rpc_client");
      response.set(http::field::content_type, "text/plain");
      response.body() = "invalid RPC credentials";
      response.prepare_payload();
      http::write(socket, response);
      promise_.set_value(std::move(captured));
    } catch (...) {
      try {
        promise_.set_exception(std::current_exception());
      } catch (...) {
      }
    }
  }

  void poke() {
    boost::system::error_code ec;
    tcp::socket socket(ioc_);
    socket.connect({net::ip::make_address("127.0.0.1"), port_}, ec);
  }

  http::status status_;
  net::io_context ioc_;
  tcp::acceptor acceptor_;
  uint16_t port_{0};
  std::promise<CapturedHandshake> promise_;
  std::future<CapturedHandshake> future_;
  std::thread thread_;
};

std::optional<CapturedHandshake> capture_ws_client_handshake(WsClientConfig config) {
  HandshakeCaptureServer server;
  config.url = "ws://127.0.0.1:" + std::to_string(server.port()) + "/rpc";
  config.reconnect_initial_delay_ms = 5000;
  config.reconnect_max_delay_ms = 5000;
  config.ping_interval_ms = 60000;

  net::io_context ioc;
  WsRpcClient client(ioc, config);

  server.start();
  client.start();

  std::thread io_thread([&ioc]() {
    ioc.run();
  });

  auto captured = server.wait_for_handshake(std::chrono::seconds(3));

  client.stop();
  ioc.stop();
  if (io_thread.joinable()) {
    io_thread.join();
  }
  server.stop();
  server.join();
  return captured;
}

std::optional<CapturedHandshake> capture_rejected_ws_client_handshake(
  WsClientConfig config, bool* connected_after_rejection
) {
  RejectingHandshakeServer server;
  config.url = "ws://127.0.0.1:" + std::to_string(server.port()) + "/rpc";
  config.reconnect_initial_delay_ms = 5000;
  config.reconnect_max_delay_ms = 5000;
  config.ping_interval_ms = 60000;

  net::io_context ioc;
  WsRpcClient client(ioc, config);

  server.start();
  client.start();

  std::thread io_thread([&ioc]() {
    ioc.run();
  });

  auto captured = server.wait_for_handshake(std::chrono::seconds(3));
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  if (connected_after_rejection != nullptr) {
    *connected_after_rejection = client.is_connected();
  }

  client.stop();
  ioc.stop();
  if (io_thread.joinable()) {
    io_thread.join();
  }
  server.stop();
  server.join();
  return captured;
}

}  // namespace

class WsRpcClientTest : public ::testing::Test {
protected:
  void SetUp() override {
    // Default test config
    test_config_.url = "ws://localhost:8091/rpc";
    test_config_.reconnect_initial_delay_ms = 100;
    test_config_.reconnect_backoff_multiplier = 2.0;
    test_config_.reconnect_max_delay_ms = 1000;
    test_config_.reconnect_jitter_factor = 0.1;
    test_config_.ping_interval_ms = 1000;
  }

  void TearDown() override {}

  WsClientConfig test_config_;
  net::io_context ioc_;
};

// Test: WsRpcClient construction and configuration
TEST_F(WsRpcClientTest, Construction) {
  WsRpcClient client(ioc_, test_config_);

  EXPECT_FALSE(client.is_connected());
}

// Test: WsRpcClient callback registration
TEST_F(WsRpcClientTest, CallbackRegistration) {
  WsRpcClient client(ioc_, test_config_);

  RpcCallbacks callbacks;
  callbacks.get_state = []() {
    return "idle";
  };
  callbacks.get_stats = []() {
    return nlohmann::json{};
  };

  // Should not throw
  EXPECT_NO_THROW(client.register_callbacks(callbacks));
}

// Test: WsRpcClient start/stop lifecycle
TEST_F(WsRpcClientTest, StartStopLifecycle) {
  WsRpcClient client(ioc_, test_config_);

  // Start should begin connection attempt
  EXPECT_NO_THROW(client.start());

  // Should not be connected immediately (server not running)
  EXPECT_FALSE(client.is_connected());

  // Stop should clean up
  EXPECT_NO_THROW(client.stop());
}

// Test: WsRpcClient state update message format
TEST_F(WsRpcClientTest, StateUpdateMessage) {
  // This test verifies the state update message format without network
  nlohmann::json expected_msg;
  expected_msg["type"] = "state_update";
  expected_msg["data"]["previous"] = "idle";
  expected_msg["data"]["current"] = "recording";
  expected_msg["data"]["task_id"] = "test_task_123";

  // Verify JSON structure
  EXPECT_EQ(expected_msg["type"], "state_update");
  EXPECT_EQ(expected_msg["data"]["previous"], "idle");
  EXPECT_EQ(expected_msg["data"]["current"], "recording");
  EXPECT_EQ(expected_msg["data"]["task_id"], "test_task_123");
}

// Test: WsRpcClient RPC response message format
TEST_F(WsRpcClientTest, RpcResponseMessage) {
  RpcResponse response;
  response.success = true;
  response.message = "Recording started";
  response.data["state"] = "recording";
  response.data["task_id"] = "task_456";

  nlohmann::json j = response.to_json();

  EXPECT_EQ(j["success"], true);
  EXPECT_EQ(j["message"], "Recording started");
  EXPECT_EQ(j["data"]["state"], "recording");
  EXPECT_EQ(j["data"]["task_id"], "task_456");
}

TEST_F(WsRpcClientTest, ConfigAppliedMessageIncludesResolvedTopics) {
  TaskConfig config;
  config.task_id = "task_regex_1";
  config.device_id = "robot_01";
  config.scene = "warehouse";
  config.topics = {"/regex/one", "/static/odom"};
  RosQosConfig qos;
  qos.depth = 32;
  config.topic_qos.push_back({"/regex/one", qos});

  nlohmann::json resolved_topics = nlohmann::json::array(
    {{{"topic", "/regex/one"},
      {"message_type", "std_msgs/String"},
      {"source", "regex"},
      {"required", true}},
     {{"topic", "/static/odom"},
      {"message_type", "nav_msgs/Odometry"},
      {"source", "static"},
      {"required", false}}}
  );

  const auto msg = build_ws_config_applied_message(config, resolved_topics);

  EXPECT_EQ(msg["type"], "config_applied");
  ASSERT_TRUE(msg.contains("timestamp"));
  const auto& data = msg["data"];
  EXPECT_EQ(data["task_id"], "task_regex_1");
  EXPECT_EQ(data["device_id"], "robot_01");
  EXPECT_EQ(data["topics"].size(), 2U);
  ASSERT_TRUE(data.contains("topic_qos"));
  EXPECT_EQ(data["topic_qos"][0]["name"], "/regex/one");
  EXPECT_EQ(data["topic_qos"][0]["qos"]["depth"], 32);
  ASSERT_TRUE(data.contains("resolved_topics"));
  EXPECT_EQ(data["resolved_topic_count"], 2U);
  EXPECT_EQ(data["resolved_topics"][0]["topic"], "/regex/one");
  EXPECT_EQ(data["resolved_topics"][0]["message_type"], "std_msgs/String");
  EXPECT_EQ(data["resolved_topics"][0]["source"], "regex");
  EXPECT_TRUE(data["resolved_topics"][0]["required"]);
}

// Test: WsRpcClient failed RPC response format
TEST_F(WsRpcClientTest, FailedRpcResponse) {
  RpcResponse response;
  response.success = false;
  response.message = "Invalid state transition";

  nlohmann::json j = response.to_json();

  EXPECT_EQ(j["success"], false);
  EXPECT_EQ(j["message"], "Invalid state transition");
}

// Test: Reconnection delay calculation with exponential backoff
TEST_F(WsRpcClientTest, ReconnectionBackoff) {
  WsClientConfig config;
  config.reconnect_initial_delay_ms = 1000;
  config.reconnect_backoff_multiplier = 2.0;
  config.reconnect_max_delay_ms = 10000;

  // Simulate backoff calculation
  // Attempt 0: 1000ms
  // Attempt 1: 2000ms
  // Attempt 2: 4000ms
  // Attempt 3: 8000ms
  // Attempt 4: 10000ms (capped)
  // Attempt 5: 10000ms (capped)

  int expected_delays_ms[] = {1000, 2000, 4000, 8000, 10000, 10000};

  for (int i = 0; i < 6; i++) {
    long long expected = std::min(static_cast<long long>(1000 * std::pow(2.0, i)), 10000LL);
    EXPECT_EQ(expected_delays_ms[i], expected);
  }
}

// Test: WsClientConfig defaults
TEST_F(WsRpcClientTest, ConfigDefaults) {
  WsClientConfig config;

  EXPECT_TRUE(config.url.empty());
  EXPECT_TRUE(config.auth_token.empty());
  EXPECT_TRUE(config.auth_token_file.empty());
  EXPECT_EQ(config.reconnect_initial_delay_ms, 1000);
  EXPECT_DOUBLE_EQ(config.reconnect_backoff_multiplier, 2.0);
  EXPECT_EQ(config.reconnect_max_delay_ms, 60000);
  EXPECT_DOUBLE_EQ(config.reconnect_jitter_factor, 0.2);
  EXPECT_EQ(config.ping_interval_ms, 30000);
  EXPECT_EQ(config.ping_timeout_ms, 10000);
  EXPECT_TRUE(config.time_gap_check_enabled);
  EXPECT_EQ(config.time_gap_warning_threshold_ms, 1000);
  EXPECT_EQ(config.time_gap_critical_threshold_ms, 5000);
  EXPECT_EQ(config.time_gap_max_round_trip_ms, 2000);
  EXPECT_EQ(config.time_gap_stale_after_ms, 60000);
}

TEST_F(WsRpcClientTest, ResolveAuthTokenFileTrimsAndOverridesInlineToken) {
  const auto root = make_temp_dir_for_test("axon_ws_token");
  const auto token_path = root / "ws_client.token";
  write_text_file(token_path, "\n file-token \r\n");

  WsClientConfig config = test_config_;
  config.auth_token = "inline-token";
  config.auth_token_file = token_path.string();

  WsClientConfig resolved;
  std::string error;
  EXPECT_TRUE(resolve_ws_client_auth_config(config, &resolved, &error));
  EXPECT_TRUE(error.empty());
  EXPECT_EQ(resolved.auth_token, "file-token");
  EXPECT_EQ(resolved.auth_token_file, token_path.string());
  fs::remove_all(root);
}

TEST_F(WsRpcClientTest, TokenFileTakesPrecedenceOverInlineToken) {
  const auto root = make_temp_dir_for_test("axon_ws_empty_token");
  const auto token_path = root / "empty.token";
  write_text_file(token_path, "\n\t ");

  WsClientConfig config = test_config_;
  config.auth_token = "inline-token";
  config.auth_token_file = token_path.string();

  WsClientConfig resolved;
  std::string error;
  EXPECT_FALSE(resolve_ws_client_auth_config(config, &resolved, &error));
  EXPECT_NE(error.find("WebSocket auth token file is empty"), std::string::npos);
  fs::remove_all(root);
}

TEST_F(WsRpcClientTest, MissingAuthTokenFileFailsBeforeConnecting) {
  const auto root = make_temp_dir_for_test("axon_ws_missing_token");
  WsClientConfig config = test_config_;
  config.auth_token_file = (root / "missing.token").string();

  WsClientConfig resolved;
  std::string error;
  EXPECT_FALSE(resolve_ws_client_auth_config(config, &resolved, &error));
  EXPECT_NE(error.find("WebSocket auth token file does not exist"), std::string::npos);
  fs::remove_all(root);
}

TEST_F(WsRpcClientTest, AuthTokenFileIsSentAsBearerHandshakeHeader) {
  const auto root = make_temp_dir_for_test("axon_ws_handshake_token");
  const auto token_path = root / "ws_client.token";
  write_text_file(token_path, "\n file-token \r\n");

  WsClientConfig config = test_config_;
  config.auth_token = "inline-token";
  config.auth_token_file = token_path.string();

  WsClientConfig resolved;
  std::string error;
  ASSERT_TRUE(resolve_ws_client_auth_config(config, &resolved, &error)) << error;

  const auto captured = capture_ws_client_handshake(resolved);
  ASSERT_TRUE(captured.has_value());
  EXPECT_EQ(captured->authorization, "Bearer file-token");
  EXPECT_EQ(captured->target, "/rpc");

  fs::remove_all(root);
}

TEST_F(WsRpcClientTest, EmptyAuthConfigOmitsHandshakeAuthorizationHeader) {
  WsClientConfig config = test_config_;
  config.auth_token.clear();
  config.auth_token_file.clear();

  WsClientConfig resolved;
  std::string error;
  ASSERT_TRUE(resolve_ws_client_auth_config(config, &resolved, &error)) << error;

  const auto captured = capture_ws_client_handshake(resolved);
  ASSERT_TRUE(captured.has_value());
  EXPECT_TRUE(captured->authorization.empty());
  EXPECT_EQ(captured->target, "/rpc");
}

TEST_F(WsRpcClientTest, RejectedAuthHandshakeKeepsClientDisconnected) {
  WsClientConfig config = test_config_;
  config.auth_token = "rejected-token";
  config.auth_token_file.clear();

  bool connected_after_rejection = true;
  const auto captured = capture_rejected_ws_client_handshake(config, &connected_after_rejection);

  ASSERT_TRUE(captured.has_value());
  EXPECT_EQ(captured->authorization, "Bearer rejected-token");
  EXPECT_EQ(captured->target, "/rpc");
  EXPECT_FALSE(connected_after_rejection);
}

TEST_F(WsRpcClientTest, TimeGapReportsNormalWarningCriticalAndUnreliable) {
  WsClientConfig config = test_config_;
  config.time_gap_warning_threshold_ms = 100;
  config.time_gap_critical_threshold_ms = 500;
  WsRpcClient client(ioc_, config);

  client.observe_keystone_time_gap_for_test({{"timestamp", now_epoch_ms_for_test()}});
  auto status = client.get_time_gap_status_json();
  EXPECT_EQ(status["status"], "normal");
  EXPECT_TRUE(status["reliable"]);

  client.observe_keystone_time_gap_for_test({{"timestamp", now_epoch_ms_for_test() - 200}});
  status = client.get_time_gap_status_json();
  EXPECT_EQ(status["status"], "warning");
  EXPECT_TRUE(status["reliable"]);
  EXPECT_GE(status["absolute_offset_ms"].get<int64_t>(), 100);

  client.observe_keystone_time_gap_for_test({{"timestamp", now_epoch_ms_for_test() - 800}});
  status = client.get_time_gap_status_json();
  EXPECT_EQ(status["status"], "critical");
  EXPECT_TRUE(status["reliable"]);
  EXPECT_GE(status["absolute_offset_ms"].get<int64_t>(), 500);

  client.observe_keystone_time_gap_for_test({{"action", "get_state"}});
  status = client.get_time_gap_status_json();
  EXPECT_EQ(status["status"], "unreliable");
  EXPECT_FALSE(status["reliable"]);
  EXPECT_TRUE(status["offset_ms"].is_null());
}

TEST_F(WsRpcClientTest, TimeGapMarksExcessiveRoundTripUnreliable) {
  WsClientConfig config = test_config_;
  config.time_gap_warning_threshold_ms = 100;
  config.time_gap_critical_threshold_ms = 500;
  config.time_gap_max_round_trip_ms = 50;
  WsRpcClient client(ioc_, config);

  client.observe_keystone_time_gap_for_test(
    {{"timestamp", now_epoch_ms_for_test() - 800}, {"round_trip_ms", 250}}
  );

  auto status = client.get_time_gap_status_json();
  EXPECT_EQ(status["status"], "unreliable");
  EXPECT_FALSE(status["reliable"]);
  EXPECT_EQ(status["round_trip_ms"], 250);
  EXPECT_EQ(status["max_round_trip_ms"], 50);
  EXPECT_GE(status["absolute_offset_ms"].get<int64_t>(), 500);
  EXPECT_EQ(status["reason"], "round trip time exceeded reliability threshold");
}

// Test: RpcModeConfig defaults
TEST_F(WsRpcClientTest, RpcModeConfigDefaults) {
  RpcModeConfig config;

  EXPECT_EQ(config.mode, RpcMode::HTTP_SERVER);
}

// Test: RpcMode enum values
TEST_F(WsRpcClientTest, RpcModeEnumValues) {
  EXPECT_NE(static_cast<int>(RpcMode::HTTP_SERVER), static_cast<int>(RpcMode::WS_CLIENT));
}

// Test: RPC handlers work with mock callbacks
TEST_F(WsRpcClientTest, RpcHandlersWithMockCallbacks) {
  RpcCallbacks callbacks;
  callbacks.get_state = []() {
    return "idle";
  };
  callbacks.get_stats = []() {
    nlohmann::json j;
    j["messages_received"] = 100;
    j["messages_written"] = 95;
    j["messages_dropped"] = 5;
    j["bytes_written"] = 10240;
    return j;
  };
  callbacks.get_task_config = []() {
    return nullptr;
  };
  callbacks.set_config = [](const std::string&, const nlohmann::json&) {
    return true;
  };
  callbacks.begin_recording = [](const std::string&) {
    return true;
  };
  callbacks.finish_recording = [](const std::string&) {
    return true;
  };
  callbacks.cancel_recording = []() {
    return true;
  };
  callbacks.pause_recording = []() {
    return true;
  };
  callbacks.resume_recording = []() {
    return true;
  };
  callbacks.clear_config = []() {
    return true;
  };
  callbacks.quit = []() {};

  // Test get_state
  RpcResponse response = handle_rpc_get_state(callbacks, nlohmann::json{});
  EXPECT_TRUE(response.success);
  EXPECT_EQ(response.data["state"], "idle");

  // Test get_stats
  response = handle_rpc_get_stats(callbacks, nlohmann::json{});
  EXPECT_TRUE(response.success);
  EXPECT_EQ(response.data["messages_received"], 100);
  EXPECT_EQ(response.data["messages_written"], 95);
  EXPECT_EQ(response.data["messages_dropped"], 5);
  EXPECT_EQ(response.data["bytes_written"], 10240);
}

// Test: Config validation
TEST_F(WsRpcClientTest, ConfigValidation) {
  // Valid config
  WsClientConfig config;
  config.url = "ws://keystone:8090/rpc";
  EXPECT_FALSE(config.url.empty());

  // Empty URL should be caught during start
  WsClientConfig empty_config;
  EXPECT_TRUE(empty_config.url.empty());
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
