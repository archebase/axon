// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#include "ws_rpc_client.hpp"

#include <boost/beast/websocket.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <future>
#include <iostream>
#include <random>

#include "../config/task_config.hpp"
#include "../core/sensitive_data_filter.hpp"
#include "rpc_auth.hpp"

// Logging infrastructure
#define AXON_LOG_COMPONENT "ws_rpc_client"
#include <axon_log_init.hpp>
#include <axon_log_macros.hpp>

using axon::logging::kv;

namespace axon {
namespace recorder {

namespace {

nlohmann::json qos_config_to_json(const RosQosConfig& qos) {
  nlohmann::json out = nlohmann::json::object();
  if (qos.mode.has_value()) {
    out["mode"] = *qos.mode;
  } else if (qos.auto_mode) {
    out["mode"] = "auto";
  }
  if (qos.depth_auto) {
    out["depth"] = "auto";
  }
  if (qos.depth.has_value()) {
    out["depth"] = *qos.depth;
  }
  if (qos.reliability.has_value()) {
    out["reliability"] = *qos.reliability;
  }
  if (qos.durability.has_value()) {
    out["durability"] = *qos.durability;
  }
  if (qos.history.has_value()) {
    out["history"] = *qos.history;
  }
  return out;
}

}  // namespace

bool resolve_ws_client_auth_config(
  const WsClientConfig& input, WsClientConfig* resolved, std::string* error_message
) {
  if (resolved == nullptr) {
    if (error_message != nullptr) {
      *error_message = "WebSocket auth config output pointer is null";
    }
    return false;
  }

  *resolved = input;
  std::string resolved_token;
  std::string error;
  if (!resolve_auth_token_config(
        input.auth_token, input.auth_token_file, false, &resolved_token, &error
      )) {
    if (error_message != nullptr) {
      *error_message = "WebSocket " + error;
    }
    return false;
  }
  resolved->auth_token = std::move(resolved_token);
  if (error_message != nullptr) {
    error_message->clear();
  }
  return true;
}

WsRpcClient::WsRpcClient(net::io_context& ioc, const WsClientConfig& config)
    : config_(config)
    , strand_(net::make_strand(ioc))
    , resolver_(strand_)
    , ws_(strand_)
    , reconnect_timer_(strand_)
    , ping_timer_(strand_)
    , ping_timeout_timer_(strand_) {
  // Set up control callback for pong handling.
  ws_.control_callback([this](beast::websocket::frame_type type, beast::string_view) {
    if (type == beast::websocket::frame_type::pong) {
      net::dispatch(strand_, [this]() {
        this->on_pong();
      });
    }
  });
}

WsRpcClient::~WsRpcClient() {
  stop();
}

void WsRpcClient::start() {
  stopped_ = false;
  net::post(strand_, [this]() {
    if (stopped_) {
      return;
    }
    connected_ = false;
    reconnect_attempt_ = 0;
    reconnect_scheduled_ = false;
    state_ = ConnectionState::kIdle;
    do_resolve();
  });
}

void WsRpcClient::stop() {
  if (stopped_.exchange(true)) {
    return;
  }

  if (!connected_.load() && state_ == ConnectionState::kStopped) {
    return;
  }

  auto cleanup = [this]() {
    stopped_ = true;
    connected_ = false;
    reconnect_scheduled_ = false;
    state_ = ConnectionState::kStopped;
    reconnect_timer_.cancel();
    ping_timer_.cancel();
    ping_timeout_timer_.cancel();
    ping_pending_ = false;

    beast::error_code ec;
    if (ws_.is_open()) {
      ws_.close(beast::websocket::close_code::normal, ec);
    }
    beast::get_lowest_layer(ws_).socket().shutdown(tcp::socket::shutdown_both, ec);
    beast::get_lowest_layer(ws_).socket().close(ec);
  };

  if (strand_.running_in_this_thread()) {
    cleanup();
    return;
  }

  auto done = std::make_shared<std::promise<void>>();
  auto future = done->get_future();
  net::post(strand_, [cleanup, done]() {
    cleanup();
    done->set_value();
  });
  future.wait();
}

bool WsRpcClient::is_connected() const {
  return connected_.load();
}

void WsRpcClient::register_callbacks(const RpcCallbacks& callbacks) {
  callbacks_ = callbacks;
}

nlohmann::json WsRpcClient::get_time_gap_status_json() const {
  std::lock_guard<std::mutex> lock(time_gap_mutex_);
  nlohmann::json j;
  j["enabled"] = config_.time_gap_check_enabled;
  j["warning_threshold_ms"] = config_.time_gap_warning_threshold_ms;
  j["critical_threshold_ms"] = config_.time_gap_critical_threshold_ms;
  j["max_round_trip_ms"] = config_.time_gap_max_round_trip_ms;
  j["stale_after_ms"] = config_.time_gap_stale_after_ms;

  if (!config_.time_gap_check_enabled) {
    j["status"] = "disabled";
    j["reliable"] = false;
    j["offset_ms"] = nullptr;
    j["absolute_offset_ms"] = nullptr;
    j["round_trip_ms"] = nullptr;
    j["checked_at_ms"] = 0;
    j["reason"] = "time-gap check disabled";
    return j;
  }

  if (!time_gap_has_sample_) {
    j["status"] = "unreliable";
    j["reliable"] = false;
    j["offset_ms"] = nullptr;
    j["absolute_offset_ms"] = nullptr;
    j["round_trip_ms"] = nullptr;
    j["checked_at_ms"] = 0;
    j["reason"] = time_gap_reason_;
    return j;
  }

  std::string status = time_gap_status_;
  bool reliable = time_gap_reliable_;
  std::string reason = time_gap_reason_;
  const int64_t now_ms = now_epoch_ms();
  if (config_.time_gap_stale_after_ms > 0 &&
      now_ms - time_gap_checked_at_ms_ > config_.time_gap_stale_after_ms) {
    status = "unreliable";
    reliable = false;
    reason = "last Keystone time-gap check is stale";
  }

  j["status"] = status;
  j["reliable"] = reliable;
  if (time_gap_has_offset_) {
    j["offset_ms"] = time_gap_offset_ms_;
    j["absolute_offset_ms"] = std::llabs(time_gap_offset_ms_);
  } else {
    j["offset_ms"] = nullptr;
    j["absolute_offset_ms"] = nullptr;
  }
  if (time_gap_has_round_trip_) {
    j["round_trip_ms"] = time_gap_round_trip_ms_;
  } else {
    j["round_trip_ms"] = nullptr;
  }
  j["checked_at_ms"] = time_gap_checked_at_ms_;
  j["reason"] = reason;
  return j;
}

void WsRpcClient::observe_keystone_time_gap_for_test(const nlohmann::json& msg) {
  observe_keystone_time_gap(msg);
}

void WsRpcClient::send_state_update(
  RecorderState from, RecorderState to, const std::string& task_id
) {
  nlohmann::json msg;
  msg["type"] = "state_update";
  msg["timestamp"] = std::chrono::duration_cast<std::chrono::milliseconds>(
                       std::chrono::system_clock::now().time_since_epoch()
  )
                       .count();

  nlohmann::json data;
  data["previous"] = state_to_string(from);
  data["current"] = state_to_string(to);
  if (!task_id.empty()) {
    data["task_id"] = task_id;
  }
  msg["data"] = data;

  send_message(msg);
}

void WsRpcClient::send_config_update(const TaskConfig& config) {
  nlohmann::json resolved_topics;
  if (callbacks_.list_resolved_topics) {
    try {
      resolved_topics = callbacks_.list_resolved_topics();
    } catch (const std::exception& e) {
      AXON_LOG_WARN("Failed to collect resolved topics for config update" << kv("error", e.what()));
    }
  }

  send_message(build_ws_config_applied_message(config, resolved_topics));
}

nlohmann::json build_ws_config_applied_message(
  const TaskConfig& config, const nlohmann::json& resolved_topics
) {
  nlohmann::json msg;
  msg["type"] = "config_applied";
  msg["timestamp"] = std::chrono::duration_cast<std::chrono::milliseconds>(
                       std::chrono::system_clock::now().time_since_epoch()
  )
                       .count();

  // Include identity and recording-context fields so keystone / monitoring
  // clients can confirm the full config was accepted.  Sensitive fields
  // (callback URLs, user_token) are intentionally omitted.
  nlohmann::json data;
  data["task_id"] = config.task_id;
  if (!config.device_id.empty()) {
    data["device_id"] = config.device_id;
  }
  if (!config.data_collector_id.empty()) {
    data["data_collector_id"] = config.data_collector_id;
  }
  if (!config.order_id.empty()) {
    data["order_id"] = config.order_id;
  }
  if (!config.operator_name.empty()) {
    data["operator_name"] = config.operator_name;
  }
  if (!config.scene.empty()) {
    data["scene"] = config.scene;
  }
  if (!config.subscene.empty()) {
    data["subscene"] = config.subscene;
  }
  if (!config.skills.empty()) {
    data["skills"] = config.skills;
  }
  if (!config.factory.empty()) {
    data["factory"] = config.factory;
  }
  if (!config.topics.empty()) {
    data["topics"] = config.topics;
  }
  if (!config.topic_qos.empty()) {
    nlohmann::json topic_qos = nlohmann::json::array();
    for (const auto& item : config.topic_qos) {
      topic_qos.push_back({{"name", item.topic_name}, {"qos", qos_config_to_json(item.qos)}});
    }
    data["topic_qos"] = topic_qos;
  }
  if (!resolved_topics.is_null()) {
    data["resolved_topics"] = resolved_topics;
    if (resolved_topics.is_array()) {
      data["resolved_topic_count"] = resolved_topics.size();
    }
  }
  msg["data"] = data;
  return msg;
}

void WsRpcClient::do_resolve() {
  if (stopped_) {
    return;
  }
  if (state_ == ConnectionState::kResolving || state_ == ConnectionState::kConnecting ||
      state_ == ConnectionState::kHandshaking || state_ == ConnectionState::kOpen) {
    return;
  }

  state_ = ConnectionState::kResolving;

  std::string host, port, path;
  if (!parse_url(config_.url, host, port, path)) {
    AXON_LOG_ERROR("Invalid WebSocket URL" << kv("url", config_.url));
    schedule_reconnect();
    return;
  }

  AXON_LOG_INFO("Resolving WebSocket server" << kv("host", host) << kv("port", port));

  resolver_.async_resolve(host, port, beast::bind_front_handler(&WsRpcClient::on_resolve, this));
}

void WsRpcClient::on_resolve(beast::error_code ec, tcp::resolver::results_type results) {
  if (stopped_) {
    return;
  }

  if (ec) {
    state_ = ConnectionState::kIdle;
    AXON_LOG_ERROR("WebSocket resolve error" << kv("error", ec.message()));
    schedule_reconnect();
    return;
  }

  do_connect(results);
}

void WsRpcClient::do_connect(tcp::resolver::results_type results) {
  if (stopped_) {
    return;
  }

  state_ = ConnectionState::kConnecting;

  beast::error_code ec;
  beast::get_lowest_layer(ws_).socket().close(ec);

  AXON_LOG_INFO("Connecting to WebSocket server");

  beast::get_lowest_layer(ws_).async_connect(
    results, beast::bind_front_handler(&WsRpcClient::on_connect, this)
  );
}

void WsRpcClient::on_connect(beast::error_code ec, tcp::endpoint endpoint) {
  if (stopped_) {
    return;
  }

  if (ec) {
    state_ = ConnectionState::kIdle;
    AXON_LOG_ERROR("WebSocket connect error" << kv("error", ec.message()));
    schedule_reconnect();
    return;
  }

  (void)endpoint;

  do_handshake();
}

void WsRpcClient::do_handshake() {
  if (stopped_) {
    return;
  }

  state_ = ConnectionState::kHandshaking;

  std::string host, port, path;
  parse_url(config_.url, host, port, path);

  AXON_LOG_INFO("Performing WebSocket handshake" << kv("host", host) << kv("path", path));

  // Set authorization header if token is provided
  if (!config_.auth_token.empty()) {
    ws_.set_option(
      beast::websocket::stream_base::decorator([this](beast::websocket::request_type& req) {
        req.set(beast::http::field::authorization, "Bearer " + config_.auth_token);
      })
    );
  }

  ws_.async_handshake(host, path, beast::bind_front_handler(&WsRpcClient::on_handshake, this));
}

void WsRpcClient::on_handshake(beast::error_code ec) {
  if (stopped_) {
    return;
  }

  if (ec) {
    state_ = ConnectionState::kIdle;
    AXON_LOG_ERROR("WebSocket handshake error" << kv("error", ec.message()));
    schedule_reconnect();
    return;
  }

  AXON_LOG_INFO("WebSocket connected successfully");
  connected_ = true;
  ping_pending_ = false;
  reconnect_attempt_ = 0;
  reconnect_scheduled_ = false;
  state_ = ConnectionState::kOpen;

  // Send an initial state snapshot after connection/reconnection.
  // This allows server-side state to converge immediately even without
  // a new transition event right after handshake.
  if (callbacks_.get_state) {
    const RecorderState current_state = string_to_state(callbacks_.get_state());
    std::string task_id;
    if (callbacks_.get_task_config) {
      const TaskConfig* task_config = callbacks_.get_task_config();
      if (task_config && !task_config->task_id.empty()) {
        task_id = task_config->task_id;
      }
    }
    send_state_update(current_state, current_state, task_id);
  }

  // Start ping timer for keepalive
  start_ping_timer();

  // Flush outbound queue (including messages queued while disconnected)
  net::post(strand_, [this]() {
    this->do_write();
  });

  // Start reading messages
  do_read();
}

void WsRpcClient::do_read() {
  if (stopped_ || !connected_) {
    return;
  }

  ws_.async_read(read_buffer_, beast::bind_front_handler(&WsRpcClient::on_read, this));
}

void WsRpcClient::on_read(beast::error_code ec, std::size_t bytes) {
  if (ec) {
    AXON_LOG_ERROR("WebSocket read error" << kv("error", ec.message()));
    on_disconnect(ec);
    return;
  }

  std::string data = beast::buffers_to_string(read_buffer_.data());
  read_buffer_.consume(read_buffer_.size());

  AXON_LOG_DEBUG("Received WebSocket message" << kv("bytes", bytes));

  try {
    auto json = nlohmann::json::parse(data);
    observe_keystone_time_gap(json);
    handle_server_message(json);
  } catch (const std::exception& e) {
    AXON_LOG_ERROR("Failed to parse WebSocket message" << kv("error", e.what()));
  }

  // Continue reading
  do_read();
}

void WsRpcClient::do_write() {
  if (stopped_ || !connected_) {
    return;
  }

  if (writing_) {
    return;
  }

  std::lock_guard<std::mutex> lock(write_mutex_);
  if (write_queue_.empty()) {
    return;
  }

  writing_ = true;
  auto msg = std::make_shared<std::string>(std::move(write_queue_.front()));
  write_queue_.pop();

  ws_.async_write(net::buffer(*msg), [this, msg](beast::error_code ec, std::size_t bytes) {
    this->on_write(ec, bytes);
  });
}

void WsRpcClient::on_write(beast::error_code ec, std::size_t bytes) {
  writing_ = false;

  if (ec) {
    AXON_LOG_ERROR("WebSocket write error" << kv("error", ec.message()));
    on_disconnect(ec);
    return;
  }

  (void)bytes;  // Unused

  std::lock_guard<std::mutex> lock(write_mutex_);
  if (!write_queue_.empty()) {
    net::post(strand_, [this]() {
      this->do_write();
    });
  }
}

void WsRpcClient::handle_server_message(const nlohmann::json& msg) {
  // Check if this is an RPC request
  if (!msg.contains("action") || !msg.contains("request_id")) {
    AXON_LOG_WARN("Invalid RPC message format" << kv("msg", redact_sensitive_json(msg).dump()));
    return;
  }

  std::string action = msg["action"].get<std::string>();
  std::string request_id = msg["request_id"].get<std::string>();
  nlohmann::json params = msg.value("params", nlohmann::json::object());

  AXON_LOG_INFO("Received RPC command" << kv("action", action) << kv("request_id", request_id));

  RpcResponse response;

  // Handle each action using the shared RPC handlers
  if (action == "config") {
    response = handle_rpc_config(callbacks_, params);
  } else if (action == "begin") {
    response = handle_rpc_begin(callbacks_, params);
  } else if (action == "pause") {
    response = handle_rpc_pause(callbacks_, params);
  } else if (action == "resume") {
    response = handle_rpc_resume(callbacks_, params);
  } else if (action == "finish") {
    response = handle_rpc_finish(callbacks_, params);
  } else if (action == "cancel") {
    response = handle_rpc_cancel(callbacks_, params);
  } else if (action == "clear") {
    response = handle_rpc_clear(callbacks_, params);
  } else if (action == "quit") {
    response = handle_rpc_quit(callbacks_, params);
  } else if (action == "get_state") {
    response = handle_rpc_get_state(callbacks_, params);
  } else if (action == "get_stats") {
    response = handle_rpc_get_stats(callbacks_, params);
  } else if (action == "get_status") {
    response = handle_rpc_get_status(callbacks_, params);
  } else if (action == "get_drop_stats") {
    response = handle_rpc_get_drop_stats(callbacks_, params);
  } else if (action == "get_latency_stats") {
    response = handle_rpc_get_latency_stats(callbacks_, params);
  } else if (action == "list_tasks") {
    response = handle_rpc_list_tasks(callbacks_, params);
  } else if (action == "get_task_status") {
    response = handle_rpc_get_task_status(callbacks_, params);
  } else if (action == "begin_batch") {
    response = handle_rpc_batch_begin(callbacks_, params);
  } else if (action == "finish_batch") {
    response = handle_rpc_batch_finish(callbacks_, params);
  } else if (action == "cancel_batch") {
    response = handle_rpc_batch_cancel(callbacks_, params);
  } else if (action == "list_resolved_topics") {
    response = handle_rpc_list_resolved_topics(callbacks_, params);
  } else if (action == "subscribe_topic") {
    response = handle_rpc_subscribe_topic(callbacks_, params);
  } else if (action == "unsubscribe_topic") {
    response = handle_rpc_unsubscribe_topic(callbacks_, params);
  } else if (action == "get_log_levels") {
    response = handle_rpc_get_log_levels(callbacks_, params);
  } else if (action == "set_log_levels") {
    response = handle_rpc_set_log_levels(callbacks_, params);
  } else if (action == "test") {
    response = handle_rpc_test(callbacks_, params);
  } else {
    response.success = false;
    response.message = "Unknown action: " + action;
  }

  // Send response
  send_rpc_response(request_id, response);
}

void WsRpcClient::observe_keystone_time_gap(const nlohmann::json& msg) {
  if (!config_.time_gap_check_enabled) {
    return;
  }

  const int64_t local_ms = now_epoch_ms();
  const auto remote_ms = extract_message_timestamp_ms(msg);
  const auto round_trip_ms = extract_round_trip_ms(msg, local_ms);
  std::string status;
  bool reliable = false;
  bool has_offset = false;
  int64_t offset_ms = 0;
  std::string reason;

  if (!remote_ms.has_value()) {
    status = "unreliable";
    reason = "Keystone message has no timestamp";
  } else {
    offset_ms = local_ms - remote_ms.value();
    has_offset = true;
    const int64_t absolute_offset_ms = std::llabs(offset_ms);
    reliable = true;
    reason = "ok";
    if (round_trip_ms.has_value() && config_.time_gap_max_round_trip_ms > 0 &&
        round_trip_ms.value() > config_.time_gap_max_round_trip_ms) {
      status = "unreliable";
      reliable = false;
      reason = "round trip time exceeded reliability threshold";
    } else if (absolute_offset_ms >= config_.time_gap_critical_threshold_ms) {
      status = "critical";
      reason = "clock offset reached critical threshold";
    } else if (absolute_offset_ms >= config_.time_gap_warning_threshold_ms) {
      status = "warning";
      reason = "clock offset reached warning threshold";
    } else {
      status = "normal";
    }
  }

  bool should_log = false;
  {
    std::lock_guard<std::mutex> lock(time_gap_mutex_);
    time_gap_has_sample_ = true;
    time_gap_reliable_ = reliable;
    time_gap_has_offset_ = has_offset;
    time_gap_has_round_trip_ = round_trip_ms.has_value();
    time_gap_offset_ms_ = offset_ms;
    time_gap_round_trip_ms_ = round_trip_ms.value_or(0);
    time_gap_checked_at_ms_ = local_ms;
    time_gap_status_ = status;
    time_gap_reason_ = reason;
    should_log = last_logged_time_gap_status_ != status;
    if (should_log) {
      last_logged_time_gap_status_ = status;
    }
  }

  if (should_log) {
    if (status == "critical") {
      AXON_LOG_ERROR(
        "Keystone time-gap check critical"
        << kv("offset_ms", offset_ms) << kv("threshold_ms", config_.time_gap_critical_threshold_ms)
      );
    } else if (status == "warning") {
      AXON_LOG_WARN(
        "Keystone time-gap check warning"
        << kv("offset_ms", offset_ms) << kv("threshold_ms", config_.time_gap_warning_threshold_ms)
      );
    } else if (status == "unreliable") {
      AXON_LOG_WARN("Keystone time-gap check unreliable" << kv("reason", reason));
    } else {
      AXON_LOG_INFO("Keystone time-gap check normal" << kv("offset_ms", offset_ms));
    }
  }
}

std::optional<int64_t> WsRpcClient::extract_message_timestamp_ms(const nlohmann::json& msg) const {
  const char* keys[] = {"timestamp_ms", "server_time_ms", "keystone_time_ms", "timestamp"};
  for (const char* key : keys) {
    if (!msg.contains(key)) {
      continue;
    }
    const auto& value = msg.at(key);
    if (value.is_number_integer()) {
      return value.get<int64_t>();
    }
    if (value.is_number_float()) {
      return static_cast<int64_t>(value.get<double>());
    }
    if (value.is_string()) {
      try {
        size_t parsed = 0;
        const int64_t result = std::stoll(value.get<std::string>(), &parsed);
        if (parsed == value.get<std::string>().size()) {
          return result;
        }
      } catch (const std::exception&) {
      }
    }
  }
  return std::nullopt;
}

std::optional<int64_t> WsRpcClient::extract_round_trip_ms(
  const nlohmann::json& msg, int64_t local_ms
) const {
  const char* direct_keys[] = {
    "round_trip_ms", "rtt_ms", "request_round_trip_ms", "time_gap_round_trip_ms"
  };
  for (const char* key : direct_keys) {
    if (!msg.contains(key)) {
      continue;
    }
    const auto& value = msg.at(key);
    int64_t round_trip_ms = -1;
    if (value.is_number_integer()) {
      round_trip_ms = value.get<int64_t>();
    } else if (value.is_number_float()) {
      round_trip_ms = static_cast<int64_t>(value.get<double>());
    } else if (value.is_string()) {
      try {
        size_t parsed = 0;
        const std::string text = value.get<std::string>();
        round_trip_ms = std::stoll(text, &parsed);
        if (parsed != text.size()) {
          round_trip_ms = -1;
        }
      } catch (const std::exception&) {
        round_trip_ms = -1;
      }
    }
    if (round_trip_ms >= 0) {
      return round_trip_ms;
    }
  }

  const char* sent_keys[] = {"client_sent_at_ms", "request_sent_at_ms", "sent_at_ms"};
  for (const char* key : sent_keys) {
    if (!msg.contains(key)) {
      continue;
    }
    const auto& value = msg.at(key);
    std::optional<int64_t> sent_ms;
    if (value.is_number_integer()) {
      sent_ms = value.get<int64_t>();
    } else if (value.is_number_float()) {
      sent_ms = static_cast<int64_t>(value.get<double>());
    } else if (value.is_string()) {
      try {
        size_t parsed = 0;
        const std::string text = value.get<std::string>();
        const int64_t parsed_ms = std::stoll(text, &parsed);
        if (parsed == text.size()) {
          sent_ms = parsed_ms;
        }
      } catch (const std::exception&) {
      }
    }
    if (sent_ms.has_value() && local_ms >= sent_ms.value()) {
      return local_ms - sent_ms.value();
    }
  }

  return std::nullopt;
}

int64_t WsRpcClient::now_epoch_ms() const {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
           std::chrono::system_clock::now().time_since_epoch()
  )
    .count();
}

void WsRpcClient::send_rpc_response(const std::string& request_id, const RpcResponse& response) {
  nlohmann::json msg;
  msg["type"] = "rpc_response";
  msg["request_id"] = request_id;
  msg["success"] = response.success;
  msg["message"] = response.message;
  if (!response.data.is_null()) {
    msg["data"] = response.data;
  }

  send_message(msg);
}

void WsRpcClient::send_message(const nlohmann::json& msg) {
  {
    std::lock_guard<std::mutex> lock(write_mutex_);
    write_queue_.push(msg.dump());
  }
  net::post(strand_, [this]() {
    this->do_write();
  });
}

void WsRpcClient::on_disconnect(beast::error_code ec) {
  net::dispatch(strand_, [this, ec]() {
    if (stopped_) {
      return;
    }

    if (!connected_.exchange(false) && state_ == ConnectionState::kIdle) {
      return;
    }

    ping_timer_.cancel();
    ping_timeout_timer_.cancel();
    ping_pending_ = false;

    beast::error_code close_ec;
    if (ws_.is_open()) {
      ws_.close(beast::websocket::close_code::normal, close_ec);
    }
    beast::get_lowest_layer(ws_).socket().shutdown(tcp::socket::shutdown_both, close_ec);
    beast::get_lowest_layer(ws_).socket().close(close_ec);

    state_ = ConnectionState::kIdle;

    AXON_LOG_WARN("WebSocket disconnected" << kv("error", ec.message()));

    schedule_reconnect();
  });
}

void WsRpcClient::schedule_reconnect() {
  if (stopped_ || state_ == ConnectionState::kStopped) {
    return;
  }
  if (reconnect_scheduled_) {
    return;
  }

  reconnect_scheduled_ = true;

  // Calculate delay with exponential backoff
  long long delay = static_cast<long long>(config_.reconnect_initial_delay_ms);
  delay = static_cast<long long>(
    delay * std::pow(config_.reconnect_backoff_multiplier, reconnect_attempt_)
  );
  delay = std::min(delay, static_cast<long long>(config_.reconnect_max_delay_ms));

  // Add jitter
  if (config_.reconnect_jitter_factor > 0) {
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> dis(
      -config_.reconnect_jitter_factor, config_.reconnect_jitter_factor
    );
    auto jitter = static_cast<long long>(delay * dis(gen));
    delay += jitter;
  }

  delay = std::max(100LL, delay);  // Minimum 100ms

  ++reconnect_attempt_;

  AXON_LOG_INFO(
    "Scheduling WebSocket reconnect" << kv("delay_ms", delay) << kv("attempt", reconnect_attempt_)
  );

  reconnect_timer_.expires_after(std::chrono::milliseconds(delay));
  reconnect_timer_.async_wait([this](beast::error_code ec) {
    reconnect_scheduled_ = false;
    if (ec || stopped_) {
      return;
    }
    do_resolve();
  });
}

void WsRpcClient::start_ping_timer() {
  if (config_.ping_interval_ms <= 0) {
    return;  // Ping disabled
  }

  ping_timer_.expires_after(std::chrono::milliseconds(config_.ping_interval_ms));
  ping_timer_.async_wait([this](beast::error_code ec) {
    if (ec || stopped_ || !connected_) {
      return;
    }

    if (ping_pending_.load()) {
      return;
    }

    const bool wait_for_pong = config_.ping_timeout_ms > 0;
    if (wait_for_pong) {
      ping_pending_ = true;
    }

    // Send ping frame. The completion only means the ping was written; liveness
    // is confirmed by the control callback receiving a pong.
    ws_.async_ping(beast::websocket::ping_data{}, [this](beast::error_code ping_ec) {
      if (ping_ec) {
        AXON_LOG_WARN("WebSocket ping failed" << kv("error", ping_ec.message()));
        ping_timeout_timer_.cancel();
        ping_pending_ = false;
        on_disconnect(ping_ec);
        return;
      }
      if (config_.ping_timeout_ms > 0) {
        if (ping_pending_.load()) {
          start_ping_timeout_timer();
        }
      } else {
        start_ping_timer();
      }
    });
  });
}

void WsRpcClient::start_ping_timeout_timer() {
  ping_timeout_timer_.expires_after(std::chrono::milliseconds(config_.ping_timeout_ms));
  ping_timeout_timer_.async_wait([this](beast::error_code ec) {
    if (ec || stopped_ || !connected_) {
      return;
    }

    if (!ping_pending_.exchange(false)) {
      return;
    }

    AXON_LOG_WARN("WebSocket pong timeout" << kv("timeout_ms", config_.ping_timeout_ms));
    beast::error_code timeout_ec = net::error::timed_out;
    on_disconnect(timeout_ec);
  });
}

void WsRpcClient::on_pong() {
  if (stopped_ || !connected_) {
    return;
  }

  if (!ping_pending_.exchange(false)) {
    return;
  }

  ping_timeout_timer_.cancel();
  start_ping_timer();
}

bool WsRpcClient::parse_url(
  const std::string& url, std::string& host, std::string& port, std::string& path
) {
  // Parse URL: ws://host:port/path or wss://host:port/path
  std::string::size_type proto_end = url.find("://");
  if (proto_end == std::string::npos) {
    return false;
  }

  std::string proto = url.substr(0, proto_end);
  if (proto != "ws" && proto != "wss") {
    return false;
  }

  std::string::size_type host_start = proto_end + 3;
  std::string::size_type path_start = url.find('/', host_start);

  std::string host_port;
  if (path_start != std::string::npos) {
    host_port = url.substr(host_start, path_start - host_start);
    path = url.substr(path_start);
  } else {
    host_port = url.substr(host_start);
    path = "/";
  }

  // Parse host:port
  std::string::size_type colon_pos = host_port.find(':');
  if (colon_pos != std::string::npos) {
    host = host_port.substr(0, colon_pos);
    port = host_port.substr(colon_pos + 1);
  } else {
    host = host_port;
    port = (proto == "wss") ? "443" : "80";
  }

  return true;
}

}  // namespace recorder
}  // namespace axon
