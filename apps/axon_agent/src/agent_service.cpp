// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#include "agent_service.hpp"

#include <boost/asio/connect.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/version.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <ctime>
#include <exception>
#include <fstream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <unistd.h>
#include <utility>
#include <vector>

#ifndef AXON_AGENT_VERSION
#define AXON_AGENT_VERSION "0.5.0"
#endif

namespace axon {
namespace agent {

namespace {

namespace asio = boost::asio;
namespace beast = boost::beast;
namespace http = beast::http;
using tcp = asio::ip::tcp;

struct RecorderRpcEndpoint {
  bool configured = false;
  bool queryable = false;
  std::string mode = "http_server";
  std::string bind_host = "0.0.0.0";
  std::string connect_host = "127.0.0.1";
  std::string auth_token;
  std::string auth_token_source;
  std::filesystem::path auth_token_file;
  std::filesystem::path config_path;
  std::uint16_t port = 8080;
  std::string url;
  std::string error;
};

std::string path_string(const std::filesystem::path& path) {
  return path.lexically_normal().string();
}

std::string trim_copy(std::string value) {
  const auto is_space = [](unsigned char c) {
    return std::isspace(c) != 0;
  };
  const auto first = std::find_if_not(value.begin(), value.end(), is_space);
  const auto last = std::find_if_not(value.rbegin(), value.rend(), is_space).base();
  if (first >= last) {
    return "";
  }
  return std::string(first, last);
}

std::string read_auth_token_file(const std::filesystem::path& path, std::string& error) {
  std::ifstream input(path, std::ios::binary);
  if (!input.good()) {
    error = "failed to read recorder auth token file: " + path_string(path);
    return "";
  }

  std::ostringstream buffer;
  buffer << input.rdbuf();
  auto token = trim_copy(buffer.str());
  if (token.empty()) {
    error = "recorder auth token file is empty: " + path_string(path);
  }
  return token;
}

std::filesystem::path resolve_config_relative_path(
  const std::filesystem::path& config_path, const std::string& value
) {
  const std::filesystem::path path(value);
  return path.is_absolute() ? path : config_path.parent_path() / path;
}

std::string now_iso8601() {
  const auto now = std::chrono::system_clock::now();
  const std::time_t time = std::chrono::system_clock::to_time_t(now);
  std::tm tm{};
  gmtime_r(&time, &tm);

  char buffer[32];
  std::strftime(buffer, sizeof(buffer), "%Y-%m-%dT%H:%M:%SZ", &tm);
  return buffer;
}

std::string connect_host_for_bind_host(const std::string& host) {
  if (host.empty() || host == "0.0.0.0" || host == "*" || host == "::") {
    return "127.0.0.1";
  }
  return host;
}

std::string endpoint_url(
  const std::string& host, std::uint16_t port, const std::string& rpc_path = "/rpc/state"
) {
  std::ostringstream stream;
  stream << "http://" << host << ":" << port << rpc_path;
  return stream.str();
}

std::string join_strings(const std::vector<std::string>& items, const std::string& delimiter) {
  std::ostringstream stream;
  for (std::size_t i = 0; i < items.size(); ++i) {
    if (i > 0) {
      stream << delimiter;
    }
    stream << items[i];
  }
  return stream.str();
}

std::size_t optional_tail_bytes(const nlohmann::json& params) {
  constexpr std::size_t kDefaultTailBytes = 64 * 1024;
  constexpr std::size_t kMaxTailBytes = 4 * 1024 * 1024;

  if (!params.contains("tail_bytes") || params["tail_bytes"].is_null()) {
    return kDefaultTailBytes;
  }
  if (!params["tail_bytes"].is_number_unsigned()) {
    throw std::runtime_error("tail_bytes must be an unsigned integer");
  }

  const auto tail_bytes = params["tail_bytes"].get<std::size_t>();
  if (tail_bytes > kMaxTailBytes) {
    throw std::runtime_error("tail_bytes exceeds max limit: 4194304");
  }
  return tail_bytes;
}

std::filesystem::path resolve_profile_path(const RobotProfile& profile, const std::string& value) {
  const std::filesystem::path path(value);
  return path.is_absolute() ? path : profile.root_dir / path;
}

std::filesystem::path resolve_state_path(
  const std::filesystem::path& state_dir, const std::string& value
) {
  const std::filesystem::path path(value);
  return path.is_absolute() ? path : state_dir / path;
}

RecorderRpcEndpoint load_recorder_rpc_endpoint(const std::filesystem::path& recorder_yaml) {
  RecorderRpcEndpoint endpoint;
  endpoint.config_path = recorder_yaml;

  if (!std::filesystem::exists(recorder_yaml)) {
    endpoint.error = "recorder config not found: " + path_string(recorder_yaml);
    return endpoint;
  }

  endpoint.configured = true;
  try {
    const auto yaml = YAML::LoadFile(path_string(recorder_yaml));
    if (yaml["rpc"] && yaml["rpc"]["mode"]) {
      endpoint.mode = yaml["rpc"]["mode"].as<std::string>();
    }

    if (yaml["http_server"]) {
      const auto http_server = yaml["http_server"];
      if (http_server["host"]) {
        endpoint.bind_host = http_server["host"].as<std::string>();
      }
      if (http_server["port"]) {
        endpoint.port = http_server["port"].as<std::uint16_t>();
      }
      if (http_server["auth_token"]) {
        endpoint.auth_token = trim_copy(http_server["auth_token"].as<std::string>());
        if (!endpoint.auth_token.empty()) {
          endpoint.auth_token_source = "inline";
        }
      }
      if (http_server["auth_token_file"]) {
        const auto token_file = trim_copy(http_server["auth_token_file"].as<std::string>());
        if (!token_file.empty()) {
          endpoint.auth_token_file = resolve_config_relative_path(recorder_yaml, token_file);
          std::string token_error;
          endpoint.auth_token = read_auth_token_file(endpoint.auth_token_file, token_error);
          endpoint.auth_token_source = "token_file";
          if (!token_error.empty()) {
            endpoint.error = token_error;
          }
        }
      }
    }

    endpoint.connect_host = connect_host_for_bind_host(endpoint.bind_host);
    endpoint.url = endpoint_url(endpoint.connect_host, endpoint.port);

    if (endpoint.mode != "http_server") {
      endpoint.error = "recorder rpc mode is not http_server: " + endpoint.mode;
      return endpoint;
    }
    if (!endpoint.error.empty()) {
      return endpoint;
    }

    endpoint.queryable = true;
    return endpoint;
  } catch (const std::exception& ex) {
    endpoint.error = std::string("failed to parse recorder config: ") + ex.what();
    return endpoint;
  }
}

nlohmann::json fetch_recorder_rpc(
  const RecorderRpcEndpoint& endpoint, std::chrono::milliseconds timeout,
  const std::string& rpc_path
) {
  const auto url = endpoint_url(endpoint.connect_host, endpoint.port, rpc_path);
  nlohmann::json result = {
    {"configured", endpoint.configured},
    {"queryable", endpoint.queryable},
    {"mode", endpoint.mode},
    {"bind_host", endpoint.bind_host},
    {"connect_host", endpoint.connect_host},
    {"port", endpoint.port},
    {"url", url},
    {"rpc_path", rpc_path},
    {"config_path", path_string(endpoint.config_path)},
    {"reachable", false},
    {"auth",
     {
       {"configured", !endpoint.auth_token_source.empty()},
       {"loaded", !endpoint.auth_token.empty()},
       {"source", endpoint.auth_token_source},
       {"token_file",
        endpoint.auth_token_file.empty() ? "" : path_string(endpoint.auth_token_file)},
     }},
  };

  if (!endpoint.error.empty()) {
    result["last_error"] = endpoint.error;
  }
  if (!endpoint.queryable) {
    return result;
  }

  try {
    asio::io_context io_context;
    tcp::resolver resolver(io_context);
    beast::tcp_stream stream(io_context);

    stream.expires_after(timeout);
    const auto resolved = resolver.resolve(endpoint.connect_host, std::to_string(endpoint.port));
    stream.connect(resolved);

    http::request<http::empty_body> request{http::verb::get, rpc_path, 11};
    request.set(http::field::host, endpoint.connect_host + ":" + std::to_string(endpoint.port));
    request.set(http::field::user_agent, "axon-agent/" AXON_AGENT_VERSION);
    if (!endpoint.auth_token.empty()) {
      request.set(http::field::authorization, "Bearer " + endpoint.auth_token);
    }

    http::write(stream, request);

    beast::flat_buffer buffer;
    http::response<http::string_body> response;
    http::read(stream, buffer, response);

    beast::error_code shutdown_ec;
    stream.socket().shutdown(tcp::socket::shutdown_both, shutdown_ec);

    result["http_status"] = response.result_int();
    result["reachable"] = response.result_int() >= 200 && response.result_int() < 400;

    auto parsed = nlohmann::json::parse(response.body(), nullptr, false);
    if (parsed.is_discarded()) {
      result["last_error"] = "recorder " + rpc_path + " returned invalid JSON";
      result["body"] = response.body();
      return result;
    }

    result["response"] = parsed;
    if (parsed.contains("success")) {
      result["success"] = parsed["success"];
    }
    if (parsed.contains("message")) {
      result["message"] = parsed["message"];
    }
    if (parsed.contains("data") && parsed["data"].is_object()) {
      result["data"] = parsed["data"];
      const auto& data = parsed["data"];
      if (data.contains("state")) {
        result["state"] = data["state"];
      }
      if (data.contains("version")) {
        result["version"] = data["version"];
      }
      if (data.contains("running")) {
        result["running"] = data["running"];
      }
      if (data.contains("duration_sec")) {
        result["duration_sec"] = data["duration_sec"];
      }
      if (data.contains("message_count")) {
        result["message_count"] = data["message_count"];
      }
      if (data.contains("bytes_written")) {
        result["bytes_written"] = data["bytes_written"];
      }
    }

    return result;
  } catch (const std::exception& ex) {
    result["last_error"] = ex.what();
    return result;
  }
}

nlohmann::json fetch_recorder_rpc_state(
  const RecorderRpcEndpoint& endpoint, std::chrono::milliseconds timeout
) {
  return fetch_recorder_rpc(endpoint, timeout, "/rpc/state");
}

nlohmann::json build_components_state(const std::optional<RobotProfile>& active_profile) {
  nlohmann::json components = nlohmann::json::object();

  nlohmann::json recorder = {
    {"kind", "managed_process"},
    {"rpc_state", {{"configured", false}, {"queryable", false}, {"reachable", false}}},
  };
  if (active_profile.has_value()) {
    const auto endpoint = load_recorder_rpc_endpoint(active_profile->recorder_yaml);
    recorder["rpc_state"] = fetch_recorder_rpc_state(endpoint, std::chrono::milliseconds(350));
  } else {
    recorder["rpc_state"]["last_error"] = "no active profile selected";
  }
  components["recorder"] = recorder;

  components["transfer"] = {{"kind", "managed_process"}};
  components["robot_startup"] = {{"kind", "managed_process"}};

  return components;
}

}  // namespace

AgentService::AgentService(
  std::filesystem::path profile_root, std::filesystem::path state_dir,
  std::filesystem::path action_manifest_dir, std::filesystem::path action_command_dir
)
    : profile_root_(profile_root)
    , profiles_(std::move(profile_root))
    , actions_(std::move(action_manifest_dir), std::move(action_command_dir))
    , action_executions_(state_dir / "action_executions.json")
    , processes_(state_dir)
    , state_dir_(std::move(state_dir))
    , started_at_iso_(now_iso8601()) {}

bool AgentService::initialize(std::string* error) {
  std::lock_guard<std::mutex> lock(mutex_);

  std::string action_error;
  if (!actions_.load(&action_error)) {
    last_error_ = action_error;
    if (error != nullptr) {
      *error = action_error;
    }
  }

  std::string execution_error;
  if (!action_executions_.load_and_recover(&execution_error)) {
    last_error_ = execution_error;
    if (error != nullptr) {
      *error = execution_error;
    }
    return false;
  }

  if (!profiles_.scan(error)) {
    if (error != nullptr) {
      last_error_ = *error;
    }
    return false;
  }

  std::string restore_error;
  if (!restore_active_profile(&restore_error)) {
    last_error_ = restore_error;
    if (error != nullptr) {
      *error = restore_error;
    }
  }
  return true;
}

RpcResponse AgentService::get_state() {
  RpcResponse response;
  std::optional<RobotProfile> active_profile;
  nlohmann::json active_profile_json;
  nlohmann::json adapter_state;
  nlohmann::json processes_state;
  nlohmann::json action_execution_state;
  std::string last_error;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto* profile = profiles_.active_profile();
    active_profile_json = profiles_.active_profile_to_json();
    adapter_state = adapter_loader_.status_to_json();
    if (profile != nullptr) {
      active_profile = *profile;
      if (adapter_loader_.is_loaded()) {
        adapter_state["runtime"] =
          adapter_loader_.runtime_status_to_json(build_adapter_context(*profile));
      }
    }
    processes_state = processes_.state_to_json();
    action_execution_state = action_executions_.to_json();
    last_error = last_error_;
  }

  const auto uptime = std::chrono::duration_cast<std::chrono::seconds>(
    std::chrono::steady_clock::now() - started_at_
  );
  const nlohmann::json agent_state = {
    {"name", "axon-agent"},
    {"version", AXON_AGENT_VERSION},
    {"state", "running"},
    {"pid", static_cast<int>(getpid())},
    {"started_at", started_at_iso_},
    {"uptime_sec", uptime.count()},
    {"profile_root", path_string(profile_root_)},
    {"state_dir", path_string(state_dir_)},
    {"active_profile_state_file", path_string(active_profile_state_file())},
  };

  response.message = "ok";
  response.data = {
    {"agent", agent_state},
    {"active_profile", active_profile_json},
    {"adapter", adapter_state},
    {"processes", processes_state},
    {"action_executions", action_execution_state},
    {"components", build_components_state(active_profile)},
    {"last_error", last_error},
  };
  return response;
}

RpcResponse AgentService::get_report() {
  std::lock_guard<std::mutex> lock(mutex_);
  RpcResponse response;
  const auto* profile = profiles_.active_profile();
  auto adapter_state = adapter_loader_.status_to_json();
  if (profile != nullptr && adapter_loader_.is_loaded()) {
    adapter_state["runtime"] =
      adapter_loader_.runtime_status_to_json(build_adapter_context(*profile));
  }
  response.message = "ok";
  response.data = {
    {"profiles", profiles_.profiles_to_json()},
    {"active_profile", profiles_.active_profile_to_json()},
    {"adapter", adapter_state},
    {"processes", processes_.state_to_json()},
    {"actions", actions_.to_json()},
    {"action_executions", action_executions_.to_json()},
  };
  return response;
}

RpcResponse AgentService::get_recorder_status() {
  std::optional<RobotProfile> active_profile;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto* profile = profiles_.active_profile();
    if (profile != nullptr) {
      active_profile = *profile;
    }
  }

  if (!active_profile.has_value()) {
    return {
      false,
      "no active profile selected",
      {{"configured", false}, {"queryable", false}, {"reachable", false}}
    };
  }

  const auto endpoint = load_recorder_rpc_endpoint(active_profile->recorder_yaml);
  auto data = fetch_recorder_rpc(endpoint, std::chrono::milliseconds(700), "/rpc/status");
  const bool reachable = data.value("reachable", false);
  const bool success = reachable && data.value("success", false);
  std::string message = data.value("message", std::string());
  if (message.empty()) {
    message = success ? "recorder status fetched"
                      : data.value("last_error", std::string("recorder status unavailable"));
  }
  return {success, message, data};
}

void AgentService::set_action_sync_status_provider(std::function<nlohmann::json()> provider) {
  std::lock_guard<std::mutex> lock(mutex_);
  action_sync_status_provider_ = std::move(provider);
}

RpcResponse AgentService::get_action_sync_status() {
  std::function<nlohmann::json()> provider;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    provider = action_sync_status_provider_;
  }

  if (!provider) {
    return {
      true,
      "action sync disabled",
      {
        {"enabled", false},
        {"running", false},
        {"websocket_enabled", false},
        {"websocket_connected", false},
      },
    };
  }

  try {
    return {true, "action sync status fetched", provider()};
  } catch (const std::exception& ex) {
    return {false, ex.what(), {{"enabled", true}, {"running", false}, {"last_error", ex.what()}}};
  }
}

RpcResponse AgentService::list_actions() {
  std::lock_guard<std::mutex> lock(mutex_);
  RpcResponse response;
  response.message = "actions listed";
  response.data = actions_.to_json();
  return response;
}

std::string AgentService::resolve_robot_id(const std::string& configured_robot_id) {
  if (!configured_robot_id.empty()) {
    return configured_robot_id;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  const auto* profile = profiles_.active_profile();
  if (profile == nullptr) {
    return "";
  }
  return profile->profile_id;
}

nlohmann::json AgentService::build_keystone_action_catalog(const std::string& robot_id) {
  std::lock_guard<std::mutex> lock(mutex_);

  nlohmann::json actions = nlohmann::json::array();
  for (const auto& action : actions_.actions()) {
    actions.push_back({
      {"id", action.id},
      {"title", action.title},
      {"description", action.description},
      {"args_schema", action.args_schema},
      {"timeout_sec", action.timeout_sec},
      {"run_as", action.run_as},
      {"allowed_roles", action.allowed_roles},
      {"requires_approval", action.requires_approval},
    });
  }

  nlohmann::json diagnostics = nlohmann::json::array();
  std::size_t invalid_count = 0;
  for (const auto& diagnostic : actions_.diagnostics()) {
    nlohmann::json item = {
      {"severity", diagnostic.severity},
      {"message", diagnostic.message},
    };
    if (!diagnostic.action_id.empty()) {
      item["action_id"] = diagnostic.action_id;
    }
    diagnostics.push_back(std::move(item));
    if (diagnostic.severity == "error") {
      ++invalid_count;
    }
  }

  return {
    {"schema_version", 1},
    {"robot_id", robot_id},
    {"reported_at", action_execution_now_iso8601()},
    {"agent", {{"name", "axon-agent"}, {"version", AXON_AGENT_VERSION}}},
    {"active_profile", profiles_.active_profile_to_json()},
    {"loaded_count", actions.size()},
    {"invalid_count", invalid_count},
    {"actions", actions},
    {"diagnostics", diagnostics},
  };
}

RpcResponse AgentService::execute_action(const nlohmann::json& params) {
  ActionDefinition action;
  ActionExecutionRecord record;
  nlohmann::json args = nlohmann::json::object();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    try {
      const auto request_id = require_string(params, "request_id");
      const auto action_id = require_string(params, "action_id");
      args = params.contains("args") ? params["args"] : nlohmann::json::object();

      if (auto existing = action_executions_.get(request_id)) {
        ++existing->duplicate_count;
        std::string persist_error;
        if (!action_executions_.upsert(*existing, &persist_error)) {
          last_error_ = persist_error;
          return {false, persist_error, ActionExecutionStore::record_to_json(*existing)};
        }
        auto data = ActionExecutionStore::record_to_json(*existing);
        data["idempotent"] = true;
        const auto existing_args = existing->args.dump();
        const bool can_compare_args = existing_args.find("[REDACTED]") == std::string::npos;
        data["request_mismatch"] =
          existing->action_id != action_id || (can_compare_args && existing_args != args.dump());
        return {true, "duplicate request_id; returning existing action execution", data};
      }

      record.request_id = request_id;
      record.action_id = action_id;
      record.args = args;
      record.queued_at = action_execution_now_iso8601();
      if (params.contains("expires_at") && !params["expires_at"].is_string()) {
        record.status = "rejected";
        record.finished_at = action_execution_now_iso8601();
        record.error_summary = "expires_at must be a string";
        std::string persist_error;
        if (!action_executions_.upsert(record, &persist_error)) {
          last_error_ = persist_error;
          return {false, persist_error, ActionExecutionStore::record_to_json(record)};
        }
        last_error_ = record.error_summary;
        return {false, record.error_summary, ActionExecutionStore::record_to_json(record)};
      }
      record.expires_at =
        params.contains("expires_at") ? params["expires_at"].get<std::string>() : std::string();

      std::string expires_error;
      const bool expired = action_execution_is_expired(record.expires_at, &expires_error);
      if (!expires_error.empty()) {
        record.status = "rejected";
        record.finished_at = action_execution_now_iso8601();
        record.error_summary = expires_error;
        std::string persist_error;
        if (!action_executions_.upsert(record, &persist_error)) {
          last_error_ = persist_error;
          return {false, persist_error, ActionExecutionStore::record_to_json(record)};
        }
        last_error_ = expires_error;
        return {false, expires_error, ActionExecutionStore::record_to_json(record)};
      }
      if (expired) {
        record.status = "expired";
        record.finished_at = action_execution_now_iso8601();
        record.error_summary = "action request expired before execution";
        std::string persist_error;
        if (!action_executions_.upsert(record, &persist_error)) {
          last_error_ = persist_error;
          return {false, persist_error, ActionExecutionStore::record_to_json(record)};
        }
        return {false, record.error_summary, ActionExecutionStore::record_to_json(record)};
      }

      const auto* found = actions_.find_action(action_id);
      if (found == nullptr) {
        const auto error = "action not found: " + action_id;
        record.status = "rejected";
        record.finished_at = action_execution_now_iso8601();
        record.error_summary = error;
        std::string persist_error;
        if (!action_executions_.upsert(record, &persist_error)) {
          last_error_ = persist_error;
          return {false, persist_error, ActionExecutionStore::record_to_json(record)};
        }
        last_error_ = error;
        return {false, error, ActionExecutionStore::record_to_json(record)};
      }
      action = *found;

      std::string validation_error;
      if (!action_executor_.validate_args(action, args, &validation_error)) {
        record.status = "rejected";
        record.finished_at = action_execution_now_iso8601();
        record.error_summary = validation_error;
        std::string persist_error;
        if (!action_executions_.upsert(record, &persist_error)) {
          last_error_ = persist_error;
          return {false, persist_error, ActionExecutionStore::record_to_json(record)};
        }
        last_error_ = validation_error;
        return {false, validation_error, ActionExecutionStore::record_to_json(record)};
      }

      record.status = "running";
      record.started_at = action_execution_now_iso8601();
      std::string persist_error;
      if (!action_executions_.upsert(record, &persist_error)) {
        last_error_ = persist_error;
        return {false, persist_error, ActionExecutionStore::record_to_json(record)};
      }
    } catch (const std::exception& ex) {
      last_error_ = ex.what();
      return {false, ex.what(), nullptr};
    }
  }

  auto result = action_executor_.execute(action, args);
  record.status = result.status == "succeeded" ? "completed" : result.status;
  record.finished_at = action_execution_now_iso8601();
  if (result.exit_code >= 0) {
    record.exit_code = result.exit_code;
  }
  record.error_summary = result.error_summary;
  record.stdout_text = result.stdout_text;
  record.stderr_text = result.stderr_text;
  record.stdout_truncated = result.stdout_truncated;
  record.stderr_truncated = result.stderr_truncated;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::string persist_error;
    if (auto current = action_executions_.get(record.request_id)) {
      record.duplicate_count = std::max(record.duplicate_count, current->duplicate_count);
    }
    if (!action_executions_.upsert(record, &persist_error)) {
      last_error_ = persist_error;
      return {false, persist_error, ActionExecutionStore::record_to_json(record)};
    }
    if (record.status != "completed") {
      last_error_ = record.error_summary.empty() ? "action execution failed" : record.error_summary;
    }
  }

  const bool completed = record.status == "completed";
  return {
    completed,
    completed ? "action completed" : record.error_summary,
    ActionExecutionStore::record_to_json(record)
  };
}

RpcResponse AgentService::list_action_executions() {
  std::lock_guard<std::mutex> lock(mutex_);
  return {true, "action executions listed", action_executions_.to_json()};
}

RpcResponse AgentService::list_profiles() {
  std::lock_guard<std::mutex> lock(mutex_);
  RpcResponse response;
  response.message = "ok";
  response.data = {
    {"profiles", profiles_.profiles_to_json()},
    {"active_profile", profiles_.active_profile_to_json()}
  };
  return response;
}

RpcResponse AgentService::select_profile(const nlohmann::json& params) {
  std::lock_guard<std::mutex> lock(mutex_);
  RpcResponse response;
  try {
    const auto profile_id = require_string(params, "profile_id");
    const auto* target_profile = profiles_.find_profile(profile_id);
    if (target_profile == nullptr) {
      const auto error = "profile not found: " + profile_id;
      last_error_ = error;
      return {false, error, nullptr};
    }

    const auto* current_profile = profiles_.active_profile();
    const bool switching_profile =
      current_profile != nullptr && current_profile->profile_id != target_profile->profile_id;
    if (switching_profile) {
      const auto running_processes = processes_.running_processes();
      if (!running_processes.empty()) {
        const auto error = "cannot switch active profile while processes are running: " +
                           join_strings(running_processes, ", ");
        last_error_ = error;
        return {
          false,
          error,
          {
            {"active_profile", profiles_.active_profile_to_json()},
            {"requested_profile_id", target_profile->profile_id},
            {"running_processes", running_processes},
            {"processes", processes_.state_to_json()},
          },
        };
      }
    }

    std::string error;
    if (!persist_active_profile(*target_profile, &error)) {
      last_error_ = error;
      return {false, error, nullptr};
    }

    if (switching_profile) {
      adapter_loader_.unload();
    }

    if (!profiles_.select_profile(target_profile->profile_id, &error)) {
      last_error_ = error;
      return {false, error, nullptr};
    }

    const auto* profile = profiles_.active_profile();
    if (profile == nullptr) {
      return {false, "active profile is missing after selection", nullptr};
    }

    discover_active_processes(*profile);

    nlohmann::json auto_start = {
      {"enabled", profile->auto_start},
      {"trigger", "profile_select"},
      {"attempted", false},
      {"started", false},
      {"skipped", false},
    };
    if (profile->auto_start) {
      const auto auto_start_response = auto_start_robot_process(*profile, "profile_select");
      auto_start = auto_start_response.data;
      if (!auto_start_response.success) {
        return {
          false,
          "profile selected; " + auto_start_response.message,
          {
            {"active_profile", profiles_.active_profile_to_json()},
            {"adapter", adapter_loader_.status_to_json()},
            {"processes", processes_.state_to_json()},
            {"auto_start", auto_start},
          },
        };
      }
    }

    response.message = "profile selected";
    response.data = {
      {"active_profile", profiles_.active_profile_to_json()},
      {"adapter", adapter_loader_.status_to_json()},
      {"processes", processes_.state_to_json()},
      {"auto_start", auto_start},
    };
    return response;
  } catch (const std::exception& ex) {
    last_error_ = ex.what();
    return {false, ex.what(), nullptr};
  }
}

RpcResponse AgentService::start_process(const nlohmann::json& params) {
  std::lock_guard<std::mutex> lock(mutex_);
  try {
    const auto process_id = require_string(params, "process_id");
    const auto* profile = profiles_.active_profile();
    if (profile == nullptr) {
      return {false, "no active profile selected", nullptr};
    }

    std::string error;
    if (process_id == "robot_startup" &&
        !adapter_loader_.is_loaded_for_profile(profile->profile_id)) {
      if (!adapter_loader_.load(*profile, &error)) {
        last_error_ = error;
        return {false, error, nullptr};
      }
    }

    if (process_id == "robot_startup") {
      return start_robot_process(*profile);
    }

    const auto config = build_process_config(*profile, process_id);
    if (!processes_.start(config, &error)) {
      last_error_ = error;
      return {false, error, nullptr};
    }

    return {
      true,
      "process started",
      {{"process_id", process_id}, {"processes", processes_.state_to_json()}}
    };
  } catch (const std::exception& ex) {
    last_error_ = ex.what();
    return {false, ex.what(), nullptr};
  }
}

RpcResponse AgentService::stop_process(const nlohmann::json& params, bool force) {
  std::lock_guard<std::mutex> lock(mutex_);
  try {
    const auto process_id = require_string(params, "process_id");
    const auto* profile = profiles_.active_profile();
    if (process_id == "robot_startup") {
      if (profile == nullptr) {
        return {false, "no active profile selected", nullptr};
      }
      return stop_robot_process(*profile, force);
    }

    std::string error;
    if (!processes_.stop(process_id, force, &error)) {
      last_error_ = error;
      return {false, error, nullptr};
    }
    return {true, force ? "process force stopped" : "process stopped", processes_.state_to_json()};
  } catch (const std::exception& ex) {
    last_error_ = ex.what();
    return {false, ex.what(), nullptr};
  }
}

RpcResponse AgentService::read_process_log(const nlohmann::json& params) {
  std::lock_guard<std::mutex> lock(mutex_);
  try {
    const auto process_id = require_string(params, "process_id");
    const auto stream = params.value("stream", std::string("stdout"));
    const auto tail_bytes = optional_tail_bytes(params);

    const auto* profile = profiles_.active_profile();
    if (profile != nullptr) {
      discover_active_processes(*profile);
    }

    nlohmann::json output;
    std::string error;
    if (!processes_.read_log(process_id, stream, tail_bytes, &output, &error)) {
      last_error_ = error;
      return {
        false, error, {{"process_id", process_id}, {"stream", stream}, {"tail_bytes", tail_bytes}}
      };
    }

    return {true, "process log read", output};
  } catch (const std::exception& ex) {
    last_error_ = ex.what();
    return {false, ex.what(), nullptr};
  }
}

RpcResponse AgentService::auto_start_robot_process(
  const RobotProfile& profile, const std::string& trigger
) {
  nlohmann::json auto_start = {
    {"enabled", profile.auto_start},
    {"trigger", trigger},
    {"attempted", profile.auto_start},
    {"started", false},
    {"skipped", false},
  };
  if (!profile.auto_start) {
    auto_start["reason"] = "disabled";
    return {true, "auto_start disabled", auto_start};
  }

  std::string error;
  if (!adapter_loader_.is_loaded_for_profile(profile.profile_id) &&
      !adapter_loader_.load(profile, &error)) {
    last_error_ = error;
    auto_start["error"] = error;
    auto_start["adapter"] = adapter_loader_.status_to_json();
    auto_start["processes"] = processes_.state_to_json();
    return {false, "auto_start failed: " + error, auto_start};
  }

  if (processes_.is_process_running("robot_startup")) {
    auto_start["skipped"] = true;
    auto_start["reason"] = "robot_startup already running";
    auto_start["adapter"] = adapter_loader_.status_to_json();
    auto_start["processes"] = processes_.state_to_json();
    return {true, "auto_start skipped: robot_startup already running", auto_start};
  }

  const auto start_response = start_robot_process(profile);
  auto_start["adapter"] = adapter_loader_.status_to_json();
  auto_start["processes"] = processes_.state_to_json();
  if (!start_response.success) {
    auto_start["error"] = start_response.message;
    return {false, "auto_start failed: " + start_response.message, auto_start};
  }

  auto_start["started"] = true;
  return {true, "auto_start started robot_startup", auto_start};
}

RpcResponse AgentService::start_robot_process(const RobotProfile& profile) {
  std::string error;
  const auto context = build_adapter_context(profile);
  if (!adapter_loader_.start(context, &error)) {
    last_error_ = error;
    return {false, "robot adapter start failed: " + error, nullptr};
  }

  const auto config = build_process_config(profile, "robot_startup");
  if (!processes_.start(config, &error)) {
    std::string cleanup_error;
    (void)adapter_loader_.force_stop(context, &cleanup_error);
    last_error_ = error;
    return {false, error, nullptr};
  }

  return {
    true,
    "robot process started",
    {
      {"process_id", "robot_startup"},
      {"adapter", adapter_loader_.status_to_json()},
      {"processes", processes_.state_to_json()},
    },
  };
}

RpcResponse AgentService::stop_robot_process(const RobotProfile& profile, bool force) {
  std::string error;
  if (!adapter_loader_.is_loaded_for_profile(profile.profile_id) &&
      !adapter_loader_.load(profile, &error)) {
    last_error_ = error;
    return {false, error, nullptr};
  }

  const auto context = build_adapter_context(profile);
  if (!force && !adapter_loader_.stop(context, 5000, &error)) {
    last_error_ = error;
    return {false, "robot adapter stop failed: " + error, nullptr};
  }

  if (!processes_.stop("robot_startup", force, &error)) {
    last_error_ = error;
    return {false, error, nullptr};
  }

  if (force) {
    std::string adapter_error;
    (void)adapter_loader_.force_stop(context, &adapter_error);
  }

  return {
    true,
    force ? "robot process force stopped" : "robot process stopped",
    {
      {"process_id", "robot_startup"},
      {"adapter", adapter_loader_.status_to_json()},
      {"processes", processes_.state_to_json()},
    },
  };
}

ManagedProcessConfig AgentService::build_process_config(
  const RobotProfile& profile, const std::string& process_id
) {
  if (process_id == "recorder") {
    return load_yaml_process_config(profile, process_id, profile.recorder_yaml);
  }
  if (process_id == "transfer") {
    return load_yaml_process_config(profile, process_id, profile.transfer_yaml);
  }
  if (process_id == "robot_startup") {
    return load_adapter_process_config(profile, process_id);
  }
  throw std::runtime_error("unknown process_id: " + process_id);
}

ManagedProcessConfig AgentService::load_yaml_process_config(
  const RobotProfile& profile, const std::string& process_id, const std::filesystem::path& yaml_path
) {
  ManagedProcessConfig config;
  config.process_id = process_id;
  config.pid_file = state_dir_ / (profile.profile_id + "_" + process_id + ".pid");
  config.metadata_file = state_dir_ / (profile.profile_id + "_" + process_id + ".json");
  config.working_directory = profile.root_dir;

  if (!std::filesystem::exists(yaml_path)) {
    throw std::runtime_error("missing yaml for process " + process_id + ": " + yaml_path.string());
  }

  const auto yaml = YAML::LoadFile(yaml_path.string());
  const auto process = yaml["process"] ? yaml["process"] : yaml;
  config.executable = process_id == "recorder" ? "axon-recorder" : "axon-transfer";
  config.args = {"--config", yaml_path.string()};
  apply_process_yaml(profile, process, yaml_path, &config);
  return config;
}

ManagedProcessConfig AgentService::load_adapter_process_config(
  const RobotProfile& profile, const std::string& process_id
) {
  ManagedProcessConfig config;
  config.process_id = process_id;
  config.pid_file = state_dir_ / (profile.profile_id + "_" + process_id + ".pid");
  config.metadata_file = state_dir_ / (profile.profile_id + "_" + process_id + ".json");
  config.working_directory = profile.root_dir;

  const auto yaml = YAML::LoadFile(profile.adapter_yaml.string());
  const auto process = yaml["managed_processes"] && yaml["managed_processes"][process_id]
                         ? yaml["managed_processes"][process_id]
                         : YAML::Node();
  if (!process) {
    throw std::runtime_error("adapter.yaml does not declare managed_processes." + process_id);
  }

  apply_process_yaml(profile, process, profile.adapter_yaml, &config);
  if (config.executable.empty()) {
    throw std::runtime_error(
      "adapter.yaml managed_processes." + process_id + " is missing executable"
    );
  }
  return config;
}

void AgentService::apply_process_yaml(
  const RobotProfile& profile, const YAML::Node& process, const std::filesystem::path& config_path,
  ManagedProcessConfig* config
) {
  if (config == nullptr) {
    throw std::runtime_error("internal error: null process config");
  }
  if (!process || process.IsNull()) {
    return;
  }
  if (!process.IsMap()) {
    throw std::runtime_error("managed process config must be a map: " + path_string(config_path));
  }

  if (process["executable"]) {
    config->executable = process["executable"].as<std::string>();
  }
  if (process["args"]) {
    if (!process["args"].IsSequence()) {
      throw std::runtime_error(
        "managed process args must be a sequence: " + path_string(config_path)
      );
    }
    config->args.clear();
    for (const auto& arg : process["args"]) {
      config->args.push_back(arg.as<std::string>());
    }
  }
  if (process["working_directory"]) {
    config->working_directory =
      resolve_profile_path(profile, process["working_directory"].as<std::string>());
  }
  if (process["pid_file"]) {
    config->pid_file = resolve_state_path(state_dir_, process["pid_file"].as<std::string>());
  }
  if (process["metadata_file"]) {
    config->metadata_file =
      resolve_state_path(state_dir_, process["metadata_file"].as<std::string>());
  }
  if (process["stdout_log"]) {
    config->stdout_log = resolve_state_path(state_dir_, process["stdout_log"].as<std::string>());
  }
  if (process["stderr_log"]) {
    config->stderr_log = resolve_state_path(state_dir_, process["stderr_log"].as<std::string>());
  }
  if (process["env"]) {
    if (!process["env"].IsMap()) {
      throw std::runtime_error("managed process env must be a map: " + path_string(config_path));
    }
    config->env.clear();
    for (const auto& item : process["env"]) {
      config->env[item.first.as<std::string>()] = item.second.as<std::string>();
    }
  }
  if (process["stop_timeout_sec"]) {
    const auto timeout_sec = process["stop_timeout_sec"].as<int>();
    if (timeout_sec <= 0) {
      throw std::runtime_error(
        "managed process stop_timeout_sec must be positive: " + path_string(config_path)
      );
    }
    config->stop_timeout_sec = timeout_sec;
  }
  if (process["fingerprint"]) {
    config->fingerprint = process["fingerprint"].as<std::string>();
  }
  if (process["health_check"]) {
    const auto health_check = process["health_check"];
    if (!health_check.IsMap()) {
      throw std::runtime_error(
        "managed process health_check must be a map: " + path_string(config_path)
      );
    }
    if (health_check["enabled"]) {
      config->health_check.enabled = health_check["enabled"].as<bool>();
    }
    if (health_check["type"]) {
      config->health_check.type = health_check["type"].as<std::string>();
    } else if (health_check["mode"]) {
      config->health_check.type = health_check["mode"].as<std::string>();
    }
    if (health_check["url"]) {
      config->health_check.url = health_check["url"].as<std::string>();
    }
    if (health_check["timeout_ms"]) {
      config->health_check.timeout_ms = health_check["timeout_ms"].as<int>();
      if (config->health_check.timeout_ms <= 0) {
        throw std::runtime_error(
          "managed process health_check.timeout_ms must be positive: " + path_string(config_path)
        );
      }
    }
    if (health_check["expected_status"]) {
      config->health_check.expected_status = health_check["expected_status"].as<int>();
      if (config->health_check.expected_status <= 0) {
        throw std::runtime_error(
          "managed process health_check.expected_status must be positive: " +
          path_string(config_path)
        );
      }
    }
    if (config->health_check.type == "http" && config->health_check.url.empty()) {
      throw std::runtime_error(
        "managed process health_check.url is required for http: " + path_string(config_path)
      );
    }
  }
}

RobotAdapterContext AgentService::build_adapter_context(const RobotProfile& profile) const {
  return {
    profile.profile_id,
    profile.adapter_id,
    profile.robot_model,
    profile.root_dir.string(),
    profile.adapter_yaml.string(),
    state_dir_.string(),
  };
}

void AgentService::discover_active_processes(const RobotProfile& profile) {
  for (const auto& process_id : {"robot_startup", "recorder", "transfer"}) {
    try {
      processes_.discover(build_process_config(profile, process_id));
    } catch (const std::exception&) {
      if (!processes_.is_process_running(process_id)) {
        processes_.forget(process_id);
      }
      // Optional process configs should not block profile selection.
    }
  }
}

bool AgentService::restore_active_profile(std::string* error) {
  const auto state_file = active_profile_state_file();
  if (!std::filesystem::exists(state_file)) {
    return true;
  }

  try {
    std::ifstream input(state_file);
    if (!input) {
      if (error != nullptr) {
        *error = "failed to read active profile state: " + path_string(state_file);
      }
      return false;
    }

    const auto state = nlohmann::json::parse(input);
    const auto profile_id = state.value("profile_id", std::string());
    if (profile_id.empty()) {
      if (error != nullptr) {
        *error = "active profile state is missing profile_id: " + path_string(state_file);
      }
      return false;
    }

    std::string select_error;
    if (!profiles_.select_profile(profile_id, &select_error)) {
      if (error != nullptr) {
        *error = "failed to restore active profile: " + select_error;
      }
      return false;
    }

    const auto* profile = profiles_.active_profile();
    if (profile == nullptr) {
      if (error != nullptr) {
        *error = "active profile missing after restore: " + profile_id;
      }
      return false;
    }

    discover_active_processes(*profile);
    if (profile->auto_start) {
      const auto auto_start_response = auto_start_robot_process(*profile, "restore");
      if (!auto_start_response.success) {
        if (error != nullptr) {
          *error = "failed to restore active profile auto_start: " + auto_start_response.message;
        }
        return false;
      }
    }
    return true;
  } catch (const std::exception& ex) {
    if (error != nullptr) {
      *error = std::string("failed to restore active profile: ") + ex.what();
    }
    return false;
  }
}

bool AgentService::persist_active_profile(const RobotProfile& profile, std::string* error) const {
  const auto state_file = active_profile_state_file();
  try {
    std::filesystem::create_directories(state_file.parent_path());
    std::ofstream output(state_file);
    if (!output) {
      if (error != nullptr) {
        *error = "failed to write active profile state: " + path_string(state_file);
      }
      return false;
    }

    const nlohmann::json state = {
      {"profile_id", profile.profile_id},
      {"adapter_id", profile.adapter_id},
      {"robot_model", profile.robot_model},
      {"profile_root", path_string(profile.root_dir)},
      {"selected_at", now_iso8601()},
    };
    output << state.dump(2) << '\n';
    return true;
  } catch (const std::exception& ex) {
    if (error != nullptr) {
      *error = std::string("failed to persist active profile: ") + ex.what();
    }
    return false;
  }
}

std::filesystem::path AgentService::active_profile_state_file() const {
  return state_dir_ / "active_profile.json";
}

std::string AgentService::require_string(const nlohmann::json& params, const std::string& key) {
  if (!params.contains(key) || !params[key].is_string()) {
    throw std::runtime_error("missing string parameter: " + key);
  }
  return params[key].get<std::string>();
}

}  // namespace agent
}  // namespace axon
