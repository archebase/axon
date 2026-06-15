// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#include <boost/asio.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>

#include "agent_service.hpp"

namespace {

namespace asio = boost::asio;
namespace beast = boost::beast;
namespace http = beast::http;
using tcp = asio::ip::tcp;

class RecorderStatusServer {
public:
  RecorderStatusServer()
      : acceptor_(io_context_) {
    boost::system::error_code ec;
    acceptor_.open(tcp::v4(), ec);
    require_no_error(ec, "open recorder status server");
    acceptor_.set_option(asio::socket_base::reuse_address(true), ec);
    require_no_error(ec, "configure recorder status server");
    acceptor_.bind({asio::ip::make_address("127.0.0.1"), 0}, ec);
    require_no_error(ec, "bind recorder status server");
    acceptor_.listen(asio::socket_base::max_listen_connections, ec);
    require_no_error(ec, "listen recorder status server");
    port_ = acceptor_.local_endpoint().port();
    thread_ = std::thread([this]() {
      accept_once();
    });
  }

  RecorderStatusServer(const RecorderStatusServer&) = delete;
  RecorderStatusServer& operator=(const RecorderStatusServer&) = delete;

  ~RecorderStatusServer() {
    boost::system::error_code ec;
    acceptor_.close(ec);
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  std::uint16_t port() const {
    return port_;
  }

  std::string observed_authorization() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return observed_authorization_;
  }

  std::string observed_target() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return observed_target_;
  }

private:
  static void require_no_error(const boost::system::error_code& ec, const std::string& action) {
    if (ec) {
      throw std::runtime_error(action + " failed: " + ec.message());
    }
  }

  void accept_once() {
    tcp::socket socket(io_context_);
    boost::system::error_code ec;
    acceptor_.accept(socket, ec);
    if (ec) {
      return;
    }

    beast::flat_buffer buffer;
    http::request<http::string_body> request;
    http::read(socket, buffer, request, ec);
    if (ec) {
      return;
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto authorization = request[http::field::authorization];
      observed_authorization_ = std::string(authorization.data(), authorization.size());
      observed_target_ = std::string(request.target());
    }

    http::response<http::string_body> response{http::status::ok, request.version()};
    response.set(http::field::server, "agent-test-recorder");
    response.set(http::field::content_type, "application/json");
    response.body() =
      R"JSON({"success":true,"message":"recorder status fetched","data":{"state":"idle","version":"0.5.0","running":false}})JSON";
    response.prepare_payload();
    http::write(socket, response, ec);
    socket.shutdown(tcp::socket::shutdown_both, ec);
  }

  asio::io_context io_context_;
  tcp::acceptor acceptor_;
  std::thread thread_;
  mutable std::mutex mutex_;
  std::string observed_authorization_;
  std::string observed_target_;
  std::uint16_t port_ = 0;
};

std::filesystem::path make_temp_dir(const std::string& name) {
  const auto base = std::filesystem::temp_directory_path() /
                    (name + "_" + std::to_string(getpid()) + "_" +
                     std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  std::filesystem::create_directories(base);
  return base;
}

void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

void write_file(const std::filesystem::path& path, const std::string& content) {
  std::filesystem::create_directories(path.parent_path());
  std::ofstream output(path);
  if (!output) {
    throw std::runtime_error("failed to write " + path.string());
  }
  output << content;
}

}  // namespace

int main() {
  const auto root = make_temp_dir("axon_agent_service");
  try {
    const auto profile_root = root / "profiles";
    const auto profile_dir = profile_root / "demo_robot";
    const auto state_dir = root / "state";
    const auto action_manifest_dir = root / "actions.d";
    const auto action_command_dir = root / "opt" / "axon" / "actions";
    const auto recorder_token_file = profile_dir / "secrets" / "recorder_http.token";
    std::filesystem::create_directories(action_manifest_dir);
    std::filesystem::create_directories(action_command_dir);

    write_file(
      profile_dir / "adapter.yaml",
      R"YAML(adapter_id: demo_robot
robot_model: demo
abi_version: 1
entry_symbol: axon_agent_create_adapter
auto_start: false
managed_processes:
  robot_startup:
    executable: /bin/sleep
    args:
      - "30"
    working_directory: runtime
    pid_file: custom/robot.pid
    metadata_file: custom/robot.json
    stdout_log: custom/robot.stdout.log
    stderr_log: custom/robot.stderr.log
    stop_timeout_sec: 7
    fingerprint: robot-fingerprint
    health_check:
      type: none
      timeout_ms: 123
)YAML"
    );
    write_file(recorder_token_file, "\n token-from-file \r\n");
    write_file(
      profile_dir / "recorder.yaml",
      R"YAML(http_server:
  host: 0.0.0.0
  port: 18080
  auth_token: inline-token
  auth_token_file: secrets/recorder_http.token
process:
  executable: axon-recorder
  args:
    - --config
    - recorder.yaml
  working_directory: .
  pid_file: custom/recorder.pid
  metadata_file: custom/recorder.json
  stdout_log: custom/recorder.stdout.log
  stderr_log: custom/recorder.stderr.log
  stop_timeout_sec: 11
  fingerprint: recorder-fingerprint
  health_check:
    type: process
    timeout_ms: 250
)YAML"
    );
    write_file(
      profile_dir / "transfer.yaml",
      R"YAML(process:
  executable: axon-transfer
  args:
    - --config
    - transfer.yaml
)YAML"
    );

    axon::agent::AgentService service(
      profile_root, state_dir, action_manifest_dir, action_command_dir
    );
    std::string error;
    require(service.initialize(&error), "initialize failed: " + error);

    auto response = service.select_profile({{"profile_id", "demo_robot"}});
    require(response.success, "select profile failed: " + response.message);

    const auto& processes = response.data["processes"];
    const auto& recorder = processes["recorder"];
    require(
      recorder["pid_file"].get<std::string>() == (state_dir / "custom/recorder.pid").string(),
      "recorder pid_file mismatch"
    );
    require(
      recorder["metadata_file"].get<std::string>() == (state_dir / "custom/recorder.json").string(),
      "recorder metadata_file mismatch"
    );
    require(
      recorder["stdout_log"].get<std::string>() ==
        (state_dir / "custom/recorder.stdout.log").string(),
      "recorder stdout_log mismatch"
    );
    require(recorder["stop_timeout_sec"].get<int>() == 11, "recorder stop_timeout_sec mismatch");
    require(
      recorder["fingerprint"].get<std::string>() == "recorder-fingerprint",
      "recorder fingerprint mismatch"
    );
    require(
      recorder["health_check"]["type"].get<std::string>() == "process",
      "recorder health type mismatch"
    );
    require(
      recorder["health_check"]["timeout_ms"].get<int>() == 250, "recorder health timeout mismatch"
    );

    const auto& transfer = processes["transfer"];
    require(
      transfer["stdout_log"].get<std::string>() ==
        (std::filesystem::path("/tmp/axon-agent/logs") / "demo_robot_transfer.stdout.log").string(),
      "transfer default stdout_log mismatch"
    );
    require(
      transfer["stderr_log"].get<std::string>() ==
        (std::filesystem::path("/tmp/axon-agent/logs") / "demo_robot_transfer.stderr.log").string(),
      "transfer default stderr_log mismatch"
    );

    const auto& robot = processes["robot_startup"];
    require(
      robot["working_directory"].get<std::string>() == (profile_dir / "runtime").string(),
      "robot cwd mismatch"
    );
    require(
      robot["pid_file"].get<std::string>() == (state_dir / "custom/robot.pid").string(),
      "robot pid_file mismatch"
    );
    require(robot["stop_timeout_sec"].get<int>() == 7, "robot stop_timeout_sec mismatch");
    require(
      robot["health_check"]["enabled"].get<bool>() == false, "robot health should be disabled"
    );
    require(
      robot["health"]["status"].get<std::string>() == "disabled", "robot health status mismatch"
    );

    response = service.get_recorder_status();
    require(!response.success, "recorder status should fail when recorder is not running");
    require(response.data["queryable"].get<bool>(), "recorder status should be queryable");
    require(!response.data["reachable"].get<bool>(), "recorder status should not be reachable");
    require(response.data["port"].get<int>() == 18080, "recorder status port mismatch");
    require(response.data["auth"]["configured"].get<bool>(), "recorder auth should be configured");
    require(response.data["auth"]["loaded"].get<bool>(), "recorder auth should be loaded");
    require(
      response.data["auth"]["source"].get<std::string>() == "token_file",
      "recorder auth source mismatch"
    );
    require(
      response.data["auth"]["token_file"].get<std::string>() == recorder_token_file.string(),
      "recorder auth token_file mismatch"
    );
    require(
      response.data.dump().find("token-from-file") == std::string::npos,
      "recorder auth token leaked"
    );
    require(
      response.data.dump().find("inline-token") == std::string::npos,
      "recorder inline auth token leaked"
    );
    require(
      response.data["rpc_path"].get<std::string>() == "/rpc/status",
      "recorder status rpc_path mismatch"
    );

    RecorderStatusServer recorder_status_server;
    write_file(
      profile_dir / "recorder.yaml",
      std::string(R"YAML(http_server:
  host: 0.0.0.0
  port: )YAML") +
        std::to_string(recorder_status_server.port()) + R"YAML(
  auth_token: inline-token
  auth_token_file: secrets/recorder_http.token
process:
  executable: axon-recorder
  args:
    - --config
    - recorder.yaml
  working_directory: .
  pid_file: custom/recorder.pid
  metadata_file: custom/recorder.json
  stdout_log: custom/recorder.stdout.log
  stderr_log: custom/recorder.stderr.log
  stop_timeout_sec: 11
  fingerprint: recorder-fingerprint
  health_check:
    type: process
    timeout_ms: 250
)YAML"
    );

    response = service.get_recorder_status();
    require(response.success, "recorder status should succeed when recorder is reachable");
    require(response.data["reachable"].get<bool>(), "recorder status should be reachable");
    require(response.data["http_status"].get<int>() == 200, "recorder status http mismatch");
    require(response.data["state"].get<std::string>() == "idle", "recorder state mismatch");
    require(response.data["version"].get<std::string>() == "0.5.0", "recorder version mismatch");
    require(
      recorder_status_server.observed_target() == "/rpc/status", "recorder status target mismatch"
    );
    require(
      recorder_status_server.observed_authorization() == "Bearer token-from-file",
      "recorder status auth header mismatch"
    );
    require(
      response.data.dump().find("token-from-file") == std::string::npos,
      "reachable recorder status leaked token"
    );

    response = service.get_action_sync_status();
    require(response.success, "disabled action sync status should be successful");
    require(!response.data["enabled"].get<bool>(), "action sync should default to disabled");
    require(!response.data["running"].get<bool>(), "disabled action sync should not run");

    service.set_action_sync_status_provider([]() {
      return nlohmann::json{
        {"enabled", true},
        {"running", true},
        {"websocket_enabled", true},
        {"websocket_connected", true},
        {"catalog_sync_count", 2},
        {"poll_count", 3},
        {"notification_count", 4},
      };
    });
    response = service.get_action_sync_status();
    require(response.success, "provided action sync status should be successful");
    require(response.data["enabled"].get<bool>(), "provided action sync should be enabled");
    require(response.data["websocket_connected"].get<bool>(), "websocket status mismatch");
    require(response.data["catalog_sync_count"].get<int>() == 2, "catalog sync count mismatch");

    response = service.execute_action(
      {{"request_id", "missing-request"}, {"action_id", "missing_action"}, {"args", {}}}
    );
    require(!response.success, "missing action should be rejected");
    require(response.message.find("missing_action") != std::string::npos, "missing action message");

    std::filesystem::remove_all(root);
    return 0;
  } catch (const std::exception& ex) {
    std::cerr << ex.what() << std::endl;
    std::filesystem::remove_all(root);
    return 1;
  }
}
