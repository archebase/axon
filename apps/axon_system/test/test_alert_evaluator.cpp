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
#include <future>
#include <iostream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>

#include "alert_evaluator.hpp"

namespace {

namespace net = boost::asio;
namespace beast = boost::beast;
namespace http = boost::beast::http;
using tcp = boost::asio::ip::tcp;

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

nlohmann::json snapshot(
  const std::string& recorder_status, double memory_used_percent,
  std::uint64_t recording_disk_available_bytes = 1024, double writer_topic_queue_percent = 10.0,
  double writer_batch_queue_percent = 10.0, double writer_drop_rate_per_sec = 0.0,
  double writer_stall_ms = 10.0
) {
  return {
    {"service", {{"name", "axon-system"}, {"pid", static_cast<int>(getpid())}}},
    {"resources",
     {
       {"memory", {{"available", true}, {"used_percent", memory_used_percent}}},
       {"disk",
        nlohmann::json::array({
          {{"id", "state_dir"}, {"available", true}, {"available_bytes", 16ULL * 1024 * 1024}},
          {{"id", "recording_data"},
           {"available", true},
           {"available_bytes", recording_disk_available_bytes}},
        })},
     }},
    {"processes",
     {
       {"recorder",
        {
          {"id", "recorder"},
          {"binary", "axon-recorder"},
          {"pid", nullptr},
          {"status", recorder_status},
          {"health",
           {
             {"writer_health",
              {
                {"queue_pressure", {{"max_utilization_percent", writer_topic_queue_percent}}},
                {"writer_queue", {{"utilization_percent", writer_batch_queue_percent}}},
                {"drops", {{"drop_rate_per_sec", writer_drop_rate_per_sec}}},
                {"writer_stall", {{"max_write_duration_ms", writer_stall_ms}}},
              }},
           }},
        }},
     }},
  };
}

std::string read_file(const std::filesystem::path& path) {
  std::ifstream input(path);
  std::ostringstream stream;
  stream << input.rdbuf();
  return stream.str();
}

axon::system::AlertSinkConfig file_sink(const std::filesystem::path& path) {
  axon::system::AlertSinkConfig sink;
  sink.type = "file";
  sink.path = path;
  return sink;
}

axon::system::AlertSinkConfig ops_http_sink(const std::string& url, int timeout_ms) {
  axon::system::AlertSinkConfig sink;
  sink.type = "ops_http";
  sink.url = url;
  sink.timeout_ms = timeout_ms;
  return sink;
}

struct CapturedAlertRequest {
  std::string authorization;
  std::string event_id;
  std::string target;
  std::string body;
};

class AlertHttpCaptureServer {
public:
  AlertHttpCaptureServer()
      : acceptor_(ioc_)
      , future_(promise_.get_future()) {
    boost::system::error_code ec;
    tcp::endpoint endpoint(net::ip::make_address("127.0.0.1"), 0);
    acceptor_.open(endpoint.protocol(), ec);
    if (ec) {
      throw std::runtime_error("failed to open alert test acceptor: " + ec.message());
    }
    acceptor_.set_option(net::socket_base::reuse_address(true), ec);
    acceptor_.bind(endpoint, ec);
    if (ec) {
      throw std::runtime_error("failed to bind alert test acceptor: " + ec.message());
    }
    acceptor_.listen(net::socket_base::max_listen_connections, ec);
    if (ec) {
      throw std::runtime_error("failed to listen on alert test acceptor: " + ec.message());
    }
    port_ = acceptor_.local_endpoint().port();
  }

  ~AlertHttpCaptureServer() {
    stop();
    join();
  }

  AlertHttpCaptureServer(const AlertHttpCaptureServer&) = delete;
  AlertHttpCaptureServer& operator=(const AlertHttpCaptureServer&) = delete;

  std::uint16_t port() const {
    return port_;
  }

  void start() {
    thread_ = std::thread([this]() {
      run();
    });
  }

  std::optional<CapturedAlertRequest> wait_for_request(std::chrono::milliseconds timeout) {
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
    tcp::socket socket(ioc_);
    socket.connect({net::ip::make_address("127.0.0.1"), port_}, ec);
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

      CapturedAlertRequest captured;
      captured.authorization = std::string(request[http::field::authorization]);
      captured.event_id = std::string(request["X-Axon-Alert-Event-Id"]);
      captured.target = std::string(request.target().data(), request.target().size());
      captured.body = request.body();

      http::response<http::string_body> response{http::status::no_content, request.version()};
      response.set(http::field::server, "test_alert_evaluator");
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

  net::io_context ioc_;
  tcp::acceptor acceptor_;
  std::uint16_t port_{0};
  std::promise<CapturedAlertRequest> promise_;
  std::future<CapturedAlertRequest> future_;
  std::thread thread_;
};

const axon::system::AlertRuleConfig* find_rule(
  const std::vector<axon::system::AlertRuleConfig>& rules, const std::string& id
) {
  for (const auto& rule : rules) {
    if (rule.id == id) {
      return &rule;
    }
  }
  throw std::runtime_error("missing default alert rule: " + id);
}

}  // namespace

int main() {
  const auto root = make_temp_dir("axon_system_alerts");
  try {
    const auto alert_file = root / "alerts.jsonl";

    axon::system::AlertEvaluatorOptions options;
    options.state_dir = root;
    options.sinks = {file_sink(alert_file)};
    options.rules = {
      {"recorder_unavailable", "critical", "", "", 0.0, {}, "recorder", "unavailable", 0},
      {"memory_high", "warning", "memory.used_percent", "gt", 90.0, {}, "", "", 10},
      {"disk_low",
       "critical",
       "disk.available_bytes",
       "lt",
       2048.0,
       {{"path_id", "recording_data"}},
       "",
       "",
       0},
      {"state_dir_disk_low",
       "warning",
       "disk.available_bytes",
       "lt",
       2048.0,
       {{"path_id", "state_dir"}},
       "",
       "",
       0},
      {"missing_disk_low",
       "warning",
       "disk.available_bytes",
       "lt",
       2048.0,
       {{"path_id", "upload_backlog"}},
       "",
       "",
       0},
    };

    axon::system::AlertEvaluator evaluator(options);
    auto alerts = evaluator.evaluate(snapshot("unavailable", 95.0));
    require(alerts["firing_count"].get<int>() == 2, "firing count");
    require(alerts["pending_count"].get<int>() == 1, "pending count");
    require(
      alerts["rules"]["recorder_unavailable"]["status"].get<std::string>() == "firing",
      "recorder firing"
    );
    require(
      alerts["rules"]["memory_high"]["status"].get<std::string>() == "pending", "memory pending"
    );
    require(alerts["rules"]["disk_low"]["status"].get<std::string>() == "firing", "disk firing");
    require(
      alerts["rules"]["disk_low"]["values"]["value"].get<double>() == 1024.0,
      "disk rule should read recording_data path_id"
    );
    require(
      alerts["rules"]["state_dir_disk_low"]["status"].get<std::string>() == "inactive",
      "disk rule should not use a non-matching path_id"
    );
    require(
      alerts["rules"]["missing_disk_low"]["status"].get<std::string>() == "inactive",
      "missing disk path_id should not fall back to another disk"
    );
    require(alerts["events"].size() == 2, "firing events");
    const auto file_content = read_file(alert_file);
    require(
      file_content.find("recorder_unavailable") != std::string::npos,
      "file sink: " + alerts.dump() + " content: " + file_content
    );

    alerts = evaluator.evaluate(snapshot("healthy", 50.0, 4096));
    require(alerts["resolved_count"].get<int>() == 2, "resolved count: " + alerts.dump());
    require(alerts["events"].size() == 4, "resolved events");
    require(
      alerts["rules"]["recorder_unavailable"]["status"].get<std::string>() == "resolved",
      "recorder resolved"
    );

    axon::system::AlertEvaluatorOptions failing_options;
    failing_options.state_dir = root;
    failing_options.sinks = {file_sink(root)};
    failing_options.rules = {
      {"recorder_unavailable", "critical", "", "", 0.0, {}, "recorder", "unavailable", 0},
    };
    axon::system::AlertEvaluator failing(failing_options);
    alerts = failing.evaluate(snapshot("unavailable", 50.0));
    require(alerts["delivery"]["queued_count"].get<std::size_t>() == 1, "queued delivery");
    require(!alerts["last_delivery_error"].get<std::string>().empty(), "delivery error");

    const auto recoverable_parent = root / "recoverable_parent";
    {
      std::ofstream blocker(recoverable_parent);
      blocker << "not a directory";
    }
    axon::system::AlertEvaluatorOptions recoverable_options;
    recoverable_options.state_dir = root;
    recoverable_options.sinks = {file_sink(recoverable_parent / "alerts.jsonl")};
    recoverable_options.rules = {
      {"recorder_unavailable", "critical", "", "", 0.0, {}, "recorder", "unavailable", 0},
    };
    axon::system::AlertEvaluator recoverable(recoverable_options);
    alerts = recoverable.evaluate(snapshot("unavailable", 50.0));
    require(alerts["delivery"]["queued_count"].get<std::size_t>() == 1, "recoverable queued");
    require(
      !alerts["last_delivery_error"].get<std::string>().empty(), "recoverable delivery error"
    );

    std::filesystem::remove(recoverable_parent);
    std::filesystem::create_directories(recoverable_parent);
    std::this_thread::sleep_for(std::chrono::milliseconds(2100));
    alerts = recoverable.evaluate(snapshot("unavailable", 50.0));
    require(alerts["delivery"]["queued_count"].get<std::size_t>() == 0, "recoverable drained");
    require(alerts["last_delivery_error"].get<std::string>().empty(), "recoverable error cleared");

    axon::system::AlertEvaluatorOptions ops_http_options;
    ops_http_options.state_dir = root;
    ops_http_options.sinks = {ops_http_sink("http://127.0.0.1:1/ops/alerts", 50)};
    ops_http_options.rules = {
      {"recorder_unavailable", "critical", "", "", 0.0, {}, "recorder", "unavailable", 0},
    };
    axon::system::AlertEvaluator ops_http(ops_http_options);
    alerts = ops_http.evaluate(snapshot("unavailable", 50.0));
    require(alerts["delivery"]["queued_count"].get<std::size_t>() == 1, "ops_http queued");
    require(!alerts["last_delivery_error"].get<std::string>().empty(), "ops_http delivery error");

    const auto ops_token_file = root / "ops_http.token";
    {
      std::ofstream token(ops_token_file);
      token << " ops-secret \n";
    }
    AlertHttpCaptureServer ops_capture;
    ops_capture.start();
    axon::system::AlertSinkConfig authenticated_ops_sink =
      ops_http_sink("http://127.0.0.1:" + std::to_string(ops_capture.port()) + "/ops/alerts", 500);
    authenticated_ops_sink.auth_token = "inline-secret";
    authenticated_ops_sink.auth_token_file = ops_token_file;
    axon::system::AlertEvaluatorOptions authenticated_ops_options;
    authenticated_ops_options.state_dir = root;
    authenticated_ops_options.sinks = {authenticated_ops_sink};
    authenticated_ops_options.rules = {
      {"recorder_unavailable", "critical", "", "", 0.0, {}, "recorder", "unavailable", 0},
    };
    axon::system::AlertEvaluator authenticated_ops(authenticated_ops_options);
    alerts = authenticated_ops.evaluate(snapshot("unavailable", 50.0));
    require(
      alerts["delivery"]["queued_count"].get<std::size_t>() == 0, "authenticated ops_http drained"
    );
    require(
      alerts["last_delivery_error"].get<std::string>().empty(), "authenticated ops_http error"
    );
    const auto captured_ops = ops_capture.wait_for_request(std::chrono::seconds(3));
    require(captured_ops.has_value(), "authenticated ops_http request captured");
    require(
      captured_ops->authorization == "Bearer ops-secret",
      "authenticated ops_http authorization: " + captured_ops->authorization
    );
    require(captured_ops->target == "/ops/alerts", "authenticated ops_http target");
    require(!captured_ops->event_id.empty(), "authenticated ops_http event id header");
    const auto captured_body = nlohmann::json::parse(captured_ops->body);
    require(
      captured_body.value("rule_id", "") == "recorder_unavailable",
      "authenticated ops_http body rule id"
    );
    require(
      captured_body.value("event_id", "") == captured_ops->event_id,
      "authenticated ops_http event id header should match body"
    );
    ops_capture.stop();
    ops_capture.join();

    axon::system::AlertEvaluatorOptions writer_options;
    writer_options.state_dir = root;
    writer_options.rules = {
      {"writer_topic_queue",
       "warning",
       "process.recorder.health.writer_health.queue_pressure.max_utilization_percent",
       "gt",
       75.0,
       {},
       "",
       "",
       0},
      {"writer_batch_queue",
       "warning",
       "process.recorder.health.writer_health.writer_queue.utilization_percent",
       "gt",
       75.0,
       {},
       "",
       "",
       0},
      {"writer_drop_rate",
       "warning",
       "process.recorder.health.writer_health.drops.drop_rate_per_sec",
       "gt",
       0.0,
       {},
       "",
       "",
       0},
      {"writer_stall",
       "warning",
       "process.recorder.health.writer_health.writer_stall.max_write_duration_ms",
       "gt",
       1000.0,
       {},
       "",
       "",
       0},
      {"missing_writer_metric",
       "warning",
       "process.recorder.health.writer_health.writer_queue.queue_overflows",
       "gt",
       0.0,
       {},
       "",
       "",
       0},
    };
    axon::system::AlertEvaluator writer_evaluator(writer_options);
    alerts = writer_evaluator.evaluate(snapshot("healthy", 50.0, 4096, 88.0, 82.0, 0.5, 1500.0));
    require(alerts["firing_count"].get<int>() == 4, "writer health firing count");
    require(
      alerts["rules"]["writer_topic_queue"]["values"]["value"].get<double>() == 88.0,
      "writer topic queue metric value"
    );
    require(
      alerts["rules"]["missing_writer_metric"]["status"].get<std::string>() == "inactive",
      "missing writer metric should be inactive"
    );

    const auto default_rules = axon::system::default_alert_rules();
    const auto* topic_warning = find_rule(default_rules, "recorder_writer_topic_queue_pressure");
    require(topic_warning->severity == "warning", "topic warning severity");
    require(topic_warning->op == "ge", "topic warning op");
    require(topic_warning->threshold == 80.0, "topic warning threshold");
    require(topic_warning->for_sec == 60, "topic warning duration");
    const auto* topic_critical = find_rule(default_rules, "recorder_writer_topic_queue_critical");
    require(topic_critical->severity == "critical", "topic critical severity");
    require(topic_critical->threshold == 95.0, "topic critical threshold");
    require(topic_critical->for_sec == 30, "topic critical duration");
    const auto* drop_critical = find_rule(default_rules, "recorder_writer_drop_ratio_critical");
    require(drop_critical->severity == "critical", "drop critical severity");
    require(
      drop_critical->metric == "process.recorder.health.writer_health.drops.drop_ratio",
      "drop critical metric"
    );
    require(drop_critical->op == "ge", "drop critical op");
    require(drop_critical->threshold == 0.01, "drop critical threshold");
    require(drop_critical->for_sec == 60, "drop critical duration");
    const auto* overflow_critical =
      find_rule(default_rules, "recorder_writer_queue_overflow_critical");
    require(overflow_critical->severity == "critical", "overflow critical severity");
    require(overflow_critical->threshold == 0.0, "overflow critical threshold");
    require(overflow_critical->for_sec == 30, "overflow critical duration");
    const auto* stall_critical = find_rule(default_rules, "recorder_writer_stall_critical");
    require(stall_critical->severity == "critical", "stall critical severity");
    require(stall_critical->op == "ge", "stall critical op");
    require(stall_critical->threshold == 5000.0, "stall critical threshold");
    require(stall_critical->for_sec == 30, "stall critical duration");

    axon::system::AlertEvaluatorOptions unsupported_options;
    unsupported_options.state_dir = root;
    axon::system::AlertSinkConfig unsupported_sink;
    unsupported_sink.type = "pagerduty";
    unsupported_options.sinks = {unsupported_sink};
    unsupported_options.rules = {
      {"recorder_unavailable", "critical", "", "", 0.0, {}, "recorder", "unavailable", 0},
    };
    bool unsupported_sink_rejected = false;
    try {
      axon::system::AlertEvaluator unsupported(unsupported_options);
    } catch (const std::invalid_argument& ex) {
      unsupported_sink_rejected =
        std::string(ex.what()).find("unsupported alert sink type: pagerduty") != std::string::npos;
    }
    require(unsupported_sink_rejected, "unsupported sink should be rejected");

    std::filesystem::remove_all(root);
    return 0;
  } catch (const std::exception& ex) {
    std::cerr << ex.what() << std::endl;
    std::filesystem::remove_all(root);
    return 1;
  }
}
