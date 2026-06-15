// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

/**
 * @file test_config_parser.cpp
 * @brief Unit tests for ConfigParser and RecorderConfig
 *
 * Tests YAML parsing, validation, and edge case handling for the
 * configuration system.
 */

#include <gtest/gtest.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>

#include "../src/config/config_parser.hpp"
#include "../src/core/recorder.hpp"

namespace fs = std::filesystem;

using namespace axon::recorder;

// ============================================================================
// Test Fixtures
// ============================================================================

class ConfigParserTest : public ::testing::Test {
protected:
  void SetUp() override {
    // Create a unique temp directory for test files
    test_dir_ = fs::temp_directory_path() /
                ("config_test_" +
                 std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(test_dir_);
  }

  void TearDown() override {
    // Clean up test directory
    if (fs::exists(test_dir_)) {
      fs::remove_all(test_dir_);
    }
  }

  std::string write_test_file(const std::string& filename, const std::string& content) {
    auto path = test_dir_ / filename;
    std::ofstream file(path);
    file << content;
    return path.string();
  }

  fs::path test_dir_;
};

// ============================================================================
// Valid YAML Parsing Tests
// ============================================================================

TEST_F(ConfigParserTest, ParseValidMinimalConfig) {
  const std::string yaml = R"(
dataset:
  path: /data/recordings
  mode: create
subscriptions:
  - name: /camera/image
    message_type: sensor_msgs/Image
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));
  EXPECT_EQ(config.dataset.path, "/data/recordings");
  EXPECT_EQ(config.dataset.mode, "create");
  ASSERT_EQ(config.subscriptions.size(), 1);
  EXPECT_EQ(config.subscriptions[0].topic_name, "/camera/image");
  EXPECT_EQ(config.subscriptions[0].message_type, "sensor_msgs/Image");
}

TEST_F(ConfigParserTest, ParseValidFullConfig) {
  const std::string yaml = R"(
plugin:
  path: /usr/lib/libaxon_ros2.so

dataset:
  path: /data/recordings
  mode: append
  stats_file_path: /tmp/stats.json

subscriptions:
  - name: /camera/image
    message_type: sensor_msgs/Image
    batch_size: 50
    flush_interval_ms: 500
    qos_depth: 64
    required: true
  - name: /imu/data
    message_type: sensor_msgs/Imu
    batch_size: 200
    flush_interval_ms: 100
    qos:
      mode: auto
      depth: 24
      reliability: best-effort
      durability: transient_local
      history: keep_last

recording:
  max_disk_usage_gb: 50.0
  writer_batch:
    enabled: true
    max_messages: 128
    max_bytes_mb: 16
    flush_interval_ms: 25
    queue_capacity: 2048
  disk_usage:
    warn_usage_gb: 40.0
    hard_limit_gb: 50.0
    max_task_size_gb: 5.0
    physical_safety_margin_gb: 1.5
    physical_check_interval_ms: 750
    physical_check_interval_gb: 0.25
    cleanup_enabled: true
    cleanup_target_gb: 35.0
    cleanup_min_age_sec: 300
    cleanup_upload_backlog: true

logging:
  console:
    enabled: true
    colors: false
    level: debug
  file:
    enabled: true
    level: info
    directory: /var/log/axon
    pattern: recorder_%Y%m%d.log
    format: json
    rotation_size_mb: 50
    max_files: 5
    rotate_at_midnight: false

upload:
  enabled: true
  s3:
    endpoint_url: http://minio:9000
    bucket: test-bucket
    region: us-west-2
    use_ssl: false
    verify_ssl: false
  retry:
    max_retries: 10
    initial_delay_ms: 2000
    max_delay_ms: 600000
    exponential_base: 1.5
    jitter: false
  num_workers: 4
  state_db_path: /var/lib/axon/state.db
  delete_after_upload: false
  failed_uploads_dir: /data/failed
  warn_pending_gb: 10.0
  alert_pending_gb: 25.0
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));

  EXPECT_EQ(config.plugin_path, "/usr/lib/libaxon_ros2.so");

  EXPECT_EQ(config.dataset.path, "/data/recordings");
  EXPECT_EQ(config.dataset.mode, "append");
  EXPECT_EQ(config.dataset.stats_file_path, "/tmp/stats.json");

  ASSERT_EQ(config.subscriptions.size(), 2);
  EXPECT_EQ(config.subscriptions[0].topic_name, "/camera/image");
  EXPECT_EQ(config.subscriptions[0].batch_size, 50);
  EXPECT_EQ(config.subscriptions[0].flush_interval_ms, 500);
  EXPECT_EQ(config.subscriptions[0].qos_depth, 64u);
  EXPECT_TRUE(config.subscriptions[0].required);
  EXPECT_FALSE(config.subscriptions[0].qos.has_overrides());
  EXPECT_EQ(config.subscriptions[1].topic_name, "/imu/data");
  EXPECT_EQ(config.subscriptions[1].batch_size, 200);
  EXPECT_FALSE(config.subscriptions[1].required);
  EXPECT_TRUE(config.subscriptions[1].qos.auto_mode);
  EXPECT_EQ(config.subscriptions[1].qos.mode.value(), "auto");
  EXPECT_EQ(config.subscriptions[1].qos_depth, 24u);
  EXPECT_EQ(config.subscriptions[1].qos.depth.value(), 24u);
  EXPECT_EQ(config.subscriptions[1].qos.reliability.value(), "best_effort");
  EXPECT_EQ(config.subscriptions[1].qos.durability.value(), "transient_local");
  EXPECT_EQ(config.subscriptions[1].qos.history.value(), "keep_last");

  EXPECT_DOUBLE_EQ(config.recording.max_disk_usage_gb, 50.0);
  EXPECT_DOUBLE_EQ(config.recording.disk_usage.warn_usage_gb, 40.0);
  EXPECT_DOUBLE_EQ(config.recording.disk_usage.hard_limit_gb, 50.0);
  EXPECT_DOUBLE_EQ(config.recording.disk_usage.max_task_size_gb, 5.0);
  EXPECT_DOUBLE_EQ(config.recording.disk_usage.physical_safety_margin_gb, 1.5);
  EXPECT_EQ(config.recording.disk_usage.physical_check_interval_ms, 750);
  EXPECT_DOUBLE_EQ(config.recording.disk_usage.physical_check_interval_gb, 0.25);
  EXPECT_TRUE(config.recording.disk_usage.cleanup_enabled);
  EXPECT_DOUBLE_EQ(config.recording.disk_usage.cleanup_target_gb, 35.0);
  EXPECT_EQ(config.recording.disk_usage.cleanup_min_age_sec, 300);
  EXPECT_TRUE(config.recording.disk_usage.cleanup_upload_backlog);
  EXPECT_TRUE(config.recording.writer_batch.enabled);
  EXPECT_EQ(config.recording.writer_batch.max_messages, 128u);
  EXPECT_EQ(config.recording.writer_batch.max_bytes, 16u * 1024u * 1024u);
  EXPECT_EQ(config.recording.writer_batch.flush_interval_ms, 25);
  EXPECT_EQ(config.recording.writer_batch.queue_capacity, 2048u);

  // Logging config
  EXPECT_TRUE(config.logging.console_enabled);
  EXPECT_FALSE(config.logging.console_colors);
  EXPECT_EQ(config.logging.console_level, "debug");
  EXPECT_TRUE(config.logging.file_enabled);
  EXPECT_EQ(config.logging.file_level, "info");
  EXPECT_EQ(config.logging.file_directory, "/var/log/axon");
  EXPECT_EQ(config.logging.file_pattern, "recorder_%Y%m%d.log");
  EXPECT_EQ(config.logging.file_format, "json");

  // Upload config
  EXPECT_TRUE(config.upload.enabled);
  EXPECT_EQ(config.upload.s3.endpoint_url, "http://minio:9000");
  EXPECT_EQ(config.upload.s3.bucket, "test-bucket");
  EXPECT_EQ(config.upload.retry.max_retries, 10);
  EXPECT_EQ(config.upload.num_workers, 4);
}

TEST_F(ConfigParserTest, ParseMetadataSidecarIncidentAndTimeGapConfig) {
  const std::string yaml = R"(
dataset:
  path: /data/recordings
subscriptions:
  - name: /status
    message_type: std_msgs/String
metadata:
  sidecar:
    enabled: false
  incident_bundle:
    enabled: true
    directory: /tmp/axon-bundles
rpc:
  mode: ws_client
  ws_client:
    url: ws://keystone:8090/rpc
    auth_token: keep_me_secret
    auth_token_file: /var/lib/axon/secrets/ws_client.token
    ping_interval_ms: 12000
    ping_timeout_ms: 3000
    time_gap_check_enabled: true
    time_gap_warning_threshold_ms: 250
    time_gap_critical_threshold_ms: 1000
    time_gap_max_round_trip_ms: 1500
    time_gap_stale_after_ms: 5000
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));

  EXPECT_FALSE(config.recording.sidecar_json_enabled);
  EXPECT_EQ(config.recording.sidecar_generation_mode, "none");
  EXPECT_TRUE(config.incident_bundle.enabled);
  EXPECT_EQ(config.incident_bundle.directory, "/tmp/axon-bundles");
  EXPECT_EQ(config.rpc.mode, RpcMode::WS_CLIENT);
  EXPECT_EQ(config.rpc.ws_client.url, "ws://keystone:8090/rpc");
  EXPECT_EQ(config.rpc.ws_client.auth_token, "keep_me_secret");
  EXPECT_EQ(config.rpc.ws_client.auth_token_file, "/var/lib/axon/secrets/ws_client.token");
  EXPECT_EQ(config.rpc.ws_client.ping_interval_ms, 12000);
  EXPECT_EQ(config.rpc.ws_client.ping_timeout_ms, 3000);
  EXPECT_TRUE(config.rpc.ws_client.time_gap_check_enabled);
  EXPECT_EQ(config.rpc.ws_client.time_gap_warning_threshold_ms, 250);
  EXPECT_EQ(config.rpc.ws_client.time_gap_critical_threshold_ms, 1000);
  EXPECT_EQ(config.rpc.ws_client.time_gap_max_round_trip_ms, 1500);
  EXPECT_EQ(config.rpc.ws_client.time_gap_stale_after_ms, 5000);
}

TEST_F(ConfigParserTest, ParseHttpServerAuthTokenFile) {
  const std::string yaml = R"(
dataset:
  path: /data/recordings
subscriptions:
  - name: /status
    message_type: std_msgs/String
http_server:
  host: 127.0.0.1
  port: 8080
  auth_token: local_inline_token
  auth_token_file: /var/lib/axon/secrets/recorder_http.token
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));
  EXPECT_EQ(config.http_server.host, "127.0.0.1");
  EXPECT_EQ(config.http_server.port, 8080);
  EXPECT_EQ(config.http_server.auth_token, "local_inline_token");
  EXPECT_EQ(config.http_server.auth_token_file, "/var/lib/axon/secrets/recorder_http.token");
}

TEST_F(ConfigParserTest, ParseSecurityCallbackAllowlist) {
  const std::string yaml = R"(
dataset:
  path: /data/recordings
subscriptions:
  - name: /status
    message_type: std_msgs/String
security:
  strict_local_http: true
  callback_allowlist:
    allowed_schemes:
      - http
      - https
    allowed_hosts:
      - keystone.local
      - keystone.local:8080
    allowed_path_prefixes:
      - /api/axon/callbacks/
      - /recorder/callbacks/
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));
  EXPECT_TRUE(config.security.strict_local_http);
  ASSERT_EQ(config.security.callback_allowlist.allowed_schemes.size(), 2U);
  EXPECT_EQ(config.security.callback_allowlist.allowed_schemes.at(0), "http");
  ASSERT_EQ(config.security.callback_allowlist.allowed_hosts.size(), 2U);
  EXPECT_EQ(config.security.callback_allowlist.allowed_hosts.at(1), "keystone.local:8080");
  ASSERT_EQ(config.security.callback_allowlist.allowed_path_prefixes.size(), 2U);
  EXPECT_EQ(config.security.callback_allowlist.allowed_path_prefixes.at(0), "/api/axon/callbacks/");
}

TEST_F(ConfigParserTest, ParseTransientSidecarGenerationMode) {
  const std::string yaml = R"(
recording:
  sidecar:
    mode: transient
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));
  EXPECT_TRUE(config.recording.sidecar_json_enabled);
  EXPECT_EQ(config.recording.sidecar_generation_mode, "transient");
}

TEST_F(ConfigParserTest, ParseRecordingTopicPolicy) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /nav/odom
    message_type: nav_msgs/msg/Odometry
recording:
  topic_policy:
    allow_exact:
      - /nav/odom
    allow_regex:
      - "^/camera/.*"
    deny_exact:
      - /camera/debug
    deny_regex:
      - "^/debug/.*"
)";

  ConfigParser parser;
  RecorderConfig config;
  ASSERT_TRUE(parser.load_from_string(yaml, config));

  EXPECT_EQ(config.recording.topic_policy.allow_exact, std::vector<std::string>{"/nav/odom"});
  EXPECT_EQ(config.recording.topic_policy.allow_regex, std::vector<std::string>{"^/camera/.*"});
  EXPECT_EQ(config.recording.topic_policy.deny_exact, std::vector<std::string>{"/camera/debug"});
  EXPECT_EQ(config.recording.topic_policy.deny_regex, std::vector<std::string>{"^/debug/.*"});
  EXPECT_TRUE(config.recording.topic_policy.has_allow_rules());

  std::string error_msg;
  EXPECT_TRUE(ConfigParser::validate(config, error_msg));
}

TEST_F(ConfigParserTest, ParseRecordingTopicPolicyIncludeExcludeAliases) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /nav/odom
    message_type: nav_msgs/msg/Odometry
recording:
  topic_policy:
    include_exact:
      - /nav/odom
    include_regex:
      - "^/tf.*"
    exclude_exact:
      - /tf_static/debug
    exclude_regex:
      - "^/debug/.*"
)";

  ConfigParser parser;
  RecorderConfig config;
  ASSERT_TRUE(parser.load_from_string(yaml, config));

  EXPECT_EQ(config.recording.topic_policy.allow_exact, std::vector<std::string>{"/nav/odom"});
  EXPECT_EQ(config.recording.topic_policy.allow_regex, std::vector<std::string>{"^/tf.*"});
  EXPECT_EQ(config.recording.topic_policy.deny_exact, std::vector<std::string>{"/tf_static/debug"});
  EXPECT_EQ(config.recording.topic_policy.deny_regex, std::vector<std::string>{"^/debug/.*"});
}

TEST_F(ConfigParserTest, InvalidRecordingTopicPolicyRegexFailsValidation) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /nav/odom
    message_type: nav_msgs/msg/Odometry
recording:
  topic_policy:
    allow_regex:
      - "["
)";

  ConfigParser parser;
  RecorderConfig config;
  ASSERT_TRUE(parser.load_from_string(yaml, config));

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate(config, error_msg));
  EXPECT_NE(error_msg.find("recording.topic_policy.allow_regex"), std::string::npos);
}

TEST_F(ConfigParserTest, BuildTopicPolicyReportSplitsIncludedExcludedTopics) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /nav/odom
    message_type: nav_msgs/msg/Odometry
    required: true
  - name: /camera/front
    message_type: sensor_msgs/msg/Image
  - name: /camera/debug
    message_type: sensor_msgs/msg/Image
  - name: /debug/raw
    message_type: std_msgs/msg/String
recording:
  topic_policy:
    allow_exact:
      - /nav/odom
    allow_regex:
      - "^/camera/.*"
    deny_exact:
      - /camera/debug
    deny_regex:
      - "^/debug/.*"
)";

  ConfigParser parser;
  RecorderConfig config;
  ASSERT_TRUE(parser.load_from_string(yaml, config));

  std::string error_msg;
  ASSERT_TRUE(ConfigParser::validate(config, error_msg)) << error_msg;

  const auto report = ConfigParser::build_topic_policy_report(config);
  EXPECT_TRUE(report.at("enabled").get<bool>());
  EXPECT_EQ(report.at("allow_mode").get<std::string>(), "allow_list");
  EXPECT_EQ(report.at("included_count").get<size_t>(), 2U);
  EXPECT_EQ(report.at("excluded_count").get<size_t>(), 2U);

  const auto& included = report.at("included_topics");
  ASSERT_EQ(included.size(), 2U);
  EXPECT_EQ(included.at(0).at("topic").get<std::string>(), "/nav/odom");
  EXPECT_TRUE(included.at(0).at("required").get<bool>());
  EXPECT_EQ(included.at(1).at("topic").get<std::string>(), "/camera/front");
  EXPECT_FALSE(included.at(1).at("required").get<bool>());

  const auto& excluded = report.at("excluded_topics");
  ASSERT_EQ(excluded.size(), 2U);
  EXPECT_EQ(excluded.at(0).at("topic").get<std::string>(), "/camera/debug");
  EXPECT_NE(excluded.at(0).at("reason").get<std::string>().find("deny_exact"), std::string::npos);
  EXPECT_EQ(excluded.at(1).at("topic").get<std::string>(), "/debug/raw");
  EXPECT_NE(excluded.at(1).at("reason").get<std::string>().find("deny_regex"), std::string::npos);
  EXPECT_TRUE(report.at("required_violations").empty());
}

TEST_F(ConfigParserTest, RequiredTopicDeniedByPolicyFailsValidationAndReportShowsViolation) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /critical/odom
    message_type: nav_msgs/msg/Odometry
    required: true
recording:
  topic_policy:
    deny_exact:
      - /critical/odom
)";

  ConfigParser parser;
  RecorderConfig config;
  ASSERT_TRUE(parser.load_from_string(yaml, config));

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate(config, error_msg));
  EXPECT_NE(error_msg.find("Required topic '/critical/odom'"), std::string::npos);

  const auto report = ConfigParser::build_topic_policy_report(config);
  EXPECT_EQ(report.at("included_count").get<size_t>(), 0U);
  EXPECT_EQ(report.at("excluded_count").get<size_t>(), 1U);

  const auto& violations = report.at("required_violations");
  ASSERT_EQ(violations.size(), 1U);
  EXPECT_EQ(violations.at(0).at("topic").get<std::string>(), "/critical/odom");
  EXPECT_TRUE(violations.at(0).at("required").get<bool>());
}

// ============================================================================
// Default Values Tests
// ============================================================================

TEST_F(ConfigParserTest, DefaultValuesForOptionalFields) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /test
    message_type: std_msgs/String
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));

  // Dataset defaults
  EXPECT_EQ(config.dataset.mode, "append");  // Default mode
  EXPECT_EQ(config.dataset.stats_file_path, "/axon/recording/recorder_stats.json");

  // Subscription defaults
  EXPECT_EQ(config.subscriptions[0].batch_size, 1);           // Default batch size
  EXPECT_EQ(config.subscriptions[0].flush_interval_ms, 100);  // Default flush interval
  EXPECT_EQ(config.subscriptions[0].qos_depth, 10u);

  // Recording defaults
  EXPECT_DOUBLE_EQ(config.recording.max_disk_usage_gb, 100.0);
  EXPECT_TRUE(config.recording.disk_usage.enabled);
  EXPECT_DOUBLE_EQ(config.recording.disk_usage.warn_usage_gb, 80.0);
  EXPECT_DOUBLE_EQ(config.recording.disk_usage.hard_limit_gb, 100.0);
  EXPECT_DOUBLE_EQ(config.recording.disk_usage.max_task_size_gb, 0.0);
  EXPECT_FALSE(config.recording.disk_usage.cleanup_enabled);
  EXPECT_TRUE(config.recording.subtract_pause_duration_from_timestamps);
  EXPECT_FALSE(config.recording.enforce_monotonic_timestamps_per_topic);

  // Logging defaults
  EXPECT_TRUE(config.logging.console_enabled);
  EXPECT_TRUE(config.logging.console_colors);
  EXPECT_EQ(config.logging.console_level, "info");
  EXPECT_FALSE(config.logging.file_enabled);

  // Upload defaults
  EXPECT_FALSE(config.upload.enabled);
  EXPECT_TRUE(config.upload.s3.bucket.empty());
  EXPECT_EQ(config.upload.s3.region, "us-east-1");
  EXPECT_TRUE(config.upload.s3.use_ssl);
  EXPECT_TRUE(config.upload.s3.verify_ssl);
  EXPECT_EQ(config.upload.retry.max_retries, 5);
  EXPECT_EQ(config.upload.num_workers, 2);
  EXPECT_TRUE(config.upload.delete_after_upload);
}

TEST_F(ConfigParserTest, BlankQosFieldsFallBackToDefaults) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /test
    message_type: std_msgs/String
    qos_depth:
    qos:
      depth:
      reliability:
      durability:
      history:
)";

  ConfigParser parser;
  RecorderConfig config;
  ASSERT_TRUE(parser.load_from_string(yaml, config));
  ASSERT_EQ(config.subscriptions.size(), 1);
  EXPECT_EQ(config.subscriptions[0].qos_depth, 10u);
  EXPECT_FALSE(config.subscriptions[0].qos.has_overrides());

  std::string error_msg;
  EXPECT_TRUE(ConfigParser::validate(config, error_msg));
}

TEST_F(ConfigParserTest, AutoQosFieldsArePreserved) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /test
    message_type: sensor_msgs/msg/Image
    qos:
      depth: auto
      reliability: auto
      durability: auto
      history: auto
)";

  ConfigParser parser;
  RecorderConfig config;
  ASSERT_TRUE(parser.load_from_string(yaml, config));
  ASSERT_EQ(config.subscriptions.size(), 1);
  EXPECT_TRUE(config.subscriptions[0].qos.has_overrides());
  EXPECT_TRUE(config.subscriptions[0].qos.depth_auto);
  EXPECT_EQ(config.subscriptions[0].qos.reliability.value(), "auto");
  EXPECT_EQ(config.subscriptions[0].qos.durability.value(), "auto");
  EXPECT_EQ(config.subscriptions[0].qos.history.value(), "auto");

  std::string error_msg;
  EXPECT_TRUE(ConfigParser::validate(config, error_msg));
}

// ============================================================================
// Validation Tests
// ============================================================================

TEST_F(ConfigParserTest, ValidatePassesWithValidConfig) {
  RecorderConfig config;
  config.dataset.path = "/data/recordings";
  config.dataset.mode = "create";
  config.subscriptions.push_back({"/camera/image", "sensor_msgs/Image", 100, 100});

  std::string error_msg;
  EXPECT_TRUE(ConfigParser::validate(config, error_msg));
}

TEST_F(ConfigParserTest, ValidateFailsWithNegativeWsClientKeepalive) {
  RecorderConfig config;
  config.dataset.path = "/data/recordings";
  config.dataset.mode = "create";
  config.subscriptions.push_back({"/camera/image", "sensor_msgs/Image", 100, 100});
  config.rpc.ws_client.ping_timeout_ms = -1;

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate(config, error_msg));
  EXPECT_EQ(error_msg, "WebSocket ping interval and timeout must be >= 0");
}

TEST_F(ConfigParserTest, ValidateFailsWithEmptyDatasetPath) {
  RecorderConfig config;
  config.dataset.path = "";
  config.dataset.mode = "create";
  config.subscriptions.push_back({"/test", "std_msgs/String", 100, 100});

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate(config, error_msg));
  EXPECT_EQ(error_msg, "Dataset path is empty");
}

TEST_F(ConfigParserTest, ValidateFailsWithNoSubscriptions) {
  RecorderConfig config;
  config.dataset.path = "/data";
  config.dataset.mode = "create";

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate(config, error_msg));
  EXPECT_EQ(error_msg, "No subscriptions configured");
}

TEST_F(ConfigParserTest, ValidateFailsWhenDiskWarnExceedsHardLimit) {
  RecorderConfig config;
  config.dataset.path = "/data";
  config.dataset.mode = "create";
  config.subscriptions.push_back({"/test", "std_msgs/String", 100, 100});
  config.recording.disk_usage.warn_usage_gb = 20.0;
  config.recording.disk_usage.hard_limit_gb = 10.0;

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate(config, error_msg));
  EXPECT_EQ(error_msg, "Disk usage warn_usage_gb must be <= hard_limit_gb");
}

TEST_F(ConfigParserTest, LegacyMaxDiskUsageMapsToHardLimitAndAdjustsDefaultWarnLimit) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /test
    message_type: std_msgs/String
recording:
  max_disk_usage_gb: 50.0
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));
  EXPECT_DOUBLE_EQ(config.recording.max_disk_usage_gb, 50.0);
  EXPECT_DOUBLE_EQ(config.recording.disk_usage.hard_limit_gb, 50.0);
  EXPECT_DOUBLE_EQ(config.recording.disk_usage.warn_usage_gb, 40.0);
}

TEST_F(ConfigParserTest, ValidateFailsWithEmptyTopicName) {
  RecorderConfig config;
  config.dataset.path = "/data";
  config.dataset.mode = "create";
  config.subscriptions.push_back({"", "std_msgs/String", 100, 100});

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate(config, error_msg));
  EXPECT_EQ(error_msg, "Subscription topic_name is empty");
}

TEST_F(ConfigParserTest, ValidateFailsWithEmptyMessageType) {
  RecorderConfig config;
  config.dataset.path = "/data";
  config.dataset.mode = "create";
  config.subscriptions.push_back({"/test", "", 100, 100});

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate(config, error_msg));
  EXPECT_EQ(error_msg, "Subscription message_type is empty");
}

TEST_F(ConfigParserTest, RegexSubscriptionCanOmitMessageType) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - topic_regex: "^/camera/.*/image_raw$"
    required: true
    qos_depth: 8
)";

  ConfigParser parser;
  RecorderConfig config;
  ASSERT_TRUE(parser.load_from_string(yaml, config));
  ASSERT_EQ(config.subscriptions.size(), 1U);
  EXPECT_TRUE(config.subscriptions[0].topic_name.empty());
  EXPECT_EQ(config.subscriptions[0].topic_regex, "^/camera/.*/image_raw$");
  EXPECT_TRUE(config.subscriptions[0].message_type.empty());
  EXPECT_TRUE(config.subscriptions[0].required);
  EXPECT_EQ(config.subscriptions[0].qos_depth, 8U);

  std::string error_msg;
  EXPECT_TRUE(ConfigParser::validate(config, error_msg)) << error_msg;
}

TEST_F(ConfigParserTest, ValidateFailsWithInvalidTopicRegex) {
  RecorderConfig config;
  config.dataset.path = "/data";
  config.dataset.mode = "create";
  SubscriptionConfig subscription;
  subscription.topic_regex = "[";
  config.subscriptions.push_back(subscription);

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate(config, error_msg));
  EXPECT_NE(error_msg.find("Subscription topic_regex contains invalid regex"), std::string::npos);
}

TEST_F(ConfigParserTest, ValidateFailsWhenSubscriptionHasNameAndTopicRegex) {
  RecorderConfig config;
  config.dataset.path = "/data";
  config.dataset.mode = "create";
  SubscriptionConfig subscription;
  subscription.topic_name = "/test";
  subscription.topic_regex = "^/test$";
  subscription.message_type = "std_msgs/String";
  config.subscriptions.push_back(subscription);

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate(config, error_msg));
  EXPECT_EQ(error_msg, "Subscription cannot set both name and topic_regex");
}

TEST_F(ConfigParserTest, ValidateFailsWithZeroBatchSize) {
  RecorderConfig config;
  config.dataset.path = "/data";
  config.dataset.mode = "create";
  config.subscriptions.push_back({"/test", "std_msgs/String", 0, 100});

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate(config, error_msg));
  EXPECT_EQ(error_msg, "Subscription batch_size must be > 0");
}

TEST_F(ConfigParserTest, ValidateFailsWithZeroQosDepth) {
  RecorderConfig config;
  config.dataset.path = "/data";
  config.dataset.mode = "create";
  config.subscriptions.push_back({"/test", "std_msgs/String", 100, 100, 0});

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate(config, error_msg));
  EXPECT_EQ(error_msg, "Subscription qos_depth must be > 0");
}

TEST_F(ConfigParserTest, NegativeQosDepthValidatesAsInvalid) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /test
    message_type: std_msgs/String
    qos_depth: -1
)";

  ConfigParser parser;
  RecorderConfig config;
  ASSERT_TRUE(parser.load_from_string(yaml, config));
  ASSERT_EQ(config.subscriptions.size(), 1);
  EXPECT_EQ(config.subscriptions[0].qos_depth, 0u);

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate(config, error_msg));
  EXPECT_EQ(error_msg, "Subscription qos_depth must be > 0");
}

TEST_F(ConfigParserTest, OversizedQosDepthFailsToParse) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /test
    message_type: std_msgs/String
    qos_depth: 9223372036854775808
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_FALSE(parser.load_from_string(yaml, config));
  EXPECT_FALSE(parser.get_last_error().empty());
}

TEST_F(ConfigParserTest, InvalidQosReliabilityFailsValidation) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /test
    message_type: std_msgs/String
    qos:
      reliability: maybe
)";

  ConfigParser parser;
  RecorderConfig config;
  ASSERT_TRUE(parser.load_from_string(yaml, config));

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate(config, error_msg));
  EXPECT_EQ(error_msg, "Subscription qos.reliability must be 'reliable', 'best_effort', or 'auto'");
}

TEST_F(ConfigParserTest, ValidateFailsWithInvalidMode) {
  RecorderConfig config;
  config.dataset.path = "/data";
  config.dataset.mode = "invalid";
  config.subscriptions.push_back({"/test", "std_msgs/String", 100, 100});

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate(config, error_msg));
  EXPECT_EQ(error_msg, "Dataset mode must be 'create' or 'append'");
}

TEST_F(ConfigParserTest, ParseRecordingTimestampOptions) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /test
    message_type: std_msgs/String
recording:
  subtract_pause_duration_from_timestamps: false
  enforce_monotonic_timestamps_per_topic: true
)";

  ConfigParser parser;
  RecorderConfig config;
  ASSERT_TRUE(parser.load_from_string(yaml, config));
  EXPECT_FALSE(config.recording.subtract_pause_duration_from_timestamps);
  EXPECT_TRUE(config.recording.enforce_monotonic_timestamps_per_topic);
}

// ============================================================================
// File I/O Tests
// ============================================================================

TEST_F(ConfigParserTest, LoadFromFile) {
  const std::string yaml = R"(
dataset:
  path: /data/recordings
  mode: create
subscriptions:
  - name: /test
    message_type: std_msgs/String
)";

  auto path = write_test_file("test_config.yaml", yaml);

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_file(path, config));
  EXPECT_EQ(config.dataset.path, "/data/recordings");

  std::string error_msg;
  EXPECT_TRUE(ConfigParser::validate(config, error_msg));
}

TEST_F(ConfigParserTest, LoadFromNonexistentFile) {
  ConfigParser parser;
  RecorderConfig config;
  EXPECT_FALSE(parser.load_from_file("/nonexistent/path.yaml", config));
  EXPECT_FALSE(parser.get_last_error().empty());
}

TEST_F(ConfigParserTest, SaveToFile) {
  RecorderConfig config;
  config.dataset.path = "/data/test";
  config.dataset.mode = "create";

  config.subscriptions.push_back({"/test_topic", "std_msgs/String", 50, 500});
  config.subscriptions[0].qos_depth = 32;
  config.recording.max_disk_usage_gb = 75.0;

  auto path = (test_dir_ / "saved_config.yaml").string();

  ConfigParser parser;
  EXPECT_TRUE(parser.save_to_file(path, config));

  // Verify file was created
  EXPECT_TRUE(fs::exists(path));

  RecorderConfig loaded;
  EXPECT_TRUE(parser.load_from_file(path, loaded));
  ASSERT_EQ(loaded.subscriptions.size(), 1);
  EXPECT_EQ(loaded.subscriptions[0].qos_depth, 32u);
}

// ============================================================================
// Edge Cases and Error Handling
// ============================================================================

TEST_F(ConfigParserTest, MalformedYamlHandling) {
  const std::string yaml = R"(
dataset:
  path: /data
  mode: [invalid yaml structure
subscriptions:
  broken
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_FALSE(parser.load_from_string(yaml, config));
  EXPECT_FALSE(parser.get_last_error().empty());
}

TEST_F(ConfigParserTest, SubscriptionsNotASequence) {
  const std::string yaml = R"(
dataset:
  path: /data
  mode: create
subscriptions:
  not_a_sequence: true
)";

  ConfigParser parser;
  RecorderConfig config;
  // Current implementation doesn't fail on parse_subscriptions returning false
  // It just skips parsing and returns true
  EXPECT_TRUE(parser.load_from_string(yaml, config));
  // But subscriptions should be empty since parsing failed
  EXPECT_TRUE(config.subscriptions.empty());
}

TEST_F(ConfigParserTest, EmptyYaml) {
  const std::string yaml = "";

  ConfigParser parser;
  RecorderConfig config;
  // Empty YAML parses to Null node, but load_from_string returns true
  EXPECT_TRUE(parser.load_from_string(yaml, config));
  // Config should have default values
  EXPECT_TRUE(config.dataset.path.empty());
  EXPECT_TRUE(config.subscriptions.empty());
}

TEST_F(ConfigParserTest, SpecialCharactersInPath) {
  const std::string yaml = R"(
dataset:
  path: /data/recordings with spaces/test!@#$%
  mode: create
subscriptions:
  - name: /test
    message_type: std_msgs/String
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));
  EXPECT_EQ(config.dataset.path, "/data/recordings with spaces/test!@#$%");
}

TEST_F(ConfigParserTest, UnicodeInTopicName) {
  const std::string yaml = R"(
dataset:
  path: /data
  mode: create
subscriptions:
  - name: /test/日本語
    message_type: std_msgs/String
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));
  EXPECT_EQ(config.subscriptions[0].topic_name, "/test/日本語");
}

// ============================================================================
// Upload Configuration Validation Tests
// ============================================================================

TEST_F(ConfigParserTest, ValidateUploadConfigDisabled) {
  UploadConfig upload;
  upload.enabled = false;

  std::string error_msg;
  EXPECT_TRUE(ConfigParser::validate_upload_config(upload, error_msg));
}

TEST_F(ConfigParserTest, ValidateUploadConfigMissingBucket) {
  UploadConfig upload;
  upload.enabled = true;
  upload.s3.bucket = "";
  upload.state_db_path = "/var/lib/axon/state.db";

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate_upload_config(upload, error_msg));
  EXPECT_NE(error_msg.find("bucket"), std::string::npos);
}

TEST_F(ConfigParserTest, ValidateUploadConfigInvalidEndpointURL) {
  UploadConfig upload;
  upload.enabled = true;
  upload.s3.bucket = "test-bucket";
  upload.s3.endpoint_url = "invalid-url-without-protocol";
  upload.state_db_path = "/var/lib/axon/state.db";

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate_upload_config(upload, error_msg));
  EXPECT_NE(error_msg.find("endpoint_url"), std::string::npos);
}

TEST_F(ConfigParserTest, ValidateUploadConfigHTTPEndpoint) {
  UploadConfig upload;
  upload.enabled = true;
  upload.s3.bucket = "test-bucket";
  upload.s3.endpoint_url = "http://localhost:9000";
  upload.s3.use_ssl = false;
  upload.state_db_path = "/var/lib/axon/state.db";

  std::string error_msg;
  EXPECT_TRUE(ConfigParser::validate_upload_config(upload, error_msg));
}

TEST_F(ConfigParserTest, ValidateUploadConfigHTTPSEndpoint) {
  UploadConfig upload;
  upload.enabled = true;
  upload.s3.bucket = "test-bucket";
  upload.s3.endpoint_url = "https://s3.amazonaws.com";
  upload.state_db_path = "/var/lib/axon/state.db";

  std::string error_msg;
  EXPECT_TRUE(ConfigParser::validate_upload_config(upload, error_msg));
}

TEST_F(ConfigParserTest, ValidateUploadConfigEmptyEndpointURL) {
  UploadConfig upload;
  upload.enabled = true;
  upload.s3.bucket = "test-bucket";
  upload.s3.endpoint_url = "";
  upload.state_db_path = "/var/lib/axon/state.db";

  std::string error_msg;
  EXPECT_TRUE(ConfigParser::validate_upload_config(upload, error_msg));
}

TEST_F(ConfigParserTest, ValidateUploadConfigInvalidNumWorkers) {
  UploadConfig upload;
  upload.enabled = true;
  upload.s3.bucket = "test-bucket";
  upload.num_workers = 0;
  upload.state_db_path = "/var/lib/axon/state.db";

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate_upload_config(upload, error_msg));
  EXPECT_NE(error_msg.find("num_workers"), std::string::npos);
}

TEST_F(ConfigParserTest, ValidateUploadConfigNumWorkersBoundary) {
  UploadConfig upload;
  upload.enabled = true;
  upload.s3.bucket = "test-bucket";
  upload.state_db_path = "/var/lib/axon/state.db";

  std::string error_msg;

  // Test lower boundary
  upload.num_workers = 1;
  EXPECT_TRUE(ConfigParser::validate_upload_config(upload, error_msg));

  // Test upper boundary
  upload.num_workers = 16;
  EXPECT_TRUE(ConfigParser::validate_upload_config(upload, error_msg));

  // Over boundary
  upload.num_workers = 17;
  EXPECT_FALSE(ConfigParser::validate_upload_config(upload, error_msg));
}

TEST_F(ConfigParserTest, ValidateUploadConfigInvalidRetryCount) {
  UploadConfig upload;
  upload.enabled = true;
  upload.s3.bucket = "test-bucket";
  upload.retry.max_retries = -1;
  upload.state_db_path = "/var/lib/axon/state.db";

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate_upload_config(upload, error_msg));
  EXPECT_NE(error_msg.find("max_retries"), std::string::npos);
}

TEST_F(ConfigParserTest, ValidateUploadConfigRetryCountBoundary) {
  UploadConfig upload;
  upload.enabled = true;
  upload.s3.bucket = "test-bucket";
  upload.state_db_path = "/var/lib/axon/state.db";

  std::string error_msg;

  upload.retry.max_retries = 0;
  EXPECT_TRUE(ConfigParser::validate_upload_config(upload, error_msg));

  upload.retry.max_retries = 100;
  EXPECT_TRUE(ConfigParser::validate_upload_config(upload, error_msg));

  upload.retry.max_retries = 101;
  EXPECT_FALSE(ConfigParser::validate_upload_config(upload, error_msg));
}

TEST_F(ConfigParserTest, ValidateUploadConfigNegativeInitialDelay) {
  UploadConfig upload;
  upload.enabled = true;
  upload.s3.bucket = "test-bucket";
  upload.retry.initial_delay_ms = -100;
  upload.state_db_path = "/var/lib/axon/state.db";

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate_upload_config(upload, error_msg));
  EXPECT_NE(error_msg.find("initial_delay_ms"), std::string::npos);
}

TEST_F(ConfigParserTest, ValidateUploadConfigInvalidDelayOrder) {
  UploadConfig upload;
  upload.enabled = true;
  upload.s3.bucket = "test-bucket";
  upload.retry.initial_delay_ms = 5000;
  upload.retry.max_delay_ms = 1000;
  upload.state_db_path = "/var/lib/axon/state.db";

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate_upload_config(upload, error_msg));
  EXPECT_NE(error_msg.find("max_delay_ms"), std::string::npos);
}

TEST_F(ConfigParserTest, ValidateUploadConfigInvalidBackpressure) {
  UploadConfig upload;
  upload.enabled = true;
  upload.s3.bucket = "test-bucket";
  upload.warn_pending_gb = -1.0;
  upload.alert_pending_gb = 10.0;
  upload.state_db_path = "/var/lib/axon/state.db";

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate_upload_config(upload, error_msg));
  EXPECT_NE(error_msg.find("backpressure"), std::string::npos);
}

TEST_F(ConfigParserTest, ValidateUploadConfigInvalidBackpressureOrder) {
  UploadConfig upload;
  upload.enabled = true;
  upload.s3.bucket = "test-bucket";
  upload.warn_pending_gb = 10.0;
  upload.alert_pending_gb = 5.0;
  upload.state_db_path = "/var/lib/axon/state.db";

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate_upload_config(upload, error_msg));
  EXPECT_NE(error_msg.find("alert_pending_gb"), std::string::npos);
}

TEST_F(ConfigParserTest, ValidateUploadConfigEmptyStateDbPath) {
  UploadConfig upload;
  upload.enabled = true;
  upload.s3.bucket = "test-bucket";
  upload.state_db_path = "";

  std::string error_msg;
  EXPECT_FALSE(ConfigParser::validate_upload_config(upload, error_msg));
  EXPECT_NE(error_msg.find("state_db_path"), std::string::npos);
}

TEST_F(ConfigParserTest, ValidateUploadPolicyConfig) {
  UploadConfig upload;
  upload.enabled = true;
  upload.s3.bucket = "test-bucket";
  upload.state_db_path = "/var/lib/axon/state.db";
  upload.policy.enabled = true;
  upload.policy.rules.push_back(
    {"nav-core",
     10,
     {{"/odom"}, {"^/nav/.*"}, {"/debug/raw"}, {}},
     {{}, {}, {}, {"^debug_msgs/.*"}},
     {true, 0.0, 0},
     20.0}
  );

  std::string error_msg;
  EXPECT_TRUE(ConfigParser::validate_upload_config(upload, error_msg));

  upload.policy.staging_cleanup_age_hours = -1;
  EXPECT_FALSE(ConfigParser::validate_upload_config(upload, error_msg));
  EXPECT_NE(error_msg.find("staging_cleanup_age_hours"), std::string::npos);
  upload.policy.staging_cleanup_age_hours = 168;

  upload.policy.staging_cleanup_interval_ms = -1;
  EXPECT_FALSE(ConfigParser::validate_upload_config(upload, error_msg));
  EXPECT_NE(error_msg.find("staging_cleanup_interval_ms"), std::string::npos);
  upload.policy.staging_cleanup_interval_ms = 3600000;

  upload.policy.rules[0].trigger.on_task_complete = false;
  upload.policy.rules[0].trigger.min_file_size_mb = 0.0;
  upload.policy.rules[0].trigger.interval_sec = 0;
  EXPECT_FALSE(ConfigParser::validate_upload_config(upload, error_msg));
  EXPECT_NE(error_msg.find("trigger"), std::string::npos);

  upload.policy.rules[0].trigger.on_task_complete = true;
  upload.policy.rules.push_back(upload.policy.rules[0]);
  EXPECT_FALSE(ConfigParser::validate_upload_config(upload, error_msg));
  EXPECT_NE(error_msg.find("Duplicate"), std::string::npos);
}

// ============================================================================
// Parse Individual Sections Tests
// ============================================================================

TEST_F(ConfigParserTest, ParseDatasetAllFields) {
  const std::string yaml = R"(
dataset:
  path: /custom/path
  mode: create
  stats_file_path: /tmp/custom_stats.json
subscriptions:
  - name: /test
    message_type: std_msgs/String
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));

  EXPECT_EQ(config.dataset.path, "/custom/path");
  EXPECT_EQ(config.dataset.mode, "create");
  EXPECT_EQ(config.dataset.stats_file_path, "/tmp/custom_stats.json");
}

TEST_F(ConfigParserTest, ParseDatasetPartialFields) {
  const std::string yaml = R"(
dataset:
  path: /only/path
subscriptions:
  - name: /test
    message_type: std_msgs/String
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));

  EXPECT_EQ(config.dataset.path, "/only/path");
  EXPECT_EQ(config.dataset.mode, "append");                                          // Default
  EXPECT_EQ(config.dataset.stats_file_path, "/axon/recording/recorder_stats.json");  // Default
}

TEST_F(ConfigParserTest, ParseRecordingAllOptions) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /test
    message_type: std_msgs/String
recording:
  max_disk_usage_gb: 200.5
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));
  EXPECT_DOUBLE_EQ(config.recording.max_disk_usage_gb, 200.5);
}

TEST_F(ConfigParserTest, ParseLoggingOnlyConsole) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /test
    message_type: std_msgs/String
logging:
  console:
    enabled: true
    colors: true
    level: warn
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));

  EXPECT_TRUE(config.logging.console_enabled);
  EXPECT_TRUE(config.logging.console_colors);
  EXPECT_EQ(config.logging.console_level, "warn");
  EXPECT_FALSE(config.logging.file_enabled);
}

TEST_F(ConfigParserTest, ParseLoggingOnlyFile) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /test
    message_type: std_msgs/String
logging:
  file:
    enabled: true
    level: error
    directory: /tmp/logs
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));

  EXPECT_TRUE(config.logging.console_enabled);      // Default
  EXPECT_EQ(config.logging.console_level, "info");  // Default
  EXPECT_TRUE(config.logging.file_enabled);
  EXPECT_EQ(config.logging.file_level, "error");
  EXPECT_EQ(config.logging.file_directory, "/tmp/logs");
}

TEST_F(ConfigParserTest, ParseLoggingEmptySection) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /test
    message_type: std_msgs/String
logging:
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));

  // Should use defaults
  EXPECT_TRUE(config.logging.console_enabled);
  EXPECT_FALSE(config.logging.file_enabled);
}

TEST_F(ConfigParserTest, ParseUploadMinimalConfig) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /test
    message_type: std_msgs/String
upload:
  enabled: true
  s3:
    bucket: minimal-bucket
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));

  EXPECT_TRUE(config.upload.enabled);
  EXPECT_EQ(config.upload.s3.bucket, "minimal-bucket");
  EXPECT_EQ(config.upload.s3.region, "us-east-1");  // Default
  EXPECT_TRUE(config.upload.s3.use_ssl);            // Default
  EXPECT_EQ(config.upload.num_workers, 2);          // Default
  EXPECT_EQ(config.upload.retry.max_retries, 5);    // Default
}

TEST_F(ConfigParserTest, ParseUploadFullConfig) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /test
    message_type: std_msgs/String
upload:
  enabled: true
  s3:
    endpoint_url: https://s3.amazonaws.com
    bucket: my-bucket
    region: us-west-2
    use_ssl: true
    verify_ssl: true
  retry:
    max_retries: 3
    initial_delay_ms: 500
    max_delay_ms: 60000
    exponential_base: 2.0
    jitter: true
  num_workers: 4
  state_db_path: /var/lib/axon/state.db
  delete_after_upload: true
  failed_uploads_dir: /data/failed
  warn_pending_gb: 5.0
  alert_pending_gb: 10.0
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));

  EXPECT_TRUE(config.upload.enabled);
  EXPECT_EQ(config.upload.s3.endpoint_url, "https://s3.amazonaws.com");
  EXPECT_EQ(config.upload.s3.bucket, "my-bucket");
  EXPECT_EQ(config.upload.s3.region, "us-west-2");
  EXPECT_EQ(config.upload.retry.max_retries, 3);
  EXPECT_EQ(config.upload.num_workers, 4);
}

TEST_F(ConfigParserTest, ParseUploadPolicyConfig) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /test
    message_type: std_msgs/String
upload:
  enabled: true
  s3:
    bucket: policy-bucket
  policy:
    enabled: true
    dry_run: true
    staging_dir: /var/lib/axon/transfer/staging
    staging_cleanup_age_hours: 24
    staging_cleanup_interval_ms: 60000
    rules:
      - name: navigation-core
        priority: 10
        topics:
          include_exact:
            - /odom
            - /tf
          include_regex:
            - "^/nav/.*"
          exclude_exact:
            - /debug/raw_pointcloud
          exclude_regex: []
        message_types:
          include_exact:
            - nav_msgs/Odometry
          include_regex: []
          exclude_exact: []
          exclude_regex:
            - "^debug_msgs/.*"
        trigger:
          on_task_complete: true
          min_file_size_mb: 128
          interval_sec: 300
        bandwidth_limit_mbps: 20
)";

  ConfigParser parser;
  RecorderConfig config;
  ASSERT_TRUE(parser.load_from_string(yaml, config));

  ASSERT_TRUE(config.upload.policy.enabled);
  EXPECT_TRUE(config.upload.policy.dry_run);
  EXPECT_EQ(config.upload.policy.staging_dir, "/var/lib/axon/transfer/staging");
  EXPECT_EQ(config.upload.policy.staging_cleanup_age_hours, 24);
  EXPECT_EQ(config.upload.policy.staging_cleanup_interval_ms, 60000);
  ASSERT_EQ(config.upload.policy.rules.size(), 1);
  const auto& rule = config.upload.policy.rules[0];
  EXPECT_EQ(rule.name, "navigation-core");
  EXPECT_EQ(rule.priority, 10);
  ASSERT_EQ(rule.topics.include_exact.size(), 2);
  EXPECT_EQ(rule.topics.include_exact[0], "/odom");
  ASSERT_EQ(rule.topics.include_regex.size(), 1);
  EXPECT_EQ(rule.topics.include_regex[0], "^/nav/.*");
  ASSERT_EQ(rule.message_types.include_exact.size(), 1);
  EXPECT_EQ(rule.message_types.include_exact[0], "nav_msgs/Odometry");
  ASSERT_EQ(rule.message_types.exclude_regex.size(), 1);
  EXPECT_EQ(rule.message_types.exclude_regex[0], "^debug_msgs/.*");
  EXPECT_TRUE(rule.trigger.on_task_complete);
  EXPECT_DOUBLE_EQ(rule.trigger.min_file_size_mb, 128.0);
  EXPECT_EQ(rule.trigger.interval_sec, 300);
  EXPECT_DOUBLE_EQ(rule.bandwidth_limit_mbps, 20.0);

  std::string error_msg;
  EXPECT_TRUE(ConfigParser::validate_upload_config(config.upload, error_msg));
}

// ============================================================================
// Multiple Subscriptions Tests
// ============================================================================

TEST_F(ConfigParserTest, MultipleSubscriptionsWithDifferentConfigs) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /camera/left
    message_type: sensor_msgs/Image
    batch_size: 10
  - name: /camera/right
    message_type: sensor_msgs/Image
    batch_size: 10
  - name: /imu
    message_type: sensor_msgs/Imu
    batch_size: 500
  - name: /lidar
    message_type: sensor_msgs/PointCloud2
    batch_size: 5
    flush_interval_ms: 5000
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));

  ASSERT_EQ(config.subscriptions.size(), 4);
  EXPECT_EQ(config.subscriptions[0].topic_name, "/camera/left");
  EXPECT_EQ(config.subscriptions[1].topic_name, "/camera/right");
  EXPECT_EQ(config.subscriptions[2].topic_name, "/imu");
  EXPECT_EQ(config.subscriptions[3].topic_name, "/lidar");
  EXPECT_EQ(config.subscriptions[3].flush_interval_ms, 5000);
}

// ============================================================================
// Plugin Configuration Tests
// ============================================================================

TEST_F(ConfigParserTest, ParsePluginPath) {
  const std::string yaml = R"(
plugin:
  path: /custom/lib/libaxon_ros1.so
dataset:
  path: /data
subscriptions:
  - name: /test
    message_type: std_msgs/String
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));
  EXPECT_EQ(config.plugin_path, "/custom/lib/libaxon_ros1.so");
}

TEST_F(ConfigParserTest, ParseWithoutPluginSection) {
  const std::string yaml = R"(
dataset:
  path: /data
subscriptions:
  - name: /test
    message_type: std_msgs/String
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_TRUE(parser.load_from_string(yaml, config));
  EXPECT_TRUE(config.plugin_path.empty());
}

// ============================================================================
// Error Message Tests
// ============================================================================

TEST_F(ConfigParserTest, GetErrorMessageOnFailure) {
  const std::string yaml = R"(
dataset:
  path: /data
  mode: [invalid yaml structure
subscriptions:
  broken
)";

  ConfigParser parser;
  RecorderConfig config;
  EXPECT_FALSE(parser.load_from_string(yaml, config));
  std::string error = parser.get_last_error();
  EXPECT_FALSE(error.empty());
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
