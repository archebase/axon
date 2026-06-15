// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#ifndef AXON_RECORDER_CONFIG_PARSER_HPP
#define AXON_RECORDER_CONFIG_PARSER_HPP

#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>

#include <memory>
#include <string>
#include <vector>

// Forward declaration in global namespace
namespace axon {
namespace logging {
struct LoggingConfig;
}
}  // namespace axon

namespace axon {
namespace recorder {

// Forward declarations (all defined in recorder.hpp)
struct SubscriptionConfig;
struct DatasetConfig;
struct RecordingConfig;
struct S3Config;
struct RetryConfig;
struct UploadConfig;
struct LoggingConfig;
struct IncidentBundleConfig;
struct HttpServerConfig;
struct RpcModeConfig;
struct SecurityConfig;
struct RecorderConfig;

/**
 * Convert LoggingConfig to axon::logging::LoggingConfig.
 * This bridges the YAML parser output to the logging library input.
 */
void convert_logging_config(
  const LoggingConfig& yaml_config, ::axon::logging::LoggingConfig& log_config
);

class ConfigParser {
public:
  ConfigParser() = default;

  /**
   * Load configuration from YAML file
   */
  bool load_from_file(const std::string& path, RecorderConfig& config);

  /**
   * Load configuration from YAML string
   */
  bool load_from_string(const std::string& yaml_content, RecorderConfig& config);

  /**
   * Save configuration to YAML file
   */
  bool save_to_file(const std::string& path, const RecorderConfig& config);

  /**
   * Validate configuration
   */
  static bool validate(const RecorderConfig& config, std::string& error_msg);

  /**
   * Validate upload configuration when enabled
   */
  static bool validate_upload_config(const UploadConfig& upload, std::string& error_msg);

  /**
   * Build validation-only diagnostics for static subscriptions after applying
   * recording.topic_policy. This does not require middleware discovery.
   */
  static nlohmann::json build_topic_policy_report(const RecorderConfig& config);

  /**
   * Get last error message
   */
  std::string get_last_error() const {
    return last_error_;
  }

private:
  bool parse_dataset(const YAML::Node& node, DatasetConfig& dataset);
  bool parse_subscriptions(const YAML::Node& node, std::vector<SubscriptionConfig>& subscriptions);
  bool parse_recording(const YAML::Node& node, RecordingConfig& recording);
  bool parse_logging(const YAML::Node& node, LoggingConfig& logging);
  bool parse_upload(const YAML::Node& node, UploadConfig& upload);
  bool parse_incident_bundle(const YAML::Node& node, IncidentBundleConfig& incident_bundle);
  bool parse_http_server(const YAML::Node& node, HttpServerConfig& http_server);
  bool parse_rpc(const YAML::Node& node, RpcModeConfig& rpc);
  bool parse_security(const YAML::Node& node, SecurityConfig& security);

  // Last error message
  mutable std::string last_error_;
};

}  // namespace recorder
}  // namespace axon

#endif  // AXON_RECORDER_CONFIG_PARSER_HPP
