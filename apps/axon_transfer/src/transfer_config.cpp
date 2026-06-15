// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#include "transfer_config.hpp"

#include <yaml-cpp/yaml.h>

#include <cstdlib>
#include <iostream>
#include <utility>
#include <vector>

namespace axon {
namespace transfer {

namespace {

std::string get_env(const char* name, const std::string& default_val) {
  const char* val = std::getenv(name);
  return (val && val[0] != '\0') ? std::string(val) : default_val;
}

std::chrono::milliseconds get_env_ms(const char* name, std::chrono::milliseconds default_val) {
  const char* val = std::getenv(name);
  if (!val) {
    return default_val;
  }
  try {
    return std::chrono::milliseconds(std::stoll(val));
  } catch (...) {
    return default_val;
  }
}

bool get_env_bool(const char* name, bool default_val) {
  const char* val = std::getenv(name);
  if (!val) {
    return default_val;
  }
  return std::string(val) == "true" || std::string(val) == "1" || std::string(val) == "yes";
}

std::vector<std::string> parse_string_sequence(const YAML::Node& node) {
  std::vector<std::string> values;
  if (!node || !node.IsSequence()) {
    return values;
  }
  for (const auto& item : node) {
    values.push_back(item.as<std::string>());
  }
  return values;
}

void parse_policy_filter_set(const YAML::Node& node, PolicyFilterSet& filters) {
  if (!node || !node.IsMap()) {
    return;
  }
  if (node["include_exact"]) {
    filters.include_exact = parse_string_sequence(node["include_exact"]);
  }
  if (node["include_regex"]) {
    filters.include_regex = parse_string_sequence(node["include_regex"]);
  }
  if (node["exclude_exact"]) {
    filters.exclude_exact = parse_string_sequence(node["exclude_exact"]);
  }
  if (node["exclude_regex"]) {
    filters.exclude_regex = parse_string_sequence(node["exclude_regex"]);
  }
}

void parse_upload_policy(const YAML::Node& node, UploadPolicyConfig& policy) {
  if (!node || !node.IsMap()) {
    return;
  }
  policy.enabled = node["enabled"].as<bool>(policy.enabled);
  policy.dry_run = node["dry_run"].as<bool>(policy.dry_run);
  policy.staging_dir = node["staging_dir"].as<std::string>(policy.staging_dir);
  policy.staging_cleanup_age_hours =
    node["staging_cleanup_age_hours"].as<int>(policy.staging_cleanup_age_hours);
  policy.staging_cleanup_interval_ms =
    node["staging_cleanup_interval_ms"].as<int>(policy.staging_cleanup_interval_ms);

  if (!node["rules"] || !node["rules"].IsSequence()) {
    return;
  }
  policy.rules.clear();
  for (const auto& rule_node : node["rules"]) {
    if (!rule_node.IsMap()) {
      continue;
    }
    PolicyRuleConfig rule;
    rule.name = rule_node["name"].as<std::string>("");
    rule.priority = rule_node["priority"].as<int>(rule.priority);
    if (rule_node["topics"]) {
      parse_policy_filter_set(rule_node["topics"], rule.topics);
    }
    if (rule_node["message_types"]) {
      parse_policy_filter_set(rule_node["message_types"], rule.message_types);
    }
    if (rule_node["trigger"] && rule_node["trigger"].IsMap()) {
      const auto trigger = rule_node["trigger"];
      rule.trigger.on_task_complete =
        trigger["on_task_complete"].as<bool>(rule.trigger.on_task_complete);
      rule.trigger.min_file_size_mb =
        trigger["min_file_size_mb"].as<double>(rule.trigger.min_file_size_mb);
      rule.trigger.interval_sec = trigger["interval_sec"].as<int>(rule.trigger.interval_sec);
    }
    rule.bandwidth_limit_mbps =
      rule_node["bandwidth_limit_mbps"].as<double>(rule.bandwidth_limit_mbps);
    policy.rules.push_back(std::move(rule));
  }
}

}  // namespace

TransferConfig load_config(const std::string& yaml_path) {
  TransferConfig config;

  YAML::Node yaml;
  try {
    yaml = YAML::LoadFile(yaml_path);
  } catch (const std::exception& e) {
    std::cerr << "Failed to load config file " << yaml_path << ": " << e.what() << "\n";
    throw;
  }

  config.device_id = get_env("AXON_DEVICE_ID", yaml["device_id"].as<std::string>(""));
  config.factory_id = get_env("AXON_FACTORY_ID", yaml["factory_id"].as<std::string>(""));

  config.ws.url = get_env("AXON_TRANSFER_WS_URL", config.ws.url);

  if (yaml["ws"]) {
    config.ws.url =
      get_env("AXON_TRANSFER_WS_URL", yaml["ws"]["url"].as<std::string>(config.ws.url));
    config.ws.ping_interval_ms =
      std::chrono::milliseconds(yaml["ws"]["ping_interval_ms"].as<int>(30000));
    config.ws.ping_timeout_ms =
      std::chrono::milliseconds(yaml["ws"]["ping_timeout_ms"].as<int>(10000));

    if (yaml["ws"]["reconnect"]) {
      config.ws.reconnect.initial_delay_ms =
        std::chrono::milliseconds(yaml["ws"]["reconnect"]["initial_delay_ms"].as<int>(1000));
      config.ws.reconnect.backoff_multiplier =
        yaml["ws"]["reconnect"]["backoff_multiplier"].as<double>(2.0);
      config.ws.reconnect.max_delay_ms =
        std::chrono::milliseconds(yaml["ws"]["reconnect"]["max_delay_ms"].as<int>(60000));
      config.ws.reconnect.jitter_factor = yaml["ws"]["reconnect"]["jitter_factor"].as<double>(0.2);
    }
  }

  if (yaml["scanner"]) {
    config.scanner.data_dir = get_env(
      "AXON_TRANSFER_DATA_DIR", yaml["scanner"]["data_dir"].as<std::string>(config.scanner.data_dir)
    );
    config.scanner.require_json_sidecar =
      yaml["scanner"]["require_json_sidecar"].as<bool>(config.scanner.require_json_sidecar);
    config.scanner.completion_marker_suffix =
      yaml["scanner"]["completion_marker_suffix"].as<std::string>(
        config.scanner.completion_marker_suffix
      );
    config.scanner.min_ready_age_ms = std::chrono::milliseconds(
      yaml["scanner"]["min_ready_age_ms"].as<int>(config.scanner.min_ready_age_ms.count())
    );
  } else {
    config.scanner.data_dir = get_env("AXON_TRANSFER_DATA_DIR", config.scanner.data_dir);
  }

  if (yaml["uploader"]) {
    config.uploader.state_db_path =
      yaml["uploader"]["state_db_path"].as<std::string>(config.uploader.state_db_path);
    config.uploader.delete_after_upload = get_env_bool(
      "AXON_TRANSFER_DELETE_AFTER_UPLOAD", yaml["uploader"]["delete_after_upload"].as<bool>(true)
    );
    config.uploader.failed_uploads_dir =
      yaml["uploader"]["failed_uploads_dir"].as<std::string>(config.uploader.failed_uploads_dir);
    config.uploader.num_workers = yaml["uploader"]["num_workers"].as<int>(2);
    config.uploader.bandwidth_limit_mbps =
      yaml["uploader"]["bandwidth_limit_mbps"].as<double>(config.uploader.bandwidth_limit_mbps);

    if (yaml["uploader"]["s3"]) {
      config.uploader.s3.endpoint_url =
        get_env("AXON_S3_ENDPOINT", yaml["uploader"]["s3"]["endpoint_url"].as<std::string>(""));
      config.uploader.s3.bucket =
        get_env("AXON_S3_BUCKET", yaml["uploader"]["s3"]["bucket"].as<std::string>(""));
      config.uploader.s3.region =
        yaml["uploader"]["s3"]["region"].as<std::string>("cn-northwest-1");
      config.uploader.s3.access_key =
        get_env("AWS_ACCESS_KEY_ID", yaml["uploader"]["s3"]["access_key"].as<std::string>(""));
      config.uploader.s3.secret_key =
        get_env("AWS_SECRET_ACCESS_KEY", yaml["uploader"]["s3"]["secret_key"].as<std::string>(""));
      config.uploader.s3.part_size = yaml["uploader"]["s3"]["part_size"].as<uint64_t>(67108864);
      config.uploader.s3.connect_timeout_ms =
        yaml["uploader"]["s3"]["connect_timeout_ms"].as<int>(10000);
      config.uploader.s3.request_timeout_ms =
        yaml["uploader"]["s3"]["request_timeout_ms"].as<int>(300000);
    }

    if (yaml["uploader"]["retry"]) {
      config.uploader.retry.max_retries = yaml["uploader"]["retry"]["max_retries"].as<int>(5);
      config.uploader.retry.initial_delay_ms =
        std::chrono::milliseconds(yaml["uploader"]["retry"]["initial_delay_ms"].as<int>(1000));
      config.uploader.retry.max_delay_ms =
        std::chrono::milliseconds(yaml["uploader"]["retry"]["max_delay_ms"].as<int>(300000));
      config.uploader.retry.backoff_base =
        yaml["uploader"]["retry"]["backoff_base"].as<double>(2.0);
    }

    if (yaml["uploader"]["cleanup_retry"]) {
      config.uploader.cleanup_retry.max_retries =
        yaml["uploader"]["cleanup_retry"]["max_retries"].as<int>(5);
      config.uploader.cleanup_retry.initial_delay_ms = std::chrono::milliseconds(
        yaml["uploader"]["cleanup_retry"]["initial_delay_ms"].as<int>(30000)
      );
      config.uploader.cleanup_retry.backoff_multiplier =
        yaml["uploader"]["cleanup_retry"]["backoff_multiplier"].as<double>(2.0);
      const auto cleanup_max_delay_ms =
        yaml["uploader"]["cleanup_retry"]["max_delay_ms"].as<int>(600000);
      config.uploader.cleanup_retry.max_delay_ms = std::chrono::milliseconds(cleanup_max_delay_ms);
    }

    if (yaml["uploader"]["policy"]) {
      parse_upload_policy(yaml["uploader"]["policy"], config.uploader.policy);
    }
  }

  if (config.ws.url.empty()) {
    config.ws.url = "ws://localhost:8090/transfer";
  }

  return config;
}

}  // namespace transfer
}  // namespace axon
