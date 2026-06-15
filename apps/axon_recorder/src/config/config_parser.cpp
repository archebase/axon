// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#include "config_parser.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cctype>
#include <fstream>
#include <optional>
#include <regex>
#include <set>
#include <sstream>
#include <utility>

#include "../core/recorder.hpp"

// Logging infrastructure
#define AXON_LOG_COMPONENT "config_parser"
#include <axon_log_init.hpp>
#include <axon_log_macros.hpp>

using axon::logging::kv;

namespace axon {
namespace recorder {

namespace {

void apply_sidecar_enabled(RecordingConfig& recording, bool enabled) {
  recording.sidecar_json_enabled = enabled;
  recording.sidecar_generation_mode = enabled ? "always" : "none";
}

void apply_sidecar_generation_mode(RecordingConfig& recording, std::string mode) {
  if (mode == "disabled" || mode == "off") {
    mode = "none";
  } else if (mode == "enabled" || mode == "on" || mode == "true") {
    mode = "always";
  }
  if (mode != "always" && mode != "transient" && mode != "none") {
    mode = "always";
  }
  recording.sidecar_generation_mode = mode;
  recording.sidecar_json_enabled = mode != "none";
}

std::string trim_ascii(std::string value) {
  auto not_space = [](unsigned char c) {
    return !std::isspace(c);
  };
  value.erase(value.begin(), std::find_if(value.begin(), value.end(), not_space));
  value.erase(std::find_if(value.rbegin(), value.rend(), not_space).base(), value.end());
  return value;
}

std::string normalize_qos_policy_token(std::string value) {
  value = trim_ascii(std::move(value));
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
    if (c == '-' || std::isspace(c)) {
      return '_';
    }
    return static_cast<char>(std::tolower(c));
  });
  return value;
}

bool yaml_node_has_value(const YAML::Node& node) {
  if (!node || node.IsNull()) {
    return false;
  }
  if (!node.IsScalar()) {
    return true;
  }
  return !trim_ascii(node.as<std::string>()).empty();
}

bool is_auto_qos_token(const YAML::Node& node) {
  return yaml_node_has_value(node) && node.IsScalar() &&
         normalize_qos_policy_token(node.as<std::string>()) == "auto";
}

std::optional<size_t> parse_optional_qos_depth(const YAML::Node& node) {
  if (!yaml_node_has_value(node)) {
    return std::nullopt;
  }
  const auto depth = node.as<long long>();
  return depth > 0 ? std::optional<size_t>(static_cast<size_t>(depth)) : std::optional<size_t>(0);
}

void parse_optional_nested_qos_depth(const YAML::Node& node, RosQosConfig& qos, size_t& qos_depth) {
  if (!yaml_node_has_value(node)) {
    return;
  }
  if (is_auto_qos_token(node)) {
    qos.depth_auto = true;
    return;
  }
  const auto depth = node.as<long long>();
  qos.depth =
    depth > 0 ? std::optional<size_t>(static_cast<size_t>(depth)) : std::optional<size_t>(0);
  qos_depth = *qos.depth;
}

std::optional<std::string> parse_optional_qos_policy(const YAML::Node& node) {
  if (!yaml_node_has_value(node)) {
    return std::nullopt;
  }
  return normalize_qos_policy_token(node.as<std::string>());
}

std::optional<std::string> parse_optional_qos_reliability(const YAML::Node& node) {
  if (!yaml_node_has_value(node)) {
    return std::nullopt;
  }
  try {
    return node.as<bool>() ? std::optional<std::string>("reliable")
                           : std::optional<std::string>("best_effort");
  } catch (...) {
  }
  return normalize_qos_policy_token(node.as<std::string>());
}

void parse_ros_qos_node(const YAML::Node& node, RosQosConfig& qos, size_t& qos_depth) {
  if (!node || !node.IsMap()) {
    return;
  }
  if (auto mode = parse_optional_qos_policy(node["mode"])) {
    qos.mode = mode;
    qos.auto_mode = *mode == "auto";
  }
  if (node["depth"]) {
    parse_optional_nested_qos_depth(node["depth"], qos, qos_depth);
  }
  if (node["qos_depth"]) {
    parse_optional_nested_qos_depth(node["qos_depth"], qos, qos_depth);
  }
  if (auto reliability = parse_optional_qos_reliability(node["reliability"])) {
    qos.reliability = reliability;
  }
  if (auto reliability = parse_optional_qos_reliability(node["reliable"])) {
    qos.reliability = reliability;
  }
  if (auto durability = parse_optional_qos_policy(node["durability"])) {
    qos.durability = durability;
  }
  if (auto history = parse_optional_qos_policy(node["history"])) {
    qos.history = history;
  }
}

bool valid_qos_reliability(const std::string& value) {
  return value == "reliable" || value == "best_effort" || value == "auto";
}

bool valid_qos_durability(const std::string& value) {
  return value == "volatile" || value == "transient_local" || value == "auto";
}

bool valid_qos_history(const std::string& value) {
  return value == "keep_last" || value == "keep_all" || value == "auto";
}

bool validate_ros_qos_config(const RosQosConfig& qos, std::string& error_msg) {
  if (qos.mode.has_value() && *qos.mode != "auto") {
    error_msg = "Subscription qos.mode must be 'auto'";
    return false;
  }
  if (qos.depth.has_value() && *qos.depth == 0) {
    error_msg = "Subscription qos.depth must be > 0";
    return false;
  }
  if (qos.depth_auto && qos.depth.has_value()) {
    error_msg = "Subscription qos.depth cannot be both auto and numeric";
    return false;
  }
  if (qos.reliability.has_value() && !valid_qos_reliability(*qos.reliability)) {
    error_msg = "Subscription qos.reliability must be 'reliable', 'best_effort', or 'auto'";
    return false;
  }
  if (qos.durability.has_value() && !valid_qos_durability(*qos.durability)) {
    error_msg = "Subscription qos.durability must be 'volatile', 'transient_local', or 'auto'";
    return false;
  }
  if (qos.history.has_value() && !valid_qos_history(*qos.history)) {
    error_msg = "Subscription qos.history must be 'keep_last', 'keep_all', or 'auto'";
    return false;
  }
  return true;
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

void parse_upload_policy_filter_set(const YAML::Node& node, UploadPolicyFilterSet& filters) {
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

void parse_topic_policy(const YAML::Node& node, TopicPolicyConfig& policy) {
  if (!node || !node.IsMap()) {
    return;
  }

  auto parse_any_sequence = [&](std::initializer_list<const char*> keys) {
    std::vector<std::string> values;
    for (const char* key : keys) {
      if (node[key]) {
        values = parse_string_sequence(node[key]);
        break;
      }
    }
    return values;
  };

  policy.allow_exact = parse_any_sequence({"allow_exact", "include_exact"});
  policy.allow_regex = parse_any_sequence({"allow_regex", "include_regex"});
  policy.deny_exact = parse_any_sequence({"deny_exact", "exclude_exact"});
  policy.deny_regex = parse_any_sequence({"deny_regex", "exclude_regex"});
}

void parse_upload_policy(const YAML::Node& node, UploadPolicyConfig& policy) {
  if (!node || !node.IsMap()) {
    return;
  }
  if (node["enabled"]) {
    policy.enabled = node["enabled"].as<bool>();
  }
  if (node["dry_run"]) {
    policy.dry_run = node["dry_run"].as<bool>();
  }
  if (node["staging_dir"]) {
    policy.staging_dir = node["staging_dir"].as<std::string>();
  }
  if (node["staging_cleanup_age_hours"]) {
    policy.staging_cleanup_age_hours = node["staging_cleanup_age_hours"].as<int>();
  }
  if (node["staging_cleanup_interval_ms"]) {
    policy.staging_cleanup_interval_ms = node["staging_cleanup_interval_ms"].as<int>();
  }
  if (!node["rules"] || !node["rules"].IsSequence()) {
    return;
  }

  policy.rules.clear();
  for (const auto& rule_node : node["rules"]) {
    if (!rule_node.IsMap()) {
      continue;
    }
    UploadPolicyRuleConfig rule;
    if (rule_node["name"]) {
      rule.name = rule_node["name"].as<std::string>();
    }
    if (rule_node["priority"]) {
      rule.priority = rule_node["priority"].as<int>();
    }
    if (rule_node["topics"]) {
      parse_upload_policy_filter_set(rule_node["topics"], rule.topics);
    }
    if (rule_node["message_types"]) {
      parse_upload_policy_filter_set(rule_node["message_types"], rule.message_types);
    }
    if (rule_node["trigger"] && rule_node["trigger"].IsMap()) {
      const auto trigger = rule_node["trigger"];
      if (trigger["on_task_complete"]) {
        rule.trigger.on_task_complete = trigger["on_task_complete"].as<bool>();
      }
      if (trigger["min_file_size_mb"]) {
        rule.trigger.min_file_size_mb = trigger["min_file_size_mb"].as<double>();
      }
      if (trigger["interval_sec"]) {
        rule.trigger.interval_sec = trigger["interval_sec"].as<int>();
      }
    }
    if (rule_node["bandwidth_limit_mbps"]) {
      rule.bandwidth_limit_mbps = rule_node["bandwidth_limit_mbps"].as<double>();
    }
    policy.rules.push_back(std::move(rule));
  }
}

}  // namespace

// ============================================================================
// YAML to JSON conversion helper
// ============================================================================

static nlohmann::json yaml_node_to_json(const YAML::Node& node) {
  switch (node.Type()) {
    case YAML::NodeType::Null:
      return nullptr;
    case YAML::NodeType::Scalar: {
      // Try integer, then double, then bool, then string
      try {
        return node.as<int64_t>();
      } catch (...) {
      }
      try {
        return node.as<double>();
      } catch (...) {
      }
      try {
        return node.as<bool>();
      } catch (...) {
      }
      return node.as<std::string>();
    }
    case YAML::NodeType::Sequence: {
      nlohmann::json arr = nlohmann::json::array();
      for (const auto& item : node) {
        arr.push_back(yaml_node_to_json(item));
      }
      return arr;
    }
    case YAML::NodeType::Map: {
      nlohmann::json obj = nlohmann::json::object();
      for (const auto& kv : node) {
        obj[kv.first.as<std::string>()] = yaml_node_to_json(kv.second);
      }
      return obj;
    }
    default:
      return nullptr;
  }
}

// ============================================================================
// ConfigParser Implementation
// ============================================================================

bool ConfigParser::load_from_file(const std::string& path, RecorderConfig& config) {
  std::ifstream file(path);
  if (!file.good()) {
    last_error_ = "Config file not found or not readable: " + path;
    return false;
  }

  try {
    YAML::Node yaml = YAML::LoadFile(path);
    return load_from_string(YAML::Dump(yaml), config);
  } catch (const YAML::Exception& e) {
    last_error_ = "Failed to parse YAML file: " + std::string(e.what());
    return false;
  }
}

bool ConfigParser::load_from_string(const std::string& yaml_content, RecorderConfig& config) {
  try {
    YAML::Node node = YAML::Load(yaml_content);

    // Hybrid recording: ordered plugin list (exclusive with plugin.path + auxiliary_paths)
    if (node["plugins"] && node["plugins"].IsSequence()) {
      config.plugin_paths_ordered.clear();
      for (const auto& item : node["plugins"]) {
        std::string p;
        if (item.IsMap() && item["path"]) {
          p = item["path"].as<std::string>();
        } else if (item.IsScalar()) {
          p = item.as<std::string>();
        }
        if (!p.empty()) {
          config.plugin_paths_ordered.push_back(p);
        }
      }
    }

    // Parse plugin configuration (optional, for backwards compatibility)
    if (node["plugin"]) {
      if (config.plugin_paths_ordered.empty() && node["plugin"]["path"]) {
        config.plugin_path = node["plugin"]["path"].as<std::string>();
      }
      if (config.plugin_paths_ordered.empty() && node["plugin"]["auxiliary_paths"] &&
          node["plugin"]["auxiliary_paths"].IsSequence()) {
        for (const auto& ap : node["plugin"]["auxiliary_paths"]) {
          config.auxiliary_plugin_paths.push_back(ap.as<std::string>());
        }
      }
    }

    // Serialize the entire YAML document as JSON for the plugin's init() call.
    // The plugin is responsible for extracting the section it needs (e.g. "udp").
    config.plugin_config = yaml_node_to_json(node).dump();

    // Auto-populate subscriptions from UDP streams if no subscriptions are explicitly configured.
    // This ensures per-topic workers are created and the message callback is registered.
    if (config.subscriptions.empty() && node["udp"] && node["udp"]["streams"]) {
      for (const auto& stream : node["udp"]["streams"]) {
        bool enabled = true;
        if (stream["enabled"]) {
          enabled = stream["enabled"].as<bool>();
        }
        if (!enabled) {
          continue;
        }
        std::string topic;
        if (stream["topic"]) {
          topic = stream["topic"].as<std::string>();
        }
        if (topic.empty()) {
          std::string name = stream["name"] ? stream["name"].as<std::string>() : "(unnamed)";
          AXON_LOG_WARN("Skipping UDP stream with empty topic: " << kv("name", name));
          continue;
        }
        SubscriptionConfig sub;
        sub.topic_name = topic;
        sub.message_type = "axon_udp/json";
        sub.batch_size = 1;
        sub.flush_interval_ms = 100;
        config.subscriptions.push_back(sub);
      }
    }

    // Parse dataset config
    if (node["dataset"]) {
      parse_dataset(node["dataset"], config.dataset);
      // Copy dataset.output_file to config.output_file for backward compatibility
      if (node["dataset"]["output_file"]) {
        config.output_file = node["dataset"]["output_file"].as<std::string>();
        config.output_file_is_explicit = true;
      }
      // Map dataset.queue_size to queue_capacity (per-topic SPSC queue depth).
      // This field was documented in default_config_ros1.yaml but previously
      // silently ignored because parse_dataset() only touches DatasetConfig.
      if (node["dataset"]["queue_size"]) {
        config.queue_capacity = node["dataset"]["queue_size"].as<size_t>();
      }
    }

    // Parse subscriptions
    if (node["subscriptions"]) {
      parse_subscriptions(node["subscriptions"], config.subscriptions);
    }

    // Parse recording config
    if (node["recording"]) {
      parse_recording(node["recording"], config.recording);
    }

    // Parse logging config
    if (node["logging"]) {
      parse_logging(node["logging"], config.logging);
    }

    // Parse upload config
    if (node["upload"]) {
      parse_upload(node["upload"], config.upload);
    }

    if (node["metadata"]) {
      const auto& metadata = node["metadata"];
      if (metadata["sidecar"]) {
        const auto& sidecar = metadata["sidecar"];
        if (sidecar.IsMap() && sidecar["enabled"]) {
          apply_sidecar_enabled(config.recording, sidecar["enabled"].as<bool>());
        }
        if (sidecar.IsMap() && sidecar["mode"]) {
          apply_sidecar_generation_mode(config.recording, sidecar["mode"].as<std::string>());
        } else if (sidecar.IsScalar()) {
          apply_sidecar_enabled(config.recording, sidecar.as<bool>());
        }
      }
      if (metadata["sidecar_enabled"]) {
        apply_sidecar_enabled(config.recording, metadata["sidecar_enabled"].as<bool>());
      }
      if (metadata["sidecar_generation_mode"]) {
        apply_sidecar_generation_mode(
          config.recording, metadata["sidecar_generation_mode"].as<std::string>()
        );
      }
      if (metadata["incident_bundle"]) {
        parse_incident_bundle(metadata["incident_bundle"], config.incident_bundle);
      }
      if (metadata["incident_debug_bundle"]) {
        parse_incident_bundle(metadata["incident_debug_bundle"], config.incident_bundle);
      }
    }

    if (node["incident_bundle"]) {
      parse_incident_bundle(node["incident_bundle"], config.incident_bundle);
    }
    if (node["incident_debug_bundle"]) {
      parse_incident_bundle(node["incident_debug_bundle"], config.incident_bundle);
    }

    // Parse HTTP server config
    if (node["http_server"]) {
      parse_http_server(node["http_server"], config.http_server);
    }

    // Parse RPC mode config (new unified config)
    if (node["rpc"]) {
      parse_rpc(node["rpc"], config.rpc);
    }

    if (node["security"]) {
      parse_security(node["security"], config.security);
    }

    return true;
  } catch (const YAML::Exception& e) {
    last_error_ = "Failed to parse YAML content: " + std::string(e.what());
    return false;
  }
}

bool ConfigParser::save_to_file(const std::string& path, const RecorderConfig& config) {
  try {
    YAML::Node node;

    // Dataset
    node["dataset"]["path"] = config.dataset.path;
    node["dataset"]["mode"] = config.dataset.mode;
    node["dataset"]["stats_file_path"] = config.dataset.stats_file_path;

    // Subscriptions
    node["subscriptions"] = YAML::Node(YAML::NodeType::Sequence);
    for (const auto& subscription : config.subscriptions) {
      YAML::Node subscription_node;
      if (!subscription.topic_regex.empty()) {
        subscription_node["topic_regex"] = subscription.topic_regex;
      } else {
        subscription_node["name"] = subscription.topic_name;
      }
      if (!subscription.message_type.empty()) {
        subscription_node["message_type"] = subscription.message_type;
      }
      subscription_node["batch_size"] = subscription.batch_size;
      subscription_node["flush_interval_ms"] = subscription.flush_interval_ms;
      subscription_node["qos_depth"] = subscription.qos_depth;
      subscription_node["required"] = subscription.required;
      if (subscription.qos.has_overrides()) {
        YAML::Node qos_node;
        if (subscription.qos.mode.has_value()) {
          qos_node["mode"] = *subscription.qos.mode;
        } else if (subscription.qos.auto_mode) {
          qos_node["mode"] = "auto";
        }
        if (subscription.qos.depth_auto) {
          qos_node["depth"] = "auto";
        }
        if (subscription.qos.depth.has_value()) {
          qos_node["depth"] = *subscription.qos.depth;
        }
        if (subscription.qos.reliability.has_value()) {
          qos_node["reliability"] = *subscription.qos.reliability;
        }
        if (subscription.qos.durability.has_value()) {
          qos_node["durability"] = *subscription.qos.durability;
        }
        if (subscription.qos.history.has_value()) {
          qos_node["history"] = *subscription.qos.history;
        }
        subscription_node["qos"] = qos_node;
      }
      node["subscriptions"].push_back(subscription_node);
    }

    // Recording
    node["recording"]["max_disk_usage_gb"] = config.recording.max_disk_usage_gb;
    node["recording"]["writer_batch"]["enabled"] = config.recording.writer_batch.enabled;
    node["recording"]["writer_batch"]["max_messages"] = config.recording.writer_batch.max_messages;
    node["recording"]["writer_batch"]["max_bytes"] = config.recording.writer_batch.max_bytes;
    node["recording"]["writer_batch"]["flush_interval_ms"] =
      config.recording.writer_batch.flush_interval_ms;
    node["recording"]["writer_batch"]["queue_capacity"] =
      config.recording.writer_batch.queue_capacity;
    node["recording"]["disk_usage"]["enabled"] = config.recording.disk_usage.enabled;
    node["recording"]["disk_usage"]["warn_usage_gb"] = config.recording.disk_usage.warn_usage_gb;
    node["recording"]["disk_usage"]["hard_limit_gb"] = config.recording.disk_usage.hard_limit_gb;
    node["recording"]["disk_usage"]["max_task_size_gb"] =
      config.recording.disk_usage.max_task_size_gb;
    node["recording"]["disk_usage"]["physical_safety_margin_gb"] =
      config.recording.disk_usage.physical_safety_margin_gb;
    node["recording"]["disk_usage"]["physical_check_interval_ms"] =
      config.recording.disk_usage.physical_check_interval_ms;
    node["recording"]["disk_usage"]["physical_check_interval_gb"] =
      config.recording.disk_usage.physical_check_interval_gb;
    node["recording"]["disk_usage"]["cleanup_enabled"] =
      config.recording.disk_usage.cleanup_enabled;
    node["recording"]["disk_usage"]["cleanup_target_gb"] =
      config.recording.disk_usage.cleanup_target_gb;
    node["recording"]["disk_usage"]["cleanup_min_age_sec"] =
      config.recording.disk_usage.cleanup_min_age_sec;
    node["recording"]["disk_usage"]["cleanup_upload_backlog"] =
      config.recording.disk_usage.cleanup_upload_backlog;
    node["recording"]["sidecar"]["enabled"] = config.recording.sidecar_json_enabled;
    node["recording"]["sidecar"]["mode"] = config.recording.sidecar_generation_mode;
    node["metadata"]["incident_bundle"]["enabled"] = config.incident_bundle.enabled;
    node["metadata"]["incident_bundle"]["directory"] = config.incident_bundle.directory;

    std::ofstream file(path);
    file << node;
    return true;
  } catch (const std::exception& e) {
    AXON_LOG_ERROR("Failed to save config" << ::axon::logging::kv("error", e.what()));
    return false;
  }
}

bool ConfigParser::parse_dataset(const YAML::Node& node, DatasetConfig& dataset) {
  if (node["path"]) {
    dataset.path = node["path"].as<std::string>();
  }
  if (node["mode"]) {
    dataset.mode = node["mode"].as<std::string>();
  }
  if (node["stats_file_path"]) {
    dataset.stats_file_path = node["stats_file_path"].as<std::string>();
  }
  return true;
}

bool ConfigParser::parse_subscriptions(
  const YAML::Node& node, std::vector<SubscriptionConfig>& subscriptions
) {
  if (!node.IsSequence()) {
    last_error_ = "Subscriptions must be a sequence";
    return false;
  }

  subscriptions.clear();
  for (const auto& subscription_node : node) {
    SubscriptionConfig subscription;
    if (subscription_node["name"]) {
      subscription.topic_name = subscription_node["name"].as<std::string>();
    }
    if (subscription_node["topic_regex"]) {
      subscription.topic_regex = subscription_node["topic_regex"].as<std::string>();
    }
    if (subscription_node["message_type"]) {
      subscription.message_type = subscription_node["message_type"].as<std::string>();
    }
    if (subscription_node["batch_size"]) {
      subscription.batch_size = subscription_node["batch_size"].as<size_t>();
    }
    if (subscription_node["flush_interval_ms"]) {
      subscription.flush_interval_ms = subscription_node["flush_interval_ms"].as<int>();
    }
    if (auto qos_depth = parse_optional_qos_depth(subscription_node["qos_depth"])) {
      subscription.qos_depth = *qos_depth;
    }
    if (subscription_node["required"]) {
      subscription.required = subscription_node["required"].as<bool>();
    }
    if (auto reliability = parse_optional_qos_reliability(subscription_node["qos_reliable"])) {
      subscription.qos.reliability = reliability;
    }
    if (auto reliability = parse_optional_qos_reliability(subscription_node["reliable"])) {
      subscription.qos.reliability = reliability;
    }
    if (subscription_node["qos"]) {
      parse_ros_qos_node(subscription_node["qos"], subscription.qos, subscription.qos_depth);
    }
    // Parse depth_compression section (can be boolean or object)
    if (subscription_node["depth_compression"]) {
      const auto& dc_node = subscription_node["depth_compression"];
      // Check if it's a boolean (simple form: depth_compression: true)
      if (dc_node.IsScalar()) {
        subscription.depth_compression.enabled = dc_node.as<bool>();
      } else if (dc_node.IsMap()) {
        // Object form: depth_compression: { enabled: true, level: fast }
        if (dc_node["enabled"]) {
          subscription.depth_compression.enabled = dc_node["enabled"].as<bool>();
        }
        if (dc_node["level"]) {
          subscription.depth_compression.level = dc_node["level"].as<std::string>();
        }
      }
    }
    subscriptions.push_back(subscription);
  }
  return true;
}

bool ConfigParser::parse_recording(const YAML::Node& node, RecordingConfig& recording) {
  bool hard_limit_set = false;
  bool warn_limit_set = false;

  if (node["max_disk_usage_gb"]) {
    recording.max_disk_usage_gb = node["max_disk_usage_gb"].as<double>();
    recording.disk_usage.hard_limit_gb = recording.max_disk_usage_gb;
    hard_limit_set = true;
  }
  if (node["warn_disk_usage_gb"]) {
    recording.disk_usage.warn_usage_gb = node["warn_disk_usage_gb"].as<double>();
    warn_limit_set = true;
  }
  if (node["hard_disk_usage_gb"]) {
    recording.disk_usage.hard_limit_gb = node["hard_disk_usage_gb"].as<double>();
    recording.max_disk_usage_gb = recording.disk_usage.hard_limit_gb;
    hard_limit_set = true;
  }
  if (node["max_task_size_gb"]) {
    recording.disk_usage.max_task_size_gb = node["max_task_size_gb"].as<double>();
  }

  auto parse_disk_usage_node = [&](const YAML::Node& disk_node) {
    if (!disk_node || !disk_node.IsMap()) {
      return;
    }
    if (disk_node["enabled"]) {
      recording.disk_usage.enabled = disk_node["enabled"].as<bool>();
    }
    if (disk_node["warn_usage_gb"]) {
      recording.disk_usage.warn_usage_gb = disk_node["warn_usage_gb"].as<double>();
      warn_limit_set = true;
    }
    if (disk_node["warn_gb"]) {
      recording.disk_usage.warn_usage_gb = disk_node["warn_gb"].as<double>();
      warn_limit_set = true;
    }
    if (disk_node["hard_limit_gb"]) {
      recording.disk_usage.hard_limit_gb = disk_node["hard_limit_gb"].as<double>();
      recording.max_disk_usage_gb = recording.disk_usage.hard_limit_gb;
      hard_limit_set = true;
    }
    if (disk_node["hard_gb"]) {
      recording.disk_usage.hard_limit_gb = disk_node["hard_gb"].as<double>();
      recording.max_disk_usage_gb = recording.disk_usage.hard_limit_gb;
      hard_limit_set = true;
    }
    if (disk_node["max_task_size_gb"]) {
      recording.disk_usage.max_task_size_gb = disk_node["max_task_size_gb"].as<double>();
    }
    if (disk_node["physical_safety_margin_gb"]) {
      recording.disk_usage.physical_safety_margin_gb =
        disk_node["physical_safety_margin_gb"].as<double>();
    }
    if (disk_node["physical_check_interval_ms"]) {
      recording.disk_usage.physical_check_interval_ms =
        disk_node["physical_check_interval_ms"].as<int>();
    }
    if (disk_node["physical_check_interval_gb"]) {
      recording.disk_usage.physical_check_interval_gb =
        disk_node["physical_check_interval_gb"].as<double>();
    }
    if (disk_node["cleanup_enabled"]) {
      recording.disk_usage.cleanup_enabled = disk_node["cleanup_enabled"].as<bool>();
    }
    if (disk_node["cleanup_target_gb"]) {
      recording.disk_usage.cleanup_target_gb = disk_node["cleanup_target_gb"].as<double>();
    }
    if (disk_node["cleanup_min_age_sec"]) {
      recording.disk_usage.cleanup_min_age_sec = disk_node["cleanup_min_age_sec"].as<int>();
    }
    if (disk_node["cleanup_upload_backlog"]) {
      recording.disk_usage.cleanup_upload_backlog = disk_node["cleanup_upload_backlog"].as<bool>();
    }
  };

  if (node["disk_usage"]) {
    parse_disk_usage_node(node["disk_usage"]);
  }
  if (node["disk_limits"]) {
    parse_disk_usage_node(node["disk_limits"]);
  }

  if (hard_limit_set && !warn_limit_set && recording.disk_usage.hard_limit_gb > 0.0 &&
      recording.disk_usage.warn_usage_gb > recording.disk_usage.hard_limit_gb) {
    recording.disk_usage.warn_usage_gb = recording.disk_usage.hard_limit_gb * 0.8;
  }
  if (node["compression"]) {
    recording.compression = node["compression"].as<std::string>();
  }
  if (node["compression_level"]) {
    recording.compression_level = node["compression_level"].as<int>();
  }
  if (node["profile"]) {
    recording.profile = node["profile"].as<std::string>();
  }
  if (node["writer_batch"]) {
    const auto& batch_node = node["writer_batch"];
    if (batch_node.IsMap()) {
      if (batch_node["enabled"]) {
        recording.writer_batch.enabled = batch_node["enabled"].as<bool>();
      }
      if (batch_node["max_messages"]) {
        recording.writer_batch.max_messages = batch_node["max_messages"].as<size_t>();
      }
      if (batch_node["max_bytes"]) {
        recording.writer_batch.max_bytes = batch_node["max_bytes"].as<size_t>();
      }
      if (batch_node["max_bytes_mb"]) {
        recording.writer_batch.max_bytes =
          batch_node["max_bytes_mb"].as<size_t>() * 1024ULL * 1024ULL;
      }
      if (batch_node["flush_interval_ms"]) {
        recording.writer_batch.flush_interval_ms = batch_node["flush_interval_ms"].as<int>();
      }
      if (batch_node["queue_capacity"]) {
        recording.writer_batch.queue_capacity = batch_node["queue_capacity"].as<size_t>();
      }
    } else if (batch_node.IsScalar()) {
      recording.writer_batch.enabled = batch_node.as<bool>();
    }
  }

  if (node["topic_policy"]) {
    parse_topic_policy(node["topic_policy"], recording.topic_policy);
  }

  // Parse schema search paths for message definition resolution
  if (node["schema_search_paths"]) {
    const auto& paths_node = node["schema_search_paths"];
    if (paths_node.IsSequence()) {
      for (const auto& path_node : paths_node) {
        recording.schema_search_paths.push_back(path_node.as<std::string>());
      }
    }
  }

  if (node["subtract_pause_duration_from_timestamps"]) {
    recording.subtract_pause_duration_from_timestamps =
      node["subtract_pause_duration_from_timestamps"].as<bool>();
  }
  if (node["enforce_monotonic_timestamps_per_topic"]) {
    recording.enforce_monotonic_timestamps_per_topic =
      node["enforce_monotonic_timestamps_per_topic"].as<bool>();
  }
  if (node["sidecar_enabled"]) {
    apply_sidecar_enabled(recording, node["sidecar_enabled"].as<bool>());
  }
  if (node["sidecar_json_enabled"]) {
    apply_sidecar_enabled(recording, node["sidecar_json_enabled"].as<bool>());
  }
  if (node["sidecar_generation_mode"]) {
    apply_sidecar_generation_mode(recording, node["sidecar_generation_mode"].as<std::string>());
  }
  if (node["sidecar"]) {
    const auto& sidecar = node["sidecar"];
    if (sidecar.IsMap() && sidecar["enabled"]) {
      apply_sidecar_enabled(recording, sidecar["enabled"].as<bool>());
    }
    if (sidecar.IsMap() && sidecar["mode"]) {
      apply_sidecar_generation_mode(recording, sidecar["mode"].as<std::string>());
    } else if (sidecar.IsScalar()) {
      apply_sidecar_enabled(recording, sidecar.as<bool>());
    }
  }

  return true;
}

bool ConfigParser::parse_logging(const YAML::Node& node, LoggingConfig& logging) {
  // Parse console section
  if (node["console"]) {
    const auto& console = node["console"];
    if (console["enabled"]) {
      logging.console_enabled = console["enabled"].as<bool>();
    }
    if (console["colors"]) {
      logging.console_colors = console["colors"].as<bool>();
    }
    if (console["level"]) {
      logging.console_level = console["level"].as<std::string>();
    }
  }

  // Parse file section
  if (node["file"]) {
    const auto& file = node["file"];
    if (file["enabled"]) {
      logging.file_enabled = file["enabled"].as<bool>();
    }
    if (file["level"]) {
      logging.file_level = file["level"].as<std::string>();
    }
    if (file["directory"]) {
      logging.file_directory = file["directory"].as<std::string>();
    }
    if (file["pattern"]) {
      logging.file_pattern = file["pattern"].as<std::string>();
    }
    if (file["format"]) {
      logging.file_format = file["format"].as<std::string>();
    }
    if (file["rotation_size_mb"]) {
      logging.rotation_size_mb = file["rotation_size_mb"].as<size_t>();
    }
    if (file["max_files"]) {
      logging.max_files = file["max_files"].as<size_t>();
    }
    if (file["rotate_at_midnight"]) {
      logging.rotate_at_midnight = file["rotate_at_midnight"].as<bool>();
    }
  }

  return true;
}

bool ConfigParser::parse_upload(const YAML::Node& node, UploadConfig& upload) {
  if (node["enabled"]) {
    upload.enabled = node["enabled"].as<bool>();
  }

  // Parse S3 section
  if (node["s3"]) {
    const auto& s3 = node["s3"];
    if (s3["endpoint_url"]) {
      upload.s3.endpoint_url = s3["endpoint_url"].as<std::string>();
    }
    if (s3["bucket"]) {
      upload.s3.bucket = s3["bucket"].as<std::string>();
    }
    if (s3["region"]) {
      upload.s3.region = s3["region"].as<std::string>();
    }
    if (s3["use_ssl"]) {
      upload.s3.use_ssl = s3["use_ssl"].as<bool>();
    }
    if (s3["verify_ssl"]) {
      upload.s3.verify_ssl = s3["verify_ssl"].as<bool>();
    }
  }

  // Parse retry section
  if (node["retry"]) {
    const auto& retry = node["retry"];
    if (retry["max_retries"]) {
      upload.retry.max_retries = retry["max_retries"].as<int>();
    }
    if (retry["initial_delay_ms"]) {
      upload.retry.initial_delay_ms = retry["initial_delay_ms"].as<int>();
    }
    if (retry["max_delay_ms"]) {
      upload.retry.max_delay_ms = retry["max_delay_ms"].as<int>();
    }
    if (retry["exponential_base"]) {
      upload.retry.exponential_base = retry["exponential_base"].as<double>();
    }
    if (retry["jitter"]) {
      upload.retry.jitter = retry["jitter"].as<bool>();
    }
  }

  if (node["policy"]) {
    parse_upload_policy(node["policy"], upload.policy);
  }

  // Parse other upload settings
  if (node["num_workers"]) {
    upload.num_workers = node["num_workers"].as<int>();
  }
  if (node["state_db_path"]) {
    upload.state_db_path = node["state_db_path"].as<std::string>();
  }
  if (node["delete_after_upload"]) {
    upload.delete_after_upload = node["delete_after_upload"].as<bool>();
  }
  if (node["failed_uploads_dir"]) {
    upload.failed_uploads_dir = node["failed_uploads_dir"].as<std::string>();
  }
  if (node["warn_pending_gb"]) {
    upload.warn_pending_gb = node["warn_pending_gb"].as<double>();
  }
  if (node["alert_pending_gb"]) {
    upload.alert_pending_gb = node["alert_pending_gb"].as<double>();
  }

  return true;
}

bool ConfigParser::parse_incident_bundle(
  const YAML::Node& node, IncidentBundleConfig& incident_bundle
) {
  if (node["enabled"]) {
    incident_bundle.enabled = node["enabled"].as<bool>();
  }
  if (node["directory"]) {
    incident_bundle.directory = node["directory"].as<std::string>();
  }
  if (node["path"]) {
    incident_bundle.directory = node["path"].as<std::string>();
  }

  return true;
}

bool ConfigParser::parse_http_server(const YAML::Node& node, HttpServerConfig& http_server) {
  if (node["host"]) {
    http_server.host = node["host"].as<std::string>();
  }
  if (node["port"]) {
    http_server.port = node["port"].as<uint16_t>();
  }
  if (node["auth_token"]) {
    http_server.auth_token = node["auth_token"].as<std::string>();
  }
  if (node["auth_token_file"]) {
    http_server.auth_token_file = node["auth_token_file"].as<std::string>();
  }

  return true;
}

bool ConfigParser::parse_rpc(const YAML::Node& node, RpcModeConfig& rpc) {
  // Parse mode (default: http_server)
  if (node["mode"]) {
    std::string mode_str = node["mode"].as<std::string>();
    if (mode_str == "http_server") {
      rpc.mode = RpcMode::HTTP_SERVER;
    } else if (mode_str == "ws_client") {
      rpc.mode = RpcMode::WS_CLIENT;
    } else {
      last_error_ = "Invalid rpc.mode: " + mode_str + ". Must be 'http_server' or 'ws_client'";
      return false;
    }
  }

  // Parse ws_client section (only used when mode == ws_client)
  if (node["ws_client"]) {
    const auto& ws = node["ws_client"];
    if (ws["url"]) {
      rpc.ws_client.url = ws["url"].as<std::string>();
    }
    if (ws["auth_token"]) {
      rpc.ws_client.auth_token = ws["auth_token"].as<std::string>();
    }
    if (ws["auth_token_file"]) {
      rpc.ws_client.auth_token_file = ws["auth_token_file"].as<std::string>();
    }
    if (ws["reconnect_initial_delay_ms"]) {
      rpc.ws_client.reconnect_initial_delay_ms = ws["reconnect_initial_delay_ms"].as<int>();
    }
    if (ws["reconnect_backoff_multiplier"]) {
      rpc.ws_client.reconnect_backoff_multiplier = ws["reconnect_backoff_multiplier"].as<double>();
    }
    if (ws["reconnect_max_delay_ms"]) {
      rpc.ws_client.reconnect_max_delay_ms = ws["reconnect_max_delay_ms"].as<int>();
    }
    if (ws["reconnect_jitter_factor"]) {
      rpc.ws_client.reconnect_jitter_factor = ws["reconnect_jitter_factor"].as<double>();
    }
    if (ws["ping_interval_ms"]) {
      rpc.ws_client.ping_interval_ms = ws["ping_interval_ms"].as<int>();
    }
    if (ws["ping_timeout_ms"]) {
      rpc.ws_client.ping_timeout_ms = ws["ping_timeout_ms"].as<int>();
    }
    if (ws["time_gap_check_enabled"]) {
      rpc.ws_client.time_gap_check_enabled = ws["time_gap_check_enabled"].as<bool>();
    }
    if (ws["time_gap_warning_threshold_ms"]) {
      rpc.ws_client.time_gap_warning_threshold_ms =
        ws["time_gap_warning_threshold_ms"].as<int64_t>();
    }
    if (ws["time_gap_critical_threshold_ms"]) {
      rpc.ws_client.time_gap_critical_threshold_ms =
        ws["time_gap_critical_threshold_ms"].as<int64_t>();
    }
    if (ws["time_gap_max_round_trip_ms"]) {
      rpc.ws_client.time_gap_max_round_trip_ms = ws["time_gap_max_round_trip_ms"].as<int64_t>();
    }
    if (ws["time_gap_stale_after_ms"]) {
      rpc.ws_client.time_gap_stale_after_ms = ws["time_gap_stale_after_ms"].as<int64_t>();
    }
  }

  return true;
}

bool ConfigParser::parse_security(const YAML::Node& node, SecurityConfig& security) {
  if (node["strict_local_http"]) {
    security.strict_local_http = node["strict_local_http"].as<bool>();
  }

  if (node["callback_allowlist"]) {
    const auto allowlist = node["callback_allowlist"];
    if (allowlist["allowed_schemes"]) {
      security.callback_allowlist.allowed_schemes =
        parse_string_sequence(allowlist["allowed_schemes"]);
    }
    if (allowlist["allowed_hosts"]) {
      security.callback_allowlist.allowed_hosts = parse_string_sequence(allowlist["allowed_hosts"]);
    }
    if (allowlist["allowed_path_prefixes"]) {
      security.callback_allowlist.allowed_path_prefixes =
        parse_string_sequence(allowlist["allowed_path_prefixes"]);
    }
  }

  return true;
}

bool validate_non_empty_string_list(
  const std::vector<std::string>& values, const std::string& field, std::string& error_msg
) {
  for (const auto& value : values) {
    if (trim_ascii(value).empty()) {
      error_msg = field + " contains an empty entry";
      return false;
    }
  }
  return true;
}

bool validate_regex_list(
  const std::vector<std::string>& patterns, const std::string& field, std::string& error_msg
) {
  if (!validate_non_empty_string_list(patterns, field, error_msg)) {
    return false;
  }
  for (const auto& pattern : patterns) {
    try {
      std::regex compiled(pattern);
      (void)compiled;
    } catch (const std::regex_error& e) {
      error_msg = field + " contains invalid regex '" + pattern + "': " + e.what();
      return false;
    }
  }
  return true;
}

bool exact_rule_matches(const std::vector<std::string>& rules, const std::string& topic) {
  return std::find(rules.begin(), rules.end(), topic) != rules.end();
}

bool regex_rule_matches(
  const std::vector<std::string>& rules, const std::string& topic, std::string* matched_rule
) {
  for (const auto& rule : rules) {
    if (std::regex_match(topic, std::regex(rule))) {
      if (matched_rule != nullptr) {
        *matched_rule = rule;
      }
      return true;
    }
  }
  return false;
}

bool topic_allowed_by_policy(
  const TopicPolicyConfig& policy, const std::string& topic, std::string* reason
) {
  if (policy.empty()) {
    if (reason != nullptr) {
      *reason = "allowed by empty topic policy";
    }
    return true;
  }

  if (exact_rule_matches(policy.deny_exact, topic)) {
    if (reason != nullptr) {
      *reason = "matched deny_exact rule";
    }
    return false;
  }

  std::string matched_regex;
  if (regex_rule_matches(policy.deny_regex, topic, &matched_regex)) {
    if (reason != nullptr) {
      *reason = "matched deny_regex rule '" + matched_regex + "'";
    }
    return false;
  }

  if (!policy.has_allow_rules()) {
    if (reason != nullptr) {
      *reason = "allowed because no allow rules are configured";
    }
    return true;
  }

  if (exact_rule_matches(policy.allow_exact, topic)) {
    if (reason != nullptr) {
      *reason = "matched allow_exact rule";
    }
    return true;
  }

  if (regex_rule_matches(policy.allow_regex, topic, &matched_regex)) {
    if (reason != nullptr) {
      *reason = "matched allow_regex rule '" + matched_regex + "'";
    }
    return true;
  }

  if (reason != nullptr) {
    *reason = "did not match any allow rule";
  }
  return false;
}

bool ConfigParser::validate(const RecorderConfig& config, std::string& error_msg) {
  // Validate upload config first if enabled (to get specific error messages)
  if (config.upload.enabled) {
    if (!validate_upload_config(config.upload, error_msg)) {
      return false;
    }
  }

  // Then validate basic config
  if (config.dataset.path.empty()) {
    error_msg = "Dataset path is empty";
    return false;
  }

  if (config.subscriptions.empty()) {
    error_msg = "No subscriptions configured";
    return false;
  }

  for (const auto& subscription : config.subscriptions) {
    const bool has_topic_name = !subscription.topic_name.empty();
    const bool has_topic_regex = !subscription.topic_regex.empty();
    if (has_topic_name && has_topic_regex) {
      error_msg = "Subscription cannot set both name and topic_regex";
      return false;
    }
    if (!has_topic_name && !has_topic_regex) {
      error_msg = "Subscription topic_name is empty";
      return false;
    }
    if (has_topic_regex) {
      try {
        std::regex compiled(subscription.topic_regex);
        (void)compiled;
      } catch (const std::regex_error& e) {
        error_msg = "Subscription topic_regex contains invalid regex '" + subscription.topic_regex +
                    "': " + e.what();
        return false;
      }
    }
    if (has_topic_name && subscription.message_type.empty()) {
      error_msg = "Subscription message_type is empty";
      return false;
    }
    if (subscription.batch_size == 0) {
      error_msg = "Subscription batch_size must be > 0";
      return false;
    }
    if (subscription.qos_depth == 0) {
      error_msg = "Subscription qos_depth must be > 0";
      return false;
    }
    if (!validate_ros_qos_config(subscription.qos, error_msg)) {
      return false;
    }
  }

  const auto& topic_policy = config.recording.topic_policy;
  if (!validate_non_empty_string_list(
        topic_policy.allow_exact, "recording.topic_policy.allow_exact", error_msg
      ) ||
      !validate_non_empty_string_list(
        topic_policy.deny_exact, "recording.topic_policy.deny_exact", error_msg
      ) ||
      !validate_regex_list(
        topic_policy.allow_regex, "recording.topic_policy.allow_regex", error_msg
      ) ||
      !validate_regex_list(
        topic_policy.deny_regex, "recording.topic_policy.deny_regex", error_msg
      )) {
    return false;
  }
  for (const auto& subscription : config.subscriptions) {
    if (!subscription.required || !subscription.topic_regex.empty()) {
      continue;
    }
    std::string reason;
    if (!topic_allowed_by_policy(topic_policy, subscription.topic_name, &reason)) {
      error_msg = "Required topic '" + subscription.topic_name +
                  "' is not allowed by recording.topic_policy: " + reason;
      return false;
    }
  }

  const auto& writer_batch = config.recording.writer_batch;
  if (writer_batch.enabled) {
    if (writer_batch.max_messages == 0) {
      error_msg = "recording.writer_batch.max_messages must be > 0";
      return false;
    }
    if (writer_batch.flush_interval_ms < 0) {
      error_msg = "recording.writer_batch.flush_interval_ms must be >= 0";
      return false;
    }
    if (writer_batch.queue_capacity == 0) {
      error_msg = "recording.writer_batch.queue_capacity must be > 0";
      return false;
    }
  }

  if (config.dataset.mode != "create" && config.dataset.mode != "append") {
    error_msg = "Dataset mode must be 'create' or 'append'";
    return false;
  }

  const auto& disk = config.recording.disk_usage;
  if (disk.enabled) {
    if (disk.warn_usage_gb < 0.0 || disk.hard_limit_gb < 0.0 || disk.max_task_size_gb < 0.0 ||
        disk.physical_safety_margin_gb < 0.0 || disk.physical_check_interval_gb < 0.0 ||
        disk.cleanup_target_gb < 0.0) {
      error_msg = "Disk usage thresholds must be >= 0";
      return false;
    }

    if (disk.physical_check_interval_ms < 0) {
      error_msg = "Disk usage physical_check_interval_ms must be >= 0";
      return false;
    }

    if (disk.hard_limit_gb > 0.0 && disk.warn_usage_gb > disk.hard_limit_gb) {
      error_msg = "Disk usage warn_usage_gb must be <= hard_limit_gb";
      return false;
    }

    if (disk.cleanup_min_age_sec < 0) {
      error_msg = "Disk cleanup_min_age_sec must be >= 0";
      return false;
    }

    if (disk.cleanup_enabled && disk.hard_limit_gb > 0.0 &&
        disk.cleanup_target_gb >= disk.hard_limit_gb) {
      error_msg = "Disk cleanup_target_gb must be < hard_limit_gb when cleanup is enabled";
      return false;
    }
  }

  const auto& time_gap = config.rpc.ws_client;
  if (time_gap.ping_interval_ms < 0 || time_gap.ping_timeout_ms < 0) {
    error_msg = "WebSocket ping interval and timeout must be >= 0";
    return false;
  }

  if (time_gap.time_gap_warning_threshold_ms < 0 || time_gap.time_gap_critical_threshold_ms < 0 ||
      time_gap.time_gap_max_round_trip_ms < 0 || time_gap.time_gap_stale_after_ms < 0) {
    error_msg = "Keystone time-gap thresholds must be >= 0";
    return false;
  }
  if (time_gap.time_gap_critical_threshold_ms > 0 &&
      time_gap.time_gap_warning_threshold_ms > time_gap.time_gap_critical_threshold_ms) {
    error_msg = "Keystone time-gap warning threshold must be <= critical threshold";
    return false;
  }

  return true;
}

nlohmann::json ConfigParser::build_topic_policy_report(const RecorderConfig& config) {
  const auto& policy = config.recording.topic_policy;
  nlohmann::json report;
  report["enabled"] = !policy.empty();
  report["allow_mode"] = policy.has_allow_rules() ? "allow_list" : "all_except_deny";
  report["allow_exact"] = policy.allow_exact;
  report["allow_regex"] = policy.allow_regex;
  report["deny_exact"] = policy.deny_exact;
  report["deny_regex"] = policy.deny_regex;
  report["included_topics"] = nlohmann::json::array();
  report["excluded_topics"] = nlohmann::json::array();
  report["required_violations"] = nlohmann::json::array();
  report["regex_subscriptions"] = nlohmann::json::array();

  for (const auto& subscription : config.subscriptions) {
    if (!subscription.topic_regex.empty()) {
      report["regex_subscriptions"].push_back(
        {{"topic_regex", subscription.topic_regex},
         {"message_type",
          subscription.message_type.empty() ? nlohmann::json(nullptr)
                                            : nlohmann::json(subscription.message_type)},
         {"required", subscription.required},
         {"reason", "requires middleware discovery"}}
      );
      continue;
    }
    std::string reason;
    const bool allowed = topic_allowed_by_policy(policy, subscription.topic_name, &reason);
    nlohmann::json item = {
      {"topic", subscription.topic_name},
      {"message_type", subscription.message_type},
      {"required", subscription.required},
      {"reason", reason}
    };

    if (allowed) {
      report["included_topics"].push_back(std::move(item));
    } else {
      if (subscription.required) {
        report["required_violations"].push_back(item);
      }
      report["excluded_topics"].push_back(std::move(item));
    }
  }

  report["included_count"] = report["included_topics"].size();
  report["excluded_count"] = report["excluded_topics"].size();
  return report;
}

bool ConfigParser::validate_upload_config(const UploadConfig& upload, std::string& error_msg) {
  if (!upload.enabled) {
    return true;  // Nothing to validate if disabled
  }

  // Validate S3 bucket (required)
  if (upload.s3.bucket.empty()) {
    error_msg = "Upload enabled but s3.bucket is not configured";
    return false;
  }

  // Validate endpoint_url format if provided
  if (!upload.s3.endpoint_url.empty()) {
    // Basic URL validation - should start with http:// or https://
    if (upload.s3.endpoint_url.find("http://") != 0 &&
        upload.s3.endpoint_url.find("https://") != 0) {
      error_msg = "Invalid s3.endpoint_url - must start with http:// or https://";
      return false;
    }
  }

  // Validate num_workers
  if (upload.num_workers < 1 || upload.num_workers > 16) {
    error_msg = "Invalid num_workers - must be between 1 and 16";
    return false;
  }

  // Validate retry configuration
  if (upload.retry.max_retries < 0 || upload.retry.max_retries > 100) {
    error_msg = "Invalid retry.max_retries - must be between 0 and 100";
    return false;
  }

  if (upload.retry.initial_delay_ms < 0) {
    error_msg = "Invalid retry.initial_delay_ms - must be >= 0";
    return false;
  }

  if (upload.retry.max_delay_ms < upload.retry.initial_delay_ms) {
    error_msg = "Invalid retry.max_delay_ms - must be >= initial_delay_ms";
    return false;
  }

  // Validate backpressure thresholds
  if (upload.warn_pending_gb < 0 || upload.alert_pending_gb < 0) {
    error_msg = "Invalid backpressure thresholds - must be >= 0";
    return false;
  }

  if (upload.alert_pending_gb < upload.warn_pending_gb) {
    error_msg = "Invalid backpressure thresholds - alert_pending_gb must be >= warn_pending_gb";
    return false;
  }

  // Validate state_db_path is not empty
  if (upload.state_db_path.empty()) {
    error_msg = "Upload enabled but state_db_path is empty";
    return false;
  }

  if (upload.policy.enabled) {
    if (upload.policy.staging_dir.empty()) {
      error_msg = "Upload policy enabled but staging_dir is empty";
      return false;
    }
    if (upload.policy.staging_cleanup_age_hours < 0) {
      error_msg = "Upload policy staging_cleanup_age_hours must be >= 0";
      return false;
    }
    if (upload.policy.staging_cleanup_interval_ms < 0) {
      error_msg = "Upload policy staging_cleanup_interval_ms must be >= 0";
      return false;
    }
    if (upload.policy.rules.empty()) {
      error_msg = "Upload policy enabled but no rules are configured";
      return false;
    }

    std::set<std::string> rule_names;
    for (const auto& rule : upload.policy.rules) {
      if (rule.name.empty()) {
        error_msg = "Upload policy rule name must not be empty";
        return false;
      }
      if (!rule_names.insert(rule.name).second) {
        error_msg = "Duplicate upload policy rule name: " + rule.name;
        return false;
      }
      if (rule.trigger.min_file_size_mb < 0.0) {
        error_msg = "Upload policy min_file_size_mb must be >= 0";
        return false;
      }
      if (rule.trigger.interval_sec < 0) {
        error_msg = "Upload policy interval_sec must be >= 0";
        return false;
      }
      if (!rule.trigger.on_task_complete && rule.trigger.min_file_size_mb <= 0.0 &&
          rule.trigger.interval_sec <= 0) {
        error_msg = "Upload policy rule must configure at least one trigger";
        return false;
      }
      if (rule.bandwidth_limit_mbps < 0.0) {
        error_msg = "Upload policy bandwidth_limit_mbps must be >= 0";
        return false;
      }
    }
  }

  return true;
}

void convert_logging_config(
  const LoggingConfig& yaml_config, ::axon::logging::LoggingConfig& log_config
) {
  // Console settings
  log_config.console_enabled = yaml_config.console_enabled;
  log_config.console_colors = yaml_config.console_colors;

  // Parse console level
  if (auto level = ::axon::logging::parse_severity_level(yaml_config.console_level)) {
    log_config.console_level = *level;
  }

  // File settings
  log_config.file_enabled = yaml_config.file_enabled;

  // Parse file level
  if (auto level = ::axon::logging::parse_severity_level(yaml_config.file_level)) {
    log_config.file_level = *level;
  }

  // File sink config
  log_config.file_config.directory = yaml_config.file_directory;
  log_config.file_config.file_pattern = yaml_config.file_pattern;
  log_config.file_config.format_json = (yaml_config.file_format == "json");
  log_config.file_config.rotation_size_mb = yaml_config.rotation_size_mb;
  log_config.file_config.max_files = yaml_config.max_files;
  log_config.file_config.rotate_at_midnight = yaml_config.rotate_at_midnight;
}

}  // namespace recorder
}  // namespace axon
