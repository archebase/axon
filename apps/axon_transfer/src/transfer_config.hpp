// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#ifndef AXON_TRANSFER_CONFIG_HPP
#define AXON_TRANSFER_CONFIG_HPP

#include <chrono>
#include <string>
#include <vector>

namespace axon {
namespace transfer {

struct WsConfig {
  std::string url{"ws://localhost:8090/transfer"};
  std::chrono::milliseconds ping_interval_ms{30000};
  std::chrono::milliseconds ping_timeout_ms{10000};

  struct ReconnectConfig {
    std::chrono::milliseconds initial_delay_ms{1000};
    double backoff_multiplier{2.0};
    std::chrono::milliseconds max_delay_ms{60000};
    double jitter_factor{0.2};
  } reconnect;
};

struct ScannerConfig {
  std::string data_dir{"/tmp/axon/recording"};
  bool require_json_sidecar{true};
  std::string completion_marker_suffix{".done"};
  std::chrono::milliseconds min_ready_age_ms{0};
};

struct S3Config {
  std::string endpoint_url;
  std::string bucket;
  std::string region{"cn-northwest-1"};
  std::string access_key;
  std::string secret_key;
  uint64_t part_size{67108864};
  int connect_timeout_ms{10000};
  int request_timeout_ms{300000};
};

struct RetryConfig {
  int max_retries{5};
  std::chrono::milliseconds initial_delay_ms{1000};
  std::chrono::milliseconds max_delay_ms{300000};
  double backoff_base{2.0};
};

struct PolicyFilterSet {
  std::vector<std::string> include_exact;
  std::vector<std::string> include_regex;
  std::vector<std::string> exclude_exact;
  std::vector<std::string> exclude_regex;
};

struct PolicyTriggerConfig {
  bool on_task_complete{true};
  double min_file_size_mb{0.0};
  int interval_sec{0};
};

struct PolicyRuleConfig {
  std::string name;
  int priority{0};
  PolicyFilterSet topics;
  PolicyFilterSet message_types;
  PolicyTriggerConfig trigger;
  double bandwidth_limit_mbps{0.0};
};

struct UploadPolicyConfig {
  bool enabled{false};
  bool dry_run{false};
  std::string staging_dir{"/var/lib/axon/transfer/staging"};
  int staging_cleanup_age_hours{168};
  int staging_cleanup_interval_ms{3600000};
  std::vector<PolicyRuleConfig> rules;
};

struct UploaderConfig {
  struct CleanupRetryConfig {
    int max_retries{5};
    std::chrono::milliseconds initial_delay_ms{30000};
    double backoff_multiplier{2.0};
    std::chrono::milliseconds max_delay_ms{600000};
  };

  std::string state_db_path{"/tmp/axon/transfer/transfer_state.db"};
  bool delete_after_upload{true};
  std::string failed_uploads_dir{"/tmp/axon/transfer/failed_uploads/"};
  int num_workers{2};
  double bandwidth_limit_mbps{0.0};
  CleanupRetryConfig cleanup_retry;
  S3Config s3;
  RetryConfig retry;
  UploadPolicyConfig policy;
};

struct TransferConfig {
  std::string device_id;
  std::string factory_id;

  WsConfig ws;
  ScannerConfig scanner;
  UploaderConfig uploader;
};

TransferConfig load_config(const std::string& yaml_path);

}  // namespace transfer
}  // namespace axon

#endif  // AXON_TRANSFER_CONFIG_HPP
