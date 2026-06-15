// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#ifndef AXON_TRANSFER_UPLOAD_POLICY_HPP
#define AXON_TRANSFER_UPLOAD_POLICY_HPP

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "transfer_config.hpp"

namespace axon {
namespace transfer {

struct McapTopicInfo {
  std::string topic;
  std::string message_type;
  std::string message_encoding;

  bool operator==(const McapTopicInfo& other) const {
    return topic == other.topic && message_type == other.message_type &&
           message_encoding == other.message_encoding;
  }
};

struct PolicyEvaluationResult {
  bool policy_enabled{false};
  bool dry_run{false};
  bool selected{false};
  std::string rule_name;
  int priority{0};
  double bandwidth_limit_mbps{0.0};
  PolicyTriggerConfig trigger;
  std::vector<McapTopicInfo> actual_topics;
  std::string skipped_reason;
  std::string error_message;
  bool trigger_deferred{false};
};

struct FilteredMcapWriteResult {
  bool success{false};
  std::string source_path;
  std::string output_path;
  std::vector<McapTopicInfo> actual_topics;
  uint64_t messages_written{0};
  std::string skipped_reason;
  std::string error_message;
};

struct FilteredSidecarWriteResult {
  bool success{false};
  std::string output_path;
  std::string error_message;
};

std::vector<McapTopicInfo> read_mcap_topic_info(
  const std::string& mcap_path, std::string* error_message = nullptr
);

PolicyEvaluationResult evaluate_upload_policy(
  const UploadPolicyConfig& policy, const std::vector<McapTopicInfo>& topics
);

PolicyEvaluationResult evaluate_upload_policy(
  const UploadPolicyConfig& policy, const std::vector<McapTopicInfo>& topics,
  const std::function<bool(const PolicyRuleConfig&)>& rule_trigger_ready
);

std::string compute_upload_policy_filter_hash(const UploadPolicyConfig& policy);

std::string actual_topics_to_json(const std::vector<McapTopicInfo>& topics);

FilteredMcapWriteResult write_filtered_mcap_copy(
  const std::string& source_path, const std::string& output_path,
  const std::vector<McapTopicInfo>& selected_topics
);

FilteredMcapWriteResult inspect_reusable_filtered_mcap_copy(
  const std::string& output_path, const std::vector<McapTopicInfo>& expected_topics
);

FilteredSidecarWriteResult write_filtered_sidecar_copy(
  const std::string& source_sidecar_path, const std::string& output_sidecar_path,
  const std::string& source_mcap_path, const std::string& artifact_mcap_path,
  const std::string& upload_mcap_filename, const std::vector<McapTopicInfo>& actual_topics,
  const std::string& filter_hash, const std::string& rule_name, int priority,
  double bandwidth_limit_mbps, uint64_t messages_written
);

}  // namespace transfer
}  // namespace axon

#endif  // AXON_TRANSFER_UPLOAD_POLICY_HPP
