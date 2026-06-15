// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#include "upload_coordinator.hpp"

#include <boost/asio/post.hpp>
#include <nlohmann/json.hpp>

#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>
#include <unordered_set>
#include <utility>
#include <vector>

#include "edge_uploader.hpp"
#include "upload_observability.hpp"
#include "upload_policy.hpp"
#include "upload_state_manager.hpp"

namespace axon {
namespace transfer {

namespace {

std::string current_timestamp() {
  auto now = std::chrono::system_clock::now();
  auto time_t_now = std::chrono::system_clock::to_time_t(now);
  auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;

  char buf[32];
  std::tm tm{};
#ifdef _WIN32
  gmtime_s(&tm, &time_t_now);
#else
  gmtime_r(&time_t_now, &tm);
#endif
  std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S", &tm);
  char ms_buf[8];
  snprintf(ms_buf, sizeof(ms_buf), ".%03ldZ", ms.count());
  return std::string(buf) + ms_buf;
}

std::optional<std::chrono::system_clock::time_point> parse_timestamp(const std::string& value) {
  if (value.empty()) {
    return std::nullopt;
  }

  std::tm tm{};
  std::istringstream iss(value);
  iss >> std::get_time(&tm, "%Y-%m-%dT%H:%M:%SZ");
  if (iss.fail()) {
    return std::nullopt;
  }

#ifdef _WIN32
  std::time_t tt = _mkgmtime(&tm);
#else
  std::time_t tt = timegm(&tm);
#endif
  if (tt < 0) {
    return std::nullopt;
  }
  return std::chrono::system_clock::from_time_t(tt);
}

std::string filename_for_path(const std::string& path) {
  return std::filesystem::path(path).filename().string();
}

std::string sanitize_filename_component(std::string value) {
  if (value.empty()) {
    return "policy";
  }

  for (auto& ch : value) {
    const bool keep = (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
                      (ch >= '0' && ch <= '9') || ch == '-' || ch == '_';
    if (!keep) {
      ch = '_';
    }
  }
  return value;
}

std::string short_digest(const std::string& digest) {
  const std::string prefix = "sha256:";
  if (digest.rfind(prefix, 0) == 0 && digest.size() >= prefix.size() + 12) {
    return digest.substr(prefix.size(), 12);
  }
  if (digest.size() >= 12) {
    return digest.substr(0, 12);
  }
  return digest.empty() ? "nohash" : sanitize_filename_component(digest);
}

std::filesystem::path filtered_artifact_path_for(
  const UploadPolicyConfig& policy, const FileGroup& group,
  const PolicyEvaluationResult& evaluation, const std::string& filter_hash
) {
  const auto stem = std::filesystem::path(group.mcap_path.string()).stem().string();
  const auto rule = sanitize_filename_component(evaluation.rule_name);
  const auto filename = stem + "." + rule + "." + short_digest(filter_hash) + "." +
                        short_digest(group.checksum_sha256) + ".filtered.mcap";
  return std::filesystem::path(policy.staging_dir) / filename;
}

std::filesystem::path filtered_sidecar_path_for(const std::string& artifact_path) {
  std::filesystem::path sidecar_path(artifact_path);
  sidecar_path.replace_extension(".json");
  return sidecar_path;
}

std::string normalized_path_key(const std::filesystem::path& path) {
  std::error_code ec;
  auto absolute_path = std::filesystem::absolute(path, ec);
  if (ec) {
    absolute_path = path;
  }
  return absolute_path.lexically_normal().string();
}

bool is_filtered_staging_candidate(const std::filesystem::path& path) {
  const auto extension = path.extension().string();
  if (extension != ".mcap" && extension != ".json") {
    return false;
  }
  return path.filename().string().find(".filtered.") != std::string::npos;
}

bool is_older_than(const std::filesystem::path& path, std::chrono::hours age) {
  std::error_code ec;
  const auto modified_at = std::filesystem::last_write_time(path, ec);
  if (ec) {
    return false;
  }
  return modified_at <= std::filesystem::file_time_type::clock::now() - age;
}

void add_record_paths_to_set(
  std::unordered_set<std::string>& protected_paths, const axon::uploader::UploadRecord& record
) {
  const auto add_path = [&protected_paths](const std::string& path) {
    if (!path.empty()) {
      protected_paths.insert(normalized_path_key(path));
    }
  };

  add_path(record.file_path);
  add_path(record.json_path);
  add_path(record.artifact_path);
  add_path(record.source_path);
}

void add_artifact_metadata_to_json(
  nlohmann::json& data, const axon::uploader::UploadRecord& record
) {
  data["artifact_type"] = record.artifact_type;
  data["source_path"] = record.source_path.empty() ? record.file_path : record.source_path;
  data["artifact_path"] = record.artifact_path.empty() ? record.file_path : record.artifact_path;
  data["filter_hash"] =
    record.filter_hash.empty() ? nlohmann::json(nullptr) : nlohmann::json(record.filter_hash);
  auto actual_topics = nlohmann::json::parse(record.actual_topics_json, nullptr, false);
  data["actual_topics"] = actual_topics.is_array() ? actual_topics : nlohmann::json::array();
  data["skipped_reason"] =
    record.skipped_reason.empty() ? nlohmann::json(nullptr) : nlohmann::json(record.skipped_reason);
  data["priority"] = record.priority;
  data["bandwidth_limit_mbps"] = record.bandwidth_limit_mbps;
  data["policy_dry_run"] = record.policy_dry_run;
  data["generation_status"] = record.generation_status;
}

bool min_file_size_trigger_ready(const FileGroup& group, double min_file_size_mb) {
  if (!std::isfinite(min_file_size_mb) || min_file_size_mb <= 0.0) {
    return false;
  }

  constexpr double BYTES_PER_MIB = 1024.0 * 1024.0;
  const double threshold = std::ceil(min_file_size_mb * BYTES_PER_MIB);
  if (threshold <= 0.0) {
    return true;
  }
  if (threshold >= static_cast<double>(std::numeric_limits<uint64_t>::max())) {
    return false;
  }
  return group.mcap_size_bytes >= static_cast<uint64_t>(threshold);
}

bool interval_trigger_ready(const FileGroup& group, int interval_sec) {
  if (interval_sec <= 0) {
    return false;
  }

  std::error_code ec;
  const auto modified_time = std::filesystem::last_write_time(group.mcap_path.string(), ec);
  if (ec) {
    return false;
  }

  const auto now = std::filesystem::file_time_type::clock::now();
  return now - modified_time >= std::chrono::seconds(interval_sec);
}

bool policy_rule_trigger_ready(const FileGroup& group, const PolicyRuleConfig& rule) {
  const auto& trigger = rule.trigger;
  return (group.completion_ready && trigger.on_task_complete) ||
         min_file_size_trigger_ready(group, trigger.min_file_size_mb) ||
         interval_trigger_ready(group, trigger.interval_sec);
}

bool any_policy_trigger_ready(const FileGroup& group, const UploadPolicyConfig& policy) {
  for (const auto& rule : policy.rules) {
    if (policy_rule_trigger_ready(group, rule)) {
      return true;
    }
  }
  return false;
}

bool policy_has_interval_trigger(const UploadPolicyConfig& policy) {
  if (!policy.enabled) {
    return false;
  }
  for (const auto& rule : policy.rules) {
    if (rule.trigger.interval_sec > 0) {
      return true;
    }
  }
  return false;
}

std::string existing_policy_record_reason(const axon::uploader::UploadRecord& record) {
  switch (record.status) {
    case axon::uploader::UploadStatus::PENDING:
    case axon::uploader::UploadStatus::ACTIVE:
    case axon::uploader::UploadStatus::RETRY_WAIT:
    case axon::uploader::UploadStatus::UPLOADED_WAIT_ACK:
      return "policy_snapshot_upload_in_progress";
    case axon::uploader::UploadStatus::COMPLETED:
      return "policy_snapshot_already_recorded";
    case axon::uploader::UploadStatus::SKIPPED:
      return "policy_snapshot_already_skipped";
    case axon::uploader::UploadStatus::FAILED:
      return "policy_snapshot_previous_failed";
  }
  return "policy_snapshot_already_tracked";
}

}  // namespace

UploadCoordinator::UploadCoordinator(
  const TransferConfig& config, WsClient& ws_client, FileScanner& scanner,
  std::shared_ptr<axon::uploader::EdgeUploader> uploader,
  std::shared_ptr<axon::uploader::UploadStateManager> state_manager, boost::asio::io_context& ioc
)
    : config_(config)
    , ws_client_(ws_client)
    , scanner_(scanner)
    , uploader_(std::move(uploader))
    , state_manager_(std::move(state_manager))
    , ioc_(ioc)
    , cleanup_retry_timer_(ioc_)
    , staging_cleanup_timer_(ioc_) {
  uploader_->setCallback(
    [this, &ioc = ioc_](const std::string& task_id, bool success, const std::string& error) {
      boost::asio::post(ioc, [this, task_id, success, error]() {
        on_upload_complete(task_id, success, error);
      });
    }
  );

  schedule_next_cleanup_timer();
  schedule_staging_cleanup_timer();
}

void UploadCoordinator::on_upload_request(const std::string& task_id, int priority) {
  auto group = scanner_.find(task_id);
  if (!group && config_.uploader.policy.enabled) {
    group = scanner_.find_candidate(task_id, policy_has_interval_trigger(config_.uploader.policy));
  }
  if (!group) {
    nlohmann::json msg = {
      {"type", "upload_not_found"},
      {"timestamp", current_timestamp()},
      {"data",
       {{"task_id", task_id},
        {"detail", "No MCAP file matching " + task_id + " in " + config_.scanner.data_dir}}}
    };
    ws_client_.send(msg);
    return;
  }

  auto enqueue_result = enqueue(*group, priority);
  if (enqueue_result.deferred) {
    nlohmann::json msg = {
      {"type", "upload_deferred"},
      {"timestamp", current_timestamp()},
      {"data",
       {{"task_id", task_id},
        {"reason",
         enqueue_result.reason.empty() ? "policy_trigger_not_satisfied" : enqueue_result.reason},
        {"file_size_bytes", enqueue_result.total_bytes}}}
    };
    ws_client_.send(msg);
    return;
  }

  if (enqueue_result.skipped) {
    nlohmann::json data = {
      {"task_id", task_id},
      {"reason", enqueue_result.reason},
      {"files", enqueue_result.files},
      {"total_bytes", enqueue_result.total_bytes}
    };
    if (!enqueue_result.record_path.empty()) {
      const auto record = state_manager_->get(enqueue_result.record_path);
      if (record) {
        data["status"] = axon::uploader::uploadStatusToString(record->status);
        add_artifact_metadata_to_json(data, *record);
      }
    }
    nlohmann::json msg = {
      {"type", "upload_skipped"}, {"timestamp", current_timestamp()}, {"data", data}
    };
    ws_client_.send(msg);
    return;
  }

  if (!enqueue_result.accepted) {
    nlohmann::json msg = {
      {"type", "upload_failed"},
      {"timestamp", current_timestamp()},
      {"data",
       {{"task_id", task_id},
        {"reason",
         enqueue_result.reason.empty() ? "upload enqueue rejected" : enqueue_result.reason},
        {"retry_count", 0},
        {"next_retry_at", ""}}}
    };
    ws_client_.send(msg);
    return;
  }

  nlohmann::json files = nlohmann::json::array();
  for (const auto& file : enqueue_result.files) {
    files.push_back(file);
  }
  const auto record = state_manager_->get(enqueue_result.record_path);
  nlohmann::json data = {
    {"task_id", task_id},
    {"files", files},
    {"total_bytes", enqueue_result.total_bytes},
    {"file_size_bytes", enqueue_result.total_bytes},
    {"checksum_sha256", record ? record->checksum_sha256 : group->checksum_sha256},
    {"upload_mode", group->json_path.empty() ? "mcap_only" : "mcap_json"}
  };
  if (record) {
    data["status"] = axon::uploader::uploadStatusToString(record->status);
    data["s3_key"] = record->s3_key;
    data["object_key"] = record->s3_key;
    data["file_size_bytes"] = record->file_size_bytes;
    data["checksum_sha256"] = record->checksum_sha256;
    data["upload_mode"] = record->json_path.empty() ? "mcap_only" : "mcap_json";
    add_artifact_metadata_to_json(data, *record);
  }

  nlohmann::json msg = {
    {"type", "upload_started"}, {"timestamp", current_timestamp()}, {"data", data}
  };
  ws_client_.send(msg);
}

void UploadCoordinator::on_upload_all() {
  auto groups =
    config_.uploader.policy.enabled
      ? scanner_.scan_all_candidates(policy_has_interval_trigger(config_.uploader.policy))
      : scanner_.scan_all();

  int enqueued_count = 0;
  int skipped_count = 0;
  int deferred_count = 0;
  for (const auto& group : groups) {
    auto result = enqueue(group, 0);
    if (result.accepted) {
      ++enqueued_count;
    } else if (result.skipped) {
      ++skipped_count;
    } else if (result.deferred) {
      ++deferred_count;
    }
  }

  nlohmann::json msg = {
    {"type", "status"},
    {"timestamp", current_timestamp()},
    {"data",
     {{"pending_count", enqueued_count},
      {"active_count",
       static_cast<int>(state_manager_->countByStatus(axon::uploader::UploadStatus::ACTIVE))},
      {"uploading_count",
       static_cast<int>(state_manager_->countByStatus(axon::uploader::UploadStatus::ACTIVE))},
      {"retry_wait_count",
       static_cast<int>(state_manager_->countByStatus(axon::uploader::UploadStatus::RETRY_WAIT))},
      {"completed_count",
       static_cast<int>(state_manager_->countByStatus(axon::uploader::UploadStatus::COMPLETED))},
      {"skipped_count",
       static_cast<int>(state_manager_->countByStatus(axon::uploader::UploadStatus::SKIPPED))},
      {"failed_count",
       static_cast<int>(state_manager_->countByStatus(axon::uploader::UploadStatus::FAILED))},
      {"skipped_now", skipped_count},
      {"deferred_now", deferred_count}}}
  };
  ws_client_.send(msg);
}

void UploadCoordinator::on_cancel(const std::string& task_id) {}

void UploadCoordinator::on_status_query() {
  send_status();
}

void UploadCoordinator::on_upload_ack(const std::string& task_id) {
  if (task_id.empty()) {
    return;
  }

  auto record = state_manager_->getByTaskId(task_id);
  if (!record) {
    nlohmann::json msg = {
      {"type", "upload_not_found"},
      {"timestamp", current_timestamp()},
      {"data", {{"task_id", task_id}, {"detail", "ACK for unknown task_id"}}}
    };
    ws_client_.send(msg);
    return;
  }

  if (record->status == axon::uploader::UploadStatus::COMPLETED) {
    return;
  }

  if (record->status != axon::uploader::UploadStatus::UPLOADED_WAIT_ACK) {
    return;
  }

  if (!config_.uploader.delete_after_upload) {
    state_manager_->markCompleted(record->file_path);
    return;
  }

  namespace fs = std::filesystem;
  std::error_code ec_mcap;
  std::error_code ec_json;
  const fs::path mcap_path(record->file_path);
  const fs::path json_path(record->json_path);
  const bool mcap_ok = !fs::exists(mcap_path) || fs::remove(mcap_path, ec_mcap);
  const bool json_ok =
    record->json_path.empty() || !fs::exists(json_path) || fs::remove(json_path, ec_json);

  if (mcap_ok && json_ok) {
    state_manager_->markCompleted(record->file_path);
    return;
  }

  std::string err = "cleanup failed";
  if (ec_mcap) {
    err += ": mcap=" + ec_mcap.message();
  }
  if (ec_json) {
    err += ", json=" + ec_json.message();
  }
  schedule_cleanup_retry(*record, err);
}

void UploadCoordinator::send_connected() {
  auto data = build_upload_observability_status(config_, *state_manager_, uploader_->stats());
  data["version"] = "0.1.0";
  data["device_id"] = config_.device_id;

  nlohmann::json msg = {
    {"type", "connected"}, {"timestamp", current_timestamp()}, {"data", std::move(data)}
  };
  ws_client_.send(msg);
}

void UploadCoordinator::send_status() {
  nlohmann::json msg = {
    {"type", "status"},
    {"timestamp", current_timestamp()},
    {"data", build_upload_observability_status(config_, *state_manager_, uploader_->stats())}
  };
  ws_client_.send(msg);
}

UploadCoordinator::EnqueueResult UploadCoordinator::enqueue(const FileGroup& group, int priority) {
  EnqueueResult result;
  result.record_path = group.mcap_path.string();
  result.files = {filename_for_path(group.mcap_path.string())};
  if (!group.json_path.empty()) {
    result.files.push_back(filename_for_path(group.json_path.string()));
  }
  result.total_bytes = group.mcap_size_bytes;

  if (!config_.uploader.policy.enabled) {
    result.accepted = uploader_->enqueue(
      group.mcap_path.string(),
      group.json_path.string(),
      group.task_id,
      config_.factory_id,
      config_.device_id,
      group.checksum_sha256,
      priority
    );
    if (!result.accepted) {
      result.reason = "upload enqueue rejected";
    }
    return result;
  }

  if (!group.completion_ready && !any_policy_trigger_ready(group, config_.uploader.policy)) {
    result.deferred = true;
    result.reason = "policy_trigger_not_satisfied";
    return result;
  }

  std::string topic_error;
  const auto topics = read_mcap_topic_info(group.mcap_path.string(), &topic_error);
  if (!topic_error.empty()) {
    result.reason = topic_error;
    return result;
  }

  auto evaluation =
    evaluate_upload_policy(config_.uploader.policy, topics, [&group](const PolicyRuleConfig& rule) {
      return policy_rule_trigger_ready(group, rule);
    });
  const auto filter_hash = compute_upload_policy_filter_hash(config_.uploader.policy);
  if (!evaluation.error_message.empty()) {
    result.reason = evaluation.error_message;
    return result;
  }
  if (evaluation.trigger_deferred) {
    result.deferred = true;
    result.reason = evaluation.skipped_reason.empty() ? "policy_trigger_not_satisfied"
                                                      : evaluation.skipped_reason;
    return result;
  }
  const int effective_priority = evaluation.priority != 0 ? evaluation.priority : priority;

  auto defer_existing_record = [&](const axon::uploader::UploadRecord& record) {
    result.deferred = true;
    result.record_path = record.file_path;
    result.reason = existing_policy_record_reason(record);
    result.total_bytes = record.file_size_bytes;
    result.files = {filename_for_path(record.file_path)};
    if (!record.json_path.empty()) {
      result.files.push_back(filename_for_path(record.json_path));
    }
  };

  auto make_metadata = [&](
                         const std::string& artifact_type,
                         const std::string& source_path,
                         const std::string& artifact_path,
                         const std::vector<McapTopicInfo>& actual_topics,
                         const std::string& skipped_reason,
                         const std::string& generation_status
                       ) {
    axon::uploader::UploadArtifactMetadata metadata;
    metadata.artifact_type = artifact_type;
    metadata.source_path = source_path;
    metadata.artifact_path = artifact_path;
    metadata.filter_hash = filter_hash;
    metadata.actual_topics_json = actual_topics_to_json(actual_topics);
    metadata.skipped_reason = skipped_reason;
    metadata.priority = effective_priority;
    metadata.bandwidth_limit_mbps = evaluation.bandwidth_limit_mbps;
    metadata.policy_dry_run = config_.uploader.policy.dry_run;
    metadata.generation_status = generation_status;
    return metadata;
  };

  if (config_.uploader.policy.dry_run) {
    if (const auto existing = state_manager_->get(group.mcap_path.string())) {
      defer_existing_record(*existing);
      return result;
    }

    result.accepted = uploader_->enqueue(
      group.mcap_path.string(),
      group.json_path.string(),
      group.task_id,
      config_.factory_id,
      config_.device_id,
      group.checksum_sha256,
      effective_priority,
      evaluation.bandwidth_limit_mbps
    );
    if (!result.accepted) {
      result.reason = "upload enqueue rejected";
      return result;
    }

    auto metadata = make_metadata(
      "raw_mcap",
      group.mcap_path.string(),
      group.mcap_path.string(),
      evaluation.actual_topics,
      evaluation.skipped_reason,
      "dry_run"
    );
    state_manager_->updateArtifactMetadata(group.mcap_path.string(), metadata);
    return result;
  }

  if (!evaluation.selected) {
    if (const auto existing = state_manager_->get(group.mcap_path.string())) {
      defer_existing_record(*existing);
      return result;
    }

    axon::uploader::UploadRecord record;
    record.file_path = group.mcap_path.string();
    record.json_path = "";
    record.s3_key = "";
    record.task_id = group.task_id;
    record.factory_id = config_.factory_id;
    record.device_id = config_.device_id;
    record.file_size_bytes = 0;
    record.checksum_sha256 = group.checksum_sha256;
    record.status = axon::uploader::UploadStatus::SKIPPED;

    const auto metadata = make_metadata(
      "filtered_mcap", group.mcap_path.string(), "", {}, evaluation.skipped_reason, "skipped"
    );
    record.artifact_type = metadata.artifact_type;
    record.source_path = metadata.source_path;
    record.artifact_path = metadata.artifact_path;
    record.filter_hash = metadata.filter_hash;
    record.actual_topics_json = metadata.actual_topics_json;
    record.skipped_reason = metadata.skipped_reason;
    record.priority = metadata.priority;
    record.bandwidth_limit_mbps = metadata.bandwidth_limit_mbps;
    record.policy_dry_run = metadata.policy_dry_run;
    record.generation_status = metadata.generation_status;

    result.skipped = state_manager_->insert(record);
    result.reason =
      evaluation.skipped_reason.empty() ? "skipped_empty_filter_result" : evaluation.skipped_reason;
    result.files.clear();
    result.total_bytes = 0;
    if (!result.skipped) {
      result.reason = "failed to persist skipped upload state";
    }
    return result;
  }

  const auto artifact_path =
    filtered_artifact_path_for(config_.uploader.policy, group, evaluation, filter_hash);
  if (const auto existing = state_manager_->get(artifact_path.string())) {
    defer_existing_record(*existing);
    return result;
  }

  auto write_result =
    inspect_reusable_filtered_mcap_copy(artifact_path.string(), evaluation.actual_topics);
  bool reused_artifact = write_result.success;
  if (!write_result.success) {
    write_result = write_filtered_mcap_copy(
      group.mcap_path.string(), artifact_path.string(), evaluation.actual_topics
    );
    reused_artifact = false;
  }
  if (!write_result.success) {
    if (!write_result.skipped_reason.empty()) {
      axon::uploader::UploadRecord record;
      record.file_path = group.mcap_path.string();
      record.json_path = "";
      record.s3_key = "";
      record.task_id = group.task_id;
      record.factory_id = config_.factory_id;
      record.device_id = config_.device_id;
      record.file_size_bytes = 0;
      record.checksum_sha256 = group.checksum_sha256;
      record.status = axon::uploader::UploadStatus::SKIPPED;

      const auto metadata = make_metadata(
        "filtered_mcap", group.mcap_path.string(), "", {}, write_result.skipped_reason, "skipped"
      );
      record.artifact_type = metadata.artifact_type;
      record.source_path = metadata.source_path;
      record.artifact_path = metadata.artifact_path;
      record.filter_hash = metadata.filter_hash;
      record.actual_topics_json = metadata.actual_topics_json;
      record.skipped_reason = metadata.skipped_reason;
      record.priority = metadata.priority;
      record.bandwidth_limit_mbps = metadata.bandwidth_limit_mbps;
      record.policy_dry_run = metadata.policy_dry_run;
      record.generation_status = metadata.generation_status;

      result.skipped = state_manager_->insert(record);
      result.reason = write_result.skipped_reason;
      result.files.clear();
      result.total_bytes = 0;
      if (!result.skipped) {
        result.reason = "failed to persist skipped upload state";
      }
      return result;
    }

    result.reason = write_result.error_message.empty() ? "failed to generate filtered MCAP"
                                                       : write_result.error_message;
    return result;
  }

  result.record_path = write_result.output_path;
  result.files = {filename_for_path(write_result.output_path)};
  std::string filtered_sidecar_path;
  if (!group.json_path.empty()) {
    const auto sidecar_path = filtered_sidecar_path_for(write_result.output_path);
    const auto sidecar_result = write_filtered_sidecar_copy(
      group.json_path.string(),
      sidecar_path.string(),
      group.mcap_path.string(),
      write_result.output_path,
      group.task_id + ".mcap",
      write_result.actual_topics,
      filter_hash,
      evaluation.rule_name,
      effective_priority,
      evaluation.bandwidth_limit_mbps,
      write_result.messages_written
    );
    if (!sidecar_result.success) {
      result.reason = sidecar_result.error_message.empty() ? "failed to generate filtered sidecar"
                                                           : sidecar_result.error_message;
      std::error_code ec;
      std::filesystem::remove(write_result.output_path, ec);
      if (!sidecar_result.output_path.empty()) {
        std::filesystem::remove(sidecar_result.output_path, ec);
      }
      return result;
    }
    filtered_sidecar_path = sidecar_result.output_path;
    if (!filtered_sidecar_path.empty()) {
      result.files.push_back(filename_for_path(filtered_sidecar_path));
    }
  }

  std::error_code size_ec;
  result.total_bytes = std::filesystem::file_size(write_result.output_path, size_ec);
  if (size_ec) {
    result.total_bytes = 0;
  }

  result.accepted = uploader_->enqueue(
    write_result.output_path,
    filtered_sidecar_path,
    group.task_id,
    config_.factory_id,
    config_.device_id,
    "",
    effective_priority,
    evaluation.bandwidth_limit_mbps
  );
  if (!result.accepted) {
    result.reason = "upload enqueue rejected";
    std::error_code ec;
    std::filesystem::remove(write_result.output_path, ec);
    if (!filtered_sidecar_path.empty()) {
      std::filesystem::remove(filtered_sidecar_path, ec);
    }
    return result;
  }

  auto metadata = make_metadata(
    "filtered_mcap",
    group.mcap_path.string(),
    write_result.output_path,
    write_result.actual_topics,
    "",
    reused_artifact ? "reused" : "generated"
  );
  state_manager_->updateArtifactMetadata(write_result.output_path, metadata);
  return result;
}

void UploadCoordinator::on_upload_complete(
  const std::string& task_id, bool success, const std::string& error
) {
  auto record = state_manager_->getByTaskId(task_id);
  if (success) {
    nlohmann::json data = {{"task_id", task_id}, {"bytes_uploaded", 0}, {"duration_ms", 0}};
    if (record) {
      data["status"] = axon::uploader::uploadStatusToString(record->status);
      data["s3_key"] = record->s3_key;
      data["object_key"] = record->s3_key;
      data["file_size_bytes"] = record->file_size_bytes;
      data["checksum_sha256"] = record->checksum_sha256;
      data["upload_mode"] = record->json_path.empty() ? "mcap_only" : "mcap_json";
      add_artifact_metadata_to_json(data, *record);
    }
    nlohmann::json msg = {
      {"type", "upload_complete"}, {"timestamp", current_timestamp()}, {"data", data}
    };
    ws_client_.send(msg);
  } else {
    const int retry_count = record ? record->retry_count : 0;
    const std::string next_retry_at = record ? record->next_retry_at : "";
    nlohmann::json msg = {
      {"type", "upload_failed"},
      {"timestamp", current_timestamp()},
      {"data",
       {{"task_id", task_id},
        {"reason", error},
        {"retry_count", retry_count},
        {"next_retry_at", next_retry_at}}}
    };
    ws_client_.send(msg);
  }
}

std::chrono::milliseconds UploadCoordinator::cleanup_delay_for_retry(int retry_count) const {
  const auto& cfg = config_.uploader.cleanup_retry;
  long long delay = static_cast<long long>(
    cfg.initial_delay_ms.count() * std::pow(cfg.backoff_multiplier, retry_count)
  );
  delay = std::min(delay, static_cast<long long>(cfg.max_delay_ms.count()));
  return std::chrono::milliseconds(delay);
}

void UploadCoordinator::schedule_cleanup_retry(
  const axon::uploader::UploadRecord& record, const std::string& error
) {
  const int next_retry_count = record.delete_retry_count + 1;
  const int max_retries = config_.uploader.cleanup_retry.max_retries;

  if (next_retry_count > max_retries) {
    state_manager_->markCompleted(record.file_path);
    nlohmann::json msg = {
      {"type", "local_cleanup_failed"},
      {"timestamp", current_timestamp()},
      {"data",
       {{"task_id", record.task_id},
        {"file_path", record.file_path},
        {"retry_count", record.delete_retry_count},
        {"reason", error}}}
    };
    ws_client_.send(msg);
    return;
  }

  const auto next_at =
    std::chrono::system_clock::now() + cleanup_delay_for_retry(record.delete_retry_count);
  const auto next_time = std::chrono::system_clock::to_time_t(next_at);
  std::tm tm{};
#ifdef _WIN32
  gmtime_s(&tm, &next_time);
#else
  gmtime_r(&next_time, &tm);
#endif
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &tm);
  state_manager_->updateDeleteRetry(record.file_path, next_retry_count, buf, error);
  schedule_next_cleanup_timer();
}

void UploadCoordinator::run_cleanup_retry_pass() {
  auto waiting_ack_records =
    state_manager_->getByStatus(axon::uploader::UploadStatus::UPLOADED_WAIT_ACK);
  const auto now = std::chrono::system_clock::now();

  for (const auto& record : waiting_ack_records) {
    if (record.delete_retry_count <= 0 || record.delete_next_retry_at.empty()) {
      continue;
    }
    const auto next_retry = parse_timestamp(record.delete_next_retry_at);
    if (!next_retry || next_retry.value() > now) {
      continue;
    }

    on_upload_ack(record.task_id);
  }

  schedule_next_cleanup_timer();
}

void UploadCoordinator::schedule_next_cleanup_timer() {
  auto waiting_ack_records =
    state_manager_->getByStatus(axon::uploader::UploadStatus::UPLOADED_WAIT_ACK);
  const auto now = std::chrono::system_clock::now();
  std::optional<std::chrono::system_clock::time_point> earliest;

  for (const auto& record : waiting_ack_records) {
    if (record.delete_retry_count <= 0 || record.delete_next_retry_at.empty()) {
      continue;
    }
    const auto ts = parse_timestamp(record.delete_next_retry_at);
    if (!ts) {
      continue;
    }
    if (!earliest || ts.value() < earliest.value()) {
      earliest = ts;
    }
  }

  cleanup_retry_timer_.cancel();
  if (!earliest) {
    return;
  }

  const auto delay =
    earliest.value() <= now
      ? std::chrono::milliseconds(0)
      : std::chrono::duration_cast<std::chrono::milliseconds>(earliest.value() - now);
  cleanup_retry_timer_.expires_after(delay);
  cleanup_retry_timer_.async_wait([this](const boost::system::error_code& ec) {
    if (!ec) {
      run_cleanup_retry_pass();
    }
  });
}

void UploadCoordinator::run_staging_cleanup_pass() {
  const auto& policy = config_.uploader.policy;
  if (!policy.enabled || policy.staging_cleanup_age_hours <= 0 ||
      policy.staging_cleanup_interval_ms <= 0 || policy.staging_dir.empty()) {
    return;
  }

  std::error_code ec;
  const auto staging_dir = std::filesystem::absolute(policy.staging_dir, ec).lexically_normal();
  if (ec || !std::filesystem::is_directory(staging_dir, ec)) {
    schedule_staging_cleanup_timer();
    return;
  }

  std::unordered_set<std::string> protected_paths;
  const auto collect_status = [this, &protected_paths](axon::uploader::UploadStatus status) {
    for (const auto& record : state_manager_->getByStatus(status)) {
      add_record_paths_to_set(protected_paths, record);
    }
  };

  collect_status(axon::uploader::UploadStatus::PENDING);
  collect_status(axon::uploader::UploadStatus::ACTIVE);
  collect_status(axon::uploader::UploadStatus::RETRY_WAIT);
  collect_status(axon::uploader::UploadStatus::UPLOADED_WAIT_ACK);
  collect_status(axon::uploader::UploadStatus::COMPLETED);
  collect_status(axon::uploader::UploadStatus::SKIPPED);
  collect_status(axon::uploader::UploadStatus::FAILED);

  const auto max_age = std::chrono::hours(policy.staging_cleanup_age_hours);
  std::filesystem::recursive_directory_iterator it(staging_dir, ec);
  const std::filesystem::recursive_directory_iterator end;
  while (!ec && it != end) {
    const auto path = it->path();
    it.increment(ec);

    std::error_code file_ec;
    if (!std::filesystem::is_regular_file(path, file_ec) || !is_filtered_staging_candidate(path) ||
        !is_older_than(path, max_age)) {
      continue;
    }

    if (protected_paths.find(normalized_path_key(path)) != protected_paths.end()) {
      continue;
    }

    std::error_code remove_ec;
    std::filesystem::remove(path, remove_ec);
  }

  schedule_staging_cleanup_timer();
}

void UploadCoordinator::schedule_staging_cleanup_timer() {
  const auto& policy = config_.uploader.policy;
  staging_cleanup_timer_.cancel();

  if (!policy.enabled || policy.staging_cleanup_age_hours <= 0 ||
      policy.staging_cleanup_interval_ms <= 0 || policy.staging_dir.empty()) {
    return;
  }

  staging_cleanup_timer_.expires_after(
    std::chrono::milliseconds(policy.staging_cleanup_interval_ms)
  );
  staging_cleanup_timer_.async_wait([this](const boost::system::error_code& ec) {
    if (!ec) {
      run_staging_cleanup_pass();
    }
  });
}

}  // namespace transfer
}  // namespace axon
