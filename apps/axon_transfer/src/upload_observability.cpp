// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#include "upload_observability.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace axon {
namespace transfer {

namespace {

std::string lowercase_copy(std::string value) {
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return value;
}

bool contains_sensitive_marker(const std::string& value) {
  const std::string lower = lowercase_copy(value);
  return lower.find("token") != std::string::npos || lower.find("secret") != std::string::npos ||
         lower.find("password") != std::string::npos ||
         lower.find("credential") != std::string::npos ||
         lower.find("authorization") != std::string::npos ||
         lower.find("access_key") != std::string::npos ||
         lower.find("access-key") != std::string::npos;
}

uint64_t bandwidth_limit_bytes_per_sec(double bandwidth_limit_mbps) {
  if (!std::isfinite(bandwidth_limit_mbps) || bandwidth_limit_mbps <= 0.0) {
    return 0;
  }

  constexpr double BYTES_PER_NETWORK_MEGABIT = 1000.0 * 1000.0 / 8.0;
  const double bytes_per_sec = bandwidth_limit_mbps * BYTES_PER_NETWORK_MEGABIT;
  if (bytes_per_sec >= static_cast<double>(std::numeric_limits<uint64_t>::max())) {
    return std::numeric_limits<uint64_t>::max();
  }

  const auto rounded = static_cast<uint64_t>(bytes_per_sec + 0.5);
  return rounded == 0 ? 1 : rounded;
}

double sanitize_bandwidth_limit_mbps(double bandwidth_limit_mbps) {
  return (!std::isfinite(bandwidth_limit_mbps) || bandwidth_limit_mbps <= 0.0)
           ? 0.0
           : bandwidth_limit_mbps;
}

double effective_bandwidth_limit_mbps(double process_limit_mbps, double upload_limit_mbps) {
  const double process_limit = sanitize_bandwidth_limit_mbps(process_limit_mbps);
  const double upload_limit = sanitize_bandwidth_limit_mbps(upload_limit_mbps);
  if (process_limit <= 0.0) {
    return upload_limit;
  }
  return process_limit;
}

std::string sanitize_error(const std::string& error) {
  if (error.empty()) {
    return "";
  }
  return contains_sensitive_marker(error) ? "[REDACTED]" : error;
}

std::string error_category(const std::string& error) {
  if (error.empty()) {
    return "";
  }

  const std::string lower = lowercase_copy(error);
  if (contains_sensitive_marker(error)) {
    return "authorization";
  }
  if (lower.find("timeout") != std::string::npos || lower.find("timed out") != std::string::npos) {
    return "timeout";
  }
  if (lower.find("credential") != std::string::npos ||
      lower.find("authorization") != std::string::npos ||
      lower.find("access denied") != std::string::npos ||
      lower.find("forbidden") != std::string::npos ||
      lower.find("signature") != std::string::npos) {
    return "authorization";
  }
  if (lower.find("checksum") != std::string::npos || lower.find("sha256") != std::string::npos) {
    return "checksum";
  }
  if (lower.find("not found") != std::string::npos ||
      lower.find("no such file") != std::string::npos ||
      lower.find("missing") != std::string::npos) {
    return "missing_file";
  }
  if (lower.find("network") != std::string::npos || lower.find("connect") != std::string::npos ||
      lower.find("resolve") != std::string::npos) {
    return "network";
  }
  if (lower.find("bucket") != std::string::npos || lower.find("s3") != std::string::npos ||
      lower.find("endpoint") != std::string::npos) {
    return "destination";
  }
  return "unknown";
}

std::string sanitize_endpoint_url(const std::string& endpoint_url) {
  if (endpoint_url.empty()) {
    return "";
  }

  std::string sanitized = endpoint_url;
  const auto scheme_pos = sanitized.find("://");
  const auto authority_start = scheme_pos == std::string::npos ? 0 : scheme_pos + 3;
  const auto path_start = sanitized.find('/', authority_start);
  const auto userinfo_end = sanitized.find('@', authority_start);
  if (userinfo_end != std::string::npos &&
      (path_start == std::string::npos || userinfo_end < path_start)) {
    sanitized.erase(authority_start, userinfo_end - authority_start + 1);
  }

  const auto query_start = sanitized.find('?');
  if (query_start != std::string::npos) {
    sanitized.erase(query_start);
  }
  return sanitized;
}

nlohmann::json parse_actual_topics_json(const std::string& value) {
  if (value.empty()) {
    return nlohmann::json::array();
  }

  auto parsed = nlohmann::json::parse(value, nullptr, false);
  return parsed.is_array() ? parsed : nlohmann::json::array();
}

nlohmann::json upload_record_to_json(const axon::uploader::UploadRecord& record) {
  const bool mcap_only = record.json_path.empty();
  return {
    {"task_id", record.task_id},
    {"status", axon::uploader::uploadStatusToString(record.status)},
    {"upload_mode", mcap_only ? "mcap_only" : "mcap_json"},
    {"file_path", record.file_path},
    {"json_path", mcap_only ? nlohmann::json(nullptr) : nlohmann::json(record.json_path)},
    {"s3_key", record.s3_key},
    {"object_key", record.s3_key},
    {"file_size_bytes", record.file_size_bytes},
    {"checksum_sha256", record.checksum_sha256},
    {"retry_count", record.retry_count},
    {"last_error", sanitize_error(record.last_error)},
    {"last_error_category", error_category(record.last_error)},
    {"next_retry_at",
     record.next_retry_at.empty() ? nlohmann::json(nullptr) : nlohmann::json(record.next_retry_at)},
    {"updated_at", record.updated_at},
    {"completed_at",
     record.completed_at.empty() ? nlohmann::json(nullptr) : nlohmann::json(record.completed_at)},
    {"delete_retry_count", record.delete_retry_count},
    {"delete_next_retry_at",
     record.delete_next_retry_at.empty() ? nlohmann::json(nullptr)
                                         : nlohmann::json(record.delete_next_retry_at)},
    {"delete_last_error", sanitize_error(record.delete_last_error)},
    {"delete_last_error_category", error_category(record.delete_last_error)},
    {"artifact_type", record.artifact_type},
    {"source_path", record.source_path.empty() ? record.file_path : record.source_path},
    {"artifact_path", record.artifact_path.empty() ? record.file_path : record.artifact_path},
    {"filter_hash",
     record.filter_hash.empty() ? nlohmann::json(nullptr) : nlohmann::json(record.filter_hash)},
    {"actual_topics", parse_actual_topics_json(record.actual_topics_json)},
    {"skipped_reason",
     record.skipped_reason.empty() ? nlohmann::json(nullptr)
                                   : nlohmann::json(record.skipped_reason)},
    {"priority", record.priority},
    {"bandwidth_limit_mbps", record.bandwidth_limit_mbps},
    {"bandwidth_limit_bytes_per_sec", bandwidth_limit_bytes_per_sec(record.bandwidth_limit_mbps)},
    {"policy_dry_run", record.policy_dry_run},
    {"generation_status", record.generation_status}
  };
}

uint64_t sum_bytes(const std::vector<axon::uploader::UploadRecord>& records) {
  uint64_t total = 0;
  for (const auto& record : records) {
    total += record.file_size_bytes;
  }
  return total;
}

uint64_t min_positive_effective_bandwidth_limit_bytes(
  const std::vector<axon::uploader::UploadRecord>& records, double process_limit_mbps
) {
  uint64_t min_limit = 0;
  for (const auto& record : records) {
    const auto limit_bytes = bandwidth_limit_bytes_per_sec(
      effective_bandwidth_limit_mbps(process_limit_mbps, record.bandwidth_limit_mbps)
    );
    if (limit_bytes == 0) {
      continue;
    }
    min_limit = min_limit == 0 ? limit_bytes : std::min(min_limit, limit_bytes);
  }
  return min_limit;
}

void append_records(
  nlohmann::json& target, const std::vector<axon::uploader::UploadRecord>& records
) {
  for (const auto& record : records) {
    target.push_back(upload_record_to_json(record));
  }
}

}  // namespace

nlohmann::json build_upload_observability_status(
  const TransferConfig& config, axon::uploader::UploadStateManager& state_manager,
  const axon::uploader::UploaderStats& stats
) {
  auto pending_records = state_manager.getByStatus(axon::uploader::UploadStatus::PENDING);
  auto active_records = state_manager.getByStatus(axon::uploader::UploadStatus::ACTIVE);
  auto retry_wait_records = state_manager.getByStatus(axon::uploader::UploadStatus::RETRY_WAIT);
  auto waiting_ack_records =
    state_manager.getByStatus(axon::uploader::UploadStatus::UPLOADED_WAIT_ACK);
  auto completed_records = state_manager.getByStatus(axon::uploader::UploadStatus::COMPLETED);
  auto skipped_records = state_manager.getByStatus(axon::uploader::UploadStatus::SKIPPED);
  auto failed_records = state_manager.getByStatus(axon::uploader::UploadStatus::FAILED);

  nlohmann::json waiting_ack_task_ids = nlohmann::json::array();
  for (const auto& record : waiting_ack_records) {
    if (!record.task_id.empty()) {
      waiting_ack_task_ids.push_back(record.task_id);
    }
  }

  nlohmann::json uploads = nlohmann::json::array();
  append_records(uploads, pending_records);
  append_records(uploads, active_records);
  append_records(uploads, retry_wait_records);
  append_records(uploads, waiting_ack_records);
  append_records(uploads, completed_records);
  append_records(uploads, skipped_records);
  append_records(uploads, failed_records);

  const uint64_t pending_bytes = sum_bytes(pending_records);
  const uint64_t active_bytes = sum_bytes(active_records);
  const uint64_t retry_wait_bytes = sum_bytes(retry_wait_records);
  const uint64_t waiting_ack_bytes = sum_bytes(waiting_ack_records);
  const uint64_t completed_bytes = sum_bytes(completed_records);
  const uint64_t skipped_bytes = sum_bytes(skipped_records);
  const uint64_t failed_bytes = sum_bytes(failed_records);
  const uint64_t tracked_bytes = pending_bytes + active_bytes + retry_wait_bytes +
                                 waiting_ack_bytes + completed_bytes + skipped_bytes + failed_bytes;
  const uint64_t recovered_count = stats.files_recovered_from_state.load();
  const uint64_t current_upload_bytes_per_sec = stats.current_upload_bytes_per_sec.load();
  const uint64_t stats_bandwidth_limit_bytes_per_sec = stats.bandwidth_limit_bytes_per_sec.load();
  const uint64_t configured_bandwidth_limit_bytes_per_sec =
    bandwidth_limit_bytes_per_sec(config.uploader.bandwidth_limit_mbps);
  const uint64_t configured_effective_bandwidth_limit_bytes_per_sec =
    stats_bandwidth_limit_bytes_per_sec > 0 ? stats_bandwidth_limit_bytes_per_sec
                                            : configured_bandwidth_limit_bytes_per_sec;
  const uint64_t active_bandwidth_limit_bytes_per_sec =
    min_positive_effective_bandwidth_limit_bytes(
      active_records, config.uploader.bandwidth_limit_mbps
    );
  const uint64_t pending_bandwidth_limit_bytes_per_sec =
    min_positive_effective_bandwidth_limit_bytes(
      pending_records, config.uploader.bandwidth_limit_mbps
    );
  uint64_t effective_bandwidth_limit_bytes_per_sec =
    active_bandwidth_limit_bytes_per_sec > 0 ? active_bandwidth_limit_bytes_per_sec
                                             : configured_effective_bandwidth_limit_bytes_per_sec;
  if (effective_bandwidth_limit_bytes_per_sec == 0) {
    effective_bandwidth_limit_bytes_per_sec = pending_bandwidth_limit_bytes_per_sec;
  }
  const bool throttle_enabled = effective_bandwidth_limit_bytes_per_sec > 0;
  const bool throttle_active = throttle_enabled && stats.files_uploading.load() > 0 &&
                               (configured_effective_bandwidth_limit_bytes_per_sec > 0 ||
                                active_bandwidth_limit_bytes_per_sec > 0);
  const double effective_bandwidth_limit_mbps =
    effective_bandwidth_limit_bytes_per_sec > 0
      ? static_cast<double>(effective_bandwidth_limit_bytes_per_sec) * 8.0 / 1000.0 / 1000.0
      : 0.0;

  return {
    {"pending_count", static_cast<int>(pending_records.size())},
    {"active_count", static_cast<int>(active_records.size())},
    {"uploading_count", static_cast<int>(active_records.size())},
    {"retry_wait_count", static_cast<int>(retry_wait_records.size())},
    {"waiting_ack_count", static_cast<int>(waiting_ack_records.size())},
    {"waiting_ack_task_ids", waiting_ack_task_ids},
    {"completed_count", static_cast<int>(completed_records.size())},
    {"skipped_count", static_cast<int>(skipped_records.size())},
    {"failed_count", static_cast<int>(failed_records.size())},
    {"status_counts",
     {{"pending", pending_records.size()},
      {"active", active_records.size()},
      {"retry_wait", retry_wait_records.size()},
      {"uploaded_wait_ack", waiting_ack_records.size()},
      {"completed", completed_records.size()},
      {"skipped", skipped_records.size()},
      {"failed", failed_records.size()}}},
    {"pending_bytes", state_manager.pendingBytes()},
    {"progress",
     {{"bytes_uploaded", stats.bytes_uploaded.load()},
      {"current_bytes_per_sec", current_upload_bytes_per_sec},
      {"throttle",
       {{"enabled", throttle_enabled},
        {"active", throttle_active},
        {"limit_mbps", effective_bandwidth_limit_mbps},
        {"limit_bytes_per_sec", effective_bandwidth_limit_bytes_per_sec},
        {"active_upload_limit_bytes_per_sec", active_bandwidth_limit_bytes_per_sec},
        {"pending_upload_limit_bytes_per_sec", pending_bandwidth_limit_bytes_per_sec},
        {"current_bytes_per_sec", current_upload_bytes_per_sec}}},
      {"pending_bytes", pending_bytes},
      {"active_bytes", active_bytes},
      {"retry_wait_bytes", retry_wait_bytes},
      {"waiting_ack_bytes", waiting_ack_bytes},
      {"completed_bytes", completed_bytes},
      {"skipped_bytes", skipped_bytes},
      {"failed_bytes", failed_bytes},
      {"tracked_bytes", tracked_bytes}}},
    {"destination",
     {{"bucket", config.uploader.s3.bucket},
      {"endpoint_url", sanitize_endpoint_url(config.uploader.s3.endpoint_url)},
      {"region", config.uploader.s3.region}}},
    {"recovery",
     {{"state_db_path", config.uploader.state_db_path},
      {"recovered_from_state", recovered_count > 0},
      {"recovered_count", recovered_count},
      {"incomplete_count",
       pending_records.size() + active_records.size() + retry_wait_records.size()}}},
    {"uploads", uploads},
    {"bytes_per_sec", current_upload_bytes_per_sec}
  };
}

}  // namespace transfer
}  // namespace axon
