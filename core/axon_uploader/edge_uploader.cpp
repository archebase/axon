// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#include "edge_uploader.hpp"

#include <openssl/evp.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <sstream>
#include <utility>
#include <vector>

#include "uploader_impl.hpp"

// Logging infrastructure (optional - only if axon_logging is linked)
#ifdef AXON_HAS_LOGGING
#define AXON_LOG_COMPONENT "edge_uploader"
#include <axon_log_macros.hpp>
#else
// Fallback to stderr when logging is not available
#define AXON_LOG_DEBUG(msg) \
  do { \
  } while (0)
#define AXON_LOG_INFO(msg) std::cerr << "[INFO] " << msg << std::endl
#define AXON_LOG_WARN(msg) std::cerr << "[WARN] " << msg << std::endl
#define AXON_LOG_ERROR(msg) std::cerr << "[ERROR] " << msg << std::endl
#endif

namespace fs = std::filesystem;

namespace axon {
namespace uploader {

namespace {

uint64_t bandwidthLimitBytesPerSec(double bandwidth_limit_mbps) {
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

double sanitizeBandwidthLimitMbps(double bandwidth_limit_mbps) {
  return (!std::isfinite(bandwidth_limit_mbps) || bandwidth_limit_mbps <= 0.0)
           ? 0.0
           : bandwidth_limit_mbps;
}

}  // namespace

double effectiveUploadBandwidthLimitMbps(double process_limit_mbps, double upload_limit_mbps) {
  const double process_limit = sanitizeBandwidthLimitMbps(process_limit_mbps);
  const double upload_limit = sanitizeBandwidthLimitMbps(upload_limit_mbps);

  if (process_limit <= 0.0) {
    return upload_limit;
  }
  return process_limit;
}

namespace {

UploaderConfig normalizeUploaderConfig(UploaderConfig config) {
  config.bandwidth_limit_mbps = sanitizeBandwidthLimitMbps(config.bandwidth_limit_mbps);
  config.s3.bandwidth_limit_mbps = sanitizeBandwidthLimitMbps(config.s3.bandwidth_limit_mbps);

  if (config.bandwidth_limit_mbps <= 0.0) {
    config.bandwidth_limit_mbps = config.s3.bandwidth_limit_mbps;
  }
  if (config.s3.bandwidth_limit_mbps <= 0.0) {
    config.s3.bandwidth_limit_mbps = config.bandwidth_limit_mbps;
  }
  return config;
}

std::string formatSystemTimestamp(std::chrono::system_clock::time_point time_point) {
  auto time = std::chrono::system_clock::to_time_t(time_point);
  std::tm tm{};
#ifdef _WIN32
  gmtime_s(&tm, &time);
#else
  gmtime_r(&time, &tm);
#endif

  std::ostringstream ss;
  ss << std::put_time(&tm, "%Y-%m-%dT%H:%M:%SZ");
  return ss.str();
}

std::optional<std::chrono::system_clock::time_point> parseSystemTimestamp(
  const std::string& value
) {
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
  std::time_t time = _mkgmtime(&tm);
#else
  std::time_t time = timegm(&tm);
#endif
  if (time < 0) {
    return std::nullopt;
  }
  return std::chrono::system_clock::from_time_t(time);
}

std::string computeSha256(const std::string& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) {
    return "";
  }

  EVP_MD_CTX* context = EVP_MD_CTX_new();
  if (!context) {
    return "";
  }

  std::string checksum;
  if (EVP_DigestInit_ex(context, EVP_sha256(), nullptr) == 1) {
    std::vector<char> buffer(64 * 1024);
    while (input.good()) {
      input.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
      const std::streamsize read_count = input.gcount();
      if (read_count > 0 &&
          EVP_DigestUpdate(context, buffer.data(), static_cast<size_t>(read_count)) != 1) {
        EVP_MD_CTX_free(context);
        return "";
      }
    }

    unsigned char digest[EVP_MAX_MD_SIZE];
    unsigned int digest_len = 0;
    if (!input.bad() && EVP_DigestFinal_ex(context, digest, &digest_len) == 1) {
      std::ostringstream out;
      out << std::hex << std::setfill('0');
      for (unsigned int i = 0; i < digest_len; ++i) {
        out << std::setw(2) << static_cast<int>(digest[i]);
      }
      checksum = out.str();
    }
  }

  EVP_MD_CTX_free(context);
  return checksum;
}

}  // namespace

// Internal implementation with dependency injection
// Exposed for testing via edge_uploader_test_helpers.hpp
bool validateFilesExistImpl(
  const std::string& mcap_path, const std::string& json_path, const IFileSystem& filesystem
) {
  if (!filesystem.exists(mcap_path)) {
    return false;
  }
  if (!json_path.empty() && !filesystem.exists(json_path)) {
    return false;
  }
  return true;
}

uint64_t getFileSizeImpl(const std::string& path, const IFileSystem& filesystem) {
  return filesystem.file_size(path);
}

void cleanupLocalFilesImpl(
  const std::string& mcap_path, const std::string& json_path, const IFileSystem& filesystem
) {
  if (!mcap_path.empty() && filesystem.exists(mcap_path)) {
    filesystem.remove(mcap_path);
  }
  if (!json_path.empty() && filesystem.exists(json_path)) {
    filesystem.remove(json_path);
  }
}

void moveToFailedDirImpl(
  const std::string& mcap_path, const std::string& json_path, const std::string& failed_dir,
  const IFileSystem& filesystem
) {
  // Create failed directory if needed
  filesystem.create_directories(failed_dir);

  // Move files
  if (!mcap_path.empty() && filesystem.exists(mcap_path)) {
    fs::path dest = fs::path(failed_dir) / fs::path(mcap_path).filename();  // LCOV_EXCL_BR_LINE
    filesystem.rename(mcap_path, dest.string());                            // LCOV_EXCL_BR_LINE
  }
  if (!json_path.empty() && filesystem.exists(json_path)) {
    fs::path dest = fs::path(failed_dir) / fs::path(json_path).filename();  // LCOV_EXCL_BR_LINE
    filesystem.rename(json_path, dest.string());                            // LCOV_EXCL_BR_LINE
  }
}

FileUploadResult uploadSingleFileImpl(
  const std::string& local_path, const std::string& s3_key, const std::string& checksum,
  const IFileSystem& filesystem, S3Client* s3_client, ProgressCallback progress_cb
) {
  // Check file exists
  // LCOV_EXCL_BR_START - File existence check is a common operation
  if (!filesystem.exists(local_path)) {
    // LCOV_EXCL_BR_LINE - String concatenation
    std::string error_msg = "File not found: " + local_path;
    AXON_LOG_ERROR(error_msg);
    return FileUploadResult::fail(error_msg, false);  // Not retryable
  }
  // LCOV_EXCL_BR_STOP

  // Prepare metadata
  std::map<std::string, std::string> metadata;
  if (!checksum.empty()) {
    metadata["checksum-sha256"] = checksum;
  }

  // Upload
  auto result = s3_client->uploadFile(
    local_path, s3_key, metadata, std::move(progress_cb)
  );  // LCOV_EXCL_BR_LINE

  if (result.success) {
    // Verify checksum if provided
    if (!checksum.empty()) {
      if (!s3_client->verifyUpload(s3_key, checksum)) {
        return FileUploadResult::fail("Checksum verification failed", true);  // Retryable
      }
    }
    return FileUploadResult::ok();
  } else {
    return FileUploadResult::fail(result.error_message, result.is_retryable);
  }
}

EdgeUploader::EdgeUploader(const UploaderConfig& config)
    : config_(normalizeUploaderConfig(config))
    ,
    // LCOV_EXCL_BR_START - Smart pointer operations generate exception-safety branches
    // that are standard library implementation details
    queue_(std::make_unique<UploadQueue>())
    , s3_client_(std::make_unique<S3Client>(config_.s3))
    , state_manager_(std::make_unique<UploadStateManager>(config_.state_db_path))
    , retry_handler_(std::make_unique<RetryHandler>(config_.retry))
    ,
    // LCOV_EXCL_BR_STOP
    last_successful_upload_(std::chrono::system_clock::now()) {
  stats_.bandwidth_limit_bytes_per_sec = bandwidthLimitBytesPerSec(config_.bandwidth_limit_mbps);
}

EdgeUploader::~EdgeUploader() {
  stop();
}

void EdgeUploader::start() {
  if (running_.exchange(true)) {
    return;  // Already running
  }

  // Crash recovery: re-queue incomplete uploads from previous run
  auto incomplete = state_manager_->getIncomplete();  // LCOV_EXCL_BR_LINE
  stats_.files_recovered_from_state = incomplete.size();
  for (const auto& record : incomplete) {
    UploadItem item;                                // LCOV_EXCL_BR_LINE
    item.mcap_path = record.file_path;              // LCOV_EXCL_BR_LINE
    item.json_path = record.json_path;              // LCOV_EXCL_BR_LINE
    item.task_id = record.task_id;                  // LCOV_EXCL_BR_LINE
    item.factory_id = record.factory_id;            // LCOV_EXCL_BR_LINE
    item.device_id = record.device_id;              // LCOV_EXCL_BR_LINE
    item.checksum_sha256 = record.checksum_sha256;  // LCOV_EXCL_BR_LINE
    item.file_size_bytes = record.file_size_bytes;
    item.priority = record.priority;
    item.bandwidth_limit_mbps = sanitizeBandwidthLimitMbps(record.bandwidth_limit_mbps);
    item.retry_count = record.retry_count;
    item.created_at = std::chrono::steady_clock::now();

    // Reconstruct s3_key_prefix from stored s3_key
    // s3_key format: "factory/device/date/task_id.mcap"
    // s3_key_prefix: "factory/device/date"
    // LCOV_EXCL_BR_START - exception safety branches for string concatenation
    if (!record.s3_key.empty()) {
      size_t last_slash = record.s3_key.rfind('/');
      if (last_slash != std::string::npos) {
        item.s3_key_prefix = record.s3_key.substr(0, last_slash);
      }
    }
    // LCOV_EXCL_BR_STOP

    // Fallback: reconstruct from components if s3_key is missing
    if (item.s3_key_prefix.empty() && !record.factory_id.empty() && !record.device_id.empty()) {
      item.s3_key_prefix = record.factory_id + "/" + record.device_id + "/" +
                           currentDateString();  // LCOV_EXCL_BR_LINE

      AXON_LOG_WARN(
        "Crash recovery: reconstructed s3_key_prefix from components for " << record.file_path
      );
    }

    if (record.status == UploadStatus::RETRY_WAIT) {
      const auto retry_at = parseSystemTimestamp(record.next_retry_at);
      if (retry_at && retry_at.value() > std::chrono::system_clock::now()) {
        const auto delay = std::chrono::duration_cast<std::chrono::milliseconds>(
          retry_at.value() - std::chrono::system_clock::now()
        );
        item.next_retry_at = std::chrono::steady_clock::now() + delay;
        queue_->requeue_for_retry(std::move(item));  // LCOV_EXCL_BR_LINE
        continue;
      }
    }

    // Reset interrupted active uploads to pending for re-upload.
    state_manager_->updateStatus(record.file_path, UploadStatus::PENDING);  // LCOV_EXCL_BR_LINE
    queue_->enqueue(std::move(item));                                       // LCOV_EXCL_BR_LINE
  }

  // Update stats
  stats_.files_pending = queue_->size() + queue_->retry_size();  // LCOV_EXCL_BR_LINE

  // Start worker threads
  workers_.reserve(config_.num_workers);
  for (int i = 0; i < config_.num_workers; ++i) {
    workers_.emplace_back(&EdgeUploader::workerLoop, this, i);  // LCOV_EXCL_BR_LINE
  }
}

void EdgeUploader::stop() {
  if (!running_.exchange(false)) {
    return;  // Already stopped
  }

  // Signal queue shutdown
  queue_->shutdown();

  // Wait for workers to finish
  for (auto& worker : workers_) {
    if (worker.joinable()) {  // LCOV_EXCL_BR_LINE
      worker.join();          // LCOV_EXCL_BR_LINE
    }
  }
  workers_.clear();
}

bool EdgeUploader::isRunning() const {
  return running_.load();
}

bool EdgeUploader::enqueue(
  const std::string& mcap_path, const std::string& json_path, const std::string& task_id,
  const std::string& factory_id, const std::string& device_id, const std::string& checksum_sha256,
  int priority, double bandwidth_limit_mbps
) {
  // Validate required parameters to prevent malformed S3 keys
  if (mcap_path.empty()) {
    AXON_LOG_ERROR("Cannot enqueue upload - mcap_path is empty");  // LCOV_EXCL_BR_LINE
    return false;
  }
  if (task_id.empty()) {
    AXON_LOG_ERROR("Cannot enqueue upload - task_id is empty");  // LCOV_EXCL_BR_LINE
    return false;
  }
  if (factory_id.empty()) {
    AXON_LOG_ERROR("Cannot enqueue upload - factory_id is empty");  // LCOV_EXCL_BR_LINE
    return false;
  }
  if (device_id.empty()) {
    AXON_LOG_ERROR("Cannot enqueue upload - device_id is empty");  // LCOV_EXCL_BR_LINE
    return false;
  }

  // Validate local inputs before enqueueing. JSON is optional in MCAP-only mode,
  // but when provided it remains the legacy completion sentinel and is uploaded last.
  // LCOV_EXCL_BR_START - Smart pointer operations generate exception-safety branches
  static FileSystemImpl default_filesystem;
  if (!validateFilesExistImpl(mcap_path, json_path, default_filesystem)) {
    if (!default_filesystem.exists(mcap_path)) {
      AXON_LOG_ERROR("Cannot enqueue upload - mcap_path does not exist: " << mcap_path);
    } else {
      AXON_LOG_ERROR("Cannot enqueue upload - json_path does not exist: " << json_path);
    }
    return false;
  }
  // LCOV_EXCL_BR_STOP

  // Get file size (file existence already verified above)
  uint64_t file_size = getFileSizeImpl(mcap_path, default_filesystem);  // LCOV_EXCL_BR_LINE
  std::string checksum_to_store = checksum_sha256;
  if (checksum_to_store.empty()) {
    checksum_to_store = computeSha256(mcap_path);
    if (checksum_to_store.empty()) {
      AXON_LOG_ERROR("Cannot enqueue upload - failed to compute SHA-256 for " << mcap_path);
      return false;
    }
  }

  // Create upload item
  UploadItem item(
    mcap_path, json_path, task_id, factory_id, device_id, checksum_to_store, file_size
  );  // LCOV_EXCL_BR_LINE
  item.priority = priority;
  item.bandwidth_limit_mbps = sanitizeBandwidthLimitMbps(bandwidth_limit_mbps);

  // Construct S3 key prefix
  item.s3_key_prefix =
    factory_id + "/" + device_id + "/" + currentDateString();  // LCOV_EXCL_BR_LINE

  // Build state DB record for crash recovery
  // LCOV_EXCL_BR_START
  UploadRecord record;
  record.file_path = mcap_path;
  record.json_path = json_path;
  record.s3_key = item.s3_key_prefix + "/" + task_id + ".mcap";
  record.task_id = task_id;
  record.factory_id = factory_id;
  record.device_id = device_id;
  record.file_size_bytes = file_size;
  record.checksum_sha256 = checksum_to_store;
  record.status = UploadStatus::PENDING;
  record.priority = priority;
  record.bandwidth_limit_mbps = item.bandwidth_limit_mbps;
  // LCOV_EXCL_BR_STOP

  // Persist to state DB - if this fails (disk full, DB corruption),
  // do NOT queue the upload as we cannot track it for retry/recovery
  if (!state_manager_->insert(record)) {
    AXON_LOG_ERROR(
      "Failed to persist upload state for " << mcap_path
                                            << " - upload not queued (disk full or DB error?)"
    );
    return false;
  }

  // Add to queue
  // Increment pending count BEFORE enqueue to avoid race condition:
  // enqueue() notifies workers, and a worker could decrement files_pending
  // before we increment it, causing unsigned underflow to UINT64_MAX
  stats_.files_pending++;
  if (!queue_->enqueue(std::move(item))) {
    // Queue full (capacity exceeded) - revert the pending count and clean up orphan state record
    stats_.files_pending--;
    state_manager_->remove(mcap_path);
    AXON_LOG_ERROR("Failed to enqueue upload for " << mcap_path << " - queue at capacity");
    return false;
  }

  // Check backpressure
  checkBackpressure();
  return true;
}

const UploaderStats& EdgeUploader::stats() const {
  return stats_;
}

HealthStatus EdgeUploader::getHealthStatus() const {
  std::lock_guard<std::mutex> lock(stats_mutex_);

  HealthStatus status;
  status.pending_count = stats_.files_pending.load();
  status.pending_bytes = queue_->pending_bytes();
  status.failed_count = stats_.files_failed.load();
  status.last_successful_upload = last_successful_upload_;

  // Determine health
  if (!running_) {
    status.healthy = false;
    status.message = "Uploader not running";
  } else if (status.pending_bytes > config_.alert_pending_bytes) {
    status.healthy = false;
    status.message = "ALERT: Pending queue exceeds threshold";
  } else if (status.pending_bytes > config_.warn_pending_bytes) {
    status.healthy = true;
    status.message = "WARNING: Pending queue growing";
  } else {
    status.healthy = true;
    status.message = "OK";
  }

  return status;
}

void EdgeUploader::setCallback(UploadCallback callback) {
  std::lock_guard<std::mutex> lock(callback_mutex_);
  callback_ = std::move(callback);
}

const UploaderConfig& EdgeUploader::config() const {
  return config_;
}

void EdgeUploader::workerLoop(int worker_id) {
  (void)worker_id;  // May use for logging

  while (running_) {
    auto item = queue_->dequeue_with_timeout(std::chrono::milliseconds(1000));
    if (!item) {
      continue;  // Timeout or shutdown
    }

    stats_.files_pending--;
    stats_.files_uploading++;

    processItem(*item);

    stats_.files_uploading--;
  }
}

void EdgeUploader::processItem(const UploadItem& item) {
  // Update state to ACTIVE
  state_manager_->updateStatus(item.mcap_path, UploadStatus::ACTIVE);

  // Upload order: MCAP first, optional JSON last for legacy sidecar mode.
  std::string mcap_s3_key = item.s3_key_prefix + "/" + item.task_id + ".mcap";  // LCOV_EXCL_BR_LINE
  std::string json_s3_key = item.s3_key_prefix + "/" + item.task_id + ".json";  // LCOV_EXCL_BR_LINE

  // Step 1: Upload MCAP file (skip if already in S3 from previous retry)
  FileUploadResult mcap_result = FileUploadResult::ok();
  if (s3_client_->objectExists(mcap_s3_key)) {
    // MCAP already uploaded (retry after JSON failure) - verify checksum
    if (item.checksum_sha256.empty() ||
        s3_client_->verifyUpload(mcap_s3_key, item.checksum_sha256)) {
      AXON_LOG_INFO("MCAP already in S3, skipping upload: " << mcap_s3_key);
      // mcap_result already set to ok()
    } else {
      AXON_LOG_WARN("MCAP in S3 has wrong checksum, re-uploading: " << mcap_s3_key);
      mcap_result = uploadSingleFile(
        item.mcap_path, mcap_s3_key, item.checksum_sha256, item.bandwidth_limit_mbps
      );
    }
  } else {
    mcap_result = uploadSingleFile(
      item.mcap_path, mcap_s3_key, item.checksum_sha256, item.bandwidth_limit_mbps
    );
  }

  if (!mcap_result.success) {
    // MCAP upload failed - handle with complete item context
    onUploadFailure(item, mcap_result.error_message, mcap_result.is_retryable);
    return;
  }

  if (item.json_path.empty()) {
    onUploadSuccess(item);
    return;
  }

  // Step 2: Upload JSON sidecar (legacy mode signals completion)
  FileUploadResult json_result =
    uploadSingleFile(item.json_path, json_s3_key, "", item.bandwidth_limit_mbps);

  if (!json_result.success) {
    // JSON upload failed after MCAP succeeded
    // Re-queue with complete item - on retry, MCAP upload will succeed quickly
    // since the file is already in S3 (objectExists check above)
    onUploadFailure(
      item, "JSON sidecar upload failed: " + json_result.error_message, json_result.is_retryable
    );  // LCOV_EXCL_BR_LINE
    return;
  }

  // Both uploads succeeded
  onUploadSuccess(item);
}

FileUploadResult EdgeUploader::uploadSingleFile(
  const std::string& local_path, const std::string& s3_key, const std::string& checksum,
  double bandwidth_limit_mbps
) {
  static FileSystemImpl default_filesystem;  // LCOV_EXCL_BR_LINE
  const auto effective_limit =
    effectiveUploadBandwidthLimitMbps(config_.bandwidth_limit_mbps, bandwidth_limit_mbps);
  S3Client& s3_client = s3ClientForBandwidthLimit(effective_limit);
  auto last_update = std::chrono::steady_clock::now();
  uint64_t last_bytes = 0;
  auto progress_cb = [this, last_update, last_bytes](uint64_t transferred, uint64_t total) mutable {
    (void)total;
    const auto now = std::chrono::steady_clock::now();
    const auto elapsed_ms =
      std::chrono::duration_cast<std::chrono::milliseconds>(now - last_update).count();
    if (elapsed_ms <= 0) {
      return;
    }

    const uint64_t delta = transferred >= last_bytes ? transferred - last_bytes : 0;
    stats_.current_upload_bytes_per_sec =
      static_cast<uint64_t>((delta * 1000ULL) / static_cast<uint64_t>(elapsed_ms));
    last_update = now;
    last_bytes = transferred;
  };

  return uploadSingleFileImpl(
    local_path, s3_key, checksum, default_filesystem, &s3_client, std::move(progress_cb)
  );
}

S3Client& EdgeUploader::s3ClientForBandwidthLimit(double bandwidth_limit_mbps) {
  const auto limit_bytes = bandwidthLimitBytesPerSec(bandwidth_limit_mbps);
  const auto process_limit_bytes = bandwidthLimitBytesPerSec(config_.bandwidth_limit_mbps);
  if (limit_bytes == 0 || limit_bytes == process_limit_bytes) {
    return *s3_client_;
  }

  std::lock_guard<std::mutex> lock(s3_client_mutex_);
  auto it = bandwidth_limited_s3_clients_.find(limit_bytes);
  if (it != bandwidth_limited_s3_clients_.end()) {
    return *it->second;
  }

  S3Config capped_config = config_.s3;
  capped_config.bandwidth_limit_mbps = bandwidth_limit_mbps;
  auto inserted =
    bandwidth_limited_s3_clients_.emplace(limit_bytes, std::make_unique<S3Client>(capped_config));
  return *inserted.first->second;
}

std::string EdgeUploader::constructS3Key(
  const std::string& factory_id, const std::string& device_id, const std::string& task_id,
  const std::string& extension
) {
  return factory_id + "/" + device_id + "/" + currentDateString() + "/" + task_id + "." +
         extension;  // LCOV_EXCL_BR_LINE
}

std::string EdgeUploader::currentDateString() {
  auto now = std::chrono::system_clock::now();
  auto time = std::chrono::system_clock::to_time_t(now);
  std::tm tm{};
#ifdef _WIN32
  gmtime_s(&tm, &time);  // Windows uses reversed argument order
#else
  gmtime_r(&time, &tm);
#endif

  std::ostringstream ss;
  ss << std::put_time(&tm, "%Y-%m-%d");
  return ss.str();
}

void EdgeUploader::onUploadSuccess(const UploadItem& item) {
  // Update state DB
  state_manager_->markUploadedWaitAck(item.mcap_path);

  // Update stats
  stats_.files_completed++;
  stats_.bytes_uploaded += item.file_size_bytes;

  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    last_successful_upload_ = std::chrono::system_clock::now();
  }

  // Invoke callback
  {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    if (callback_) {
      callback_(item.task_id, true, "");
    }
  }
}

void EdgeUploader::onUploadFailure(
  const UploadItem& item, const std::string& error, bool retryable
) {
  // Increment retry count in state DB (reads current count internally)
  state_manager_->incrementRetry(item.mcap_path, error);

  // Read the updated retry count from state DB to ensure consistency
  auto record = state_manager_->get(item.mcap_path);

  // Defensive check: if record is missing, treat as permanent failure
  // This should not happen if enqueue() worked correctly, but handles
  // edge cases like DB corruption during upload
  if (!record) {
    AXON_LOG_ERROR(
      "Upload state record missing for " << item.mcap_path
                                         << " - marking as permanent failure (cannot track retries)"
    );
    stats_.files_failed++;

    if (!config_.failed_uploads_dir.empty()) {
      moveToFailedDir(item.mcap_path, item.json_path);
    }

    std::lock_guard<std::mutex> lock(callback_mutex_);
    if (callback_) {
      callback_(item.task_id, false, "Upload state record missing: " + error);  // LCOV_EXCL_BR_LINE
    }
    return;
  }

  int current_retry_count = record->retry_count;

  // Check if should retry
  if (retryable && retry_handler_->shouldRetry(current_retry_count)) {
    // Re-queue with delay
    UploadItem retry_item = item;
    retry_item.retry_count = current_retry_count;
    const auto delay = retry_handler_->getDelay(current_retry_count);
    retry_item.next_retry_at = std::chrono::steady_clock::now() + delay;
    const auto next_retry_at = formatSystemTimestamp(std::chrono::system_clock::now() + delay);
    state_manager_->markRetryWait(item.mcap_path, next_retry_at, error);
    // Increment pending count BEFORE requeue to avoid race condition
    stats_.files_pending++;
    queue_->requeue_for_retry(std::move(retry_item));
  } else {
    // Mark as permanently failed
    state_manager_->markFailed(item.mcap_path, error);
    stats_.files_failed++;

    // Move to failed directory
    if (!config_.failed_uploads_dir.empty()) {
      moveToFailedDir(item.mcap_path, item.json_path);
    }

    // Invoke callback
    {
      std::lock_guard<std::mutex> lock(callback_mutex_);
      if (callback_) {
        callback_(item.task_id, false, error);
      }
    }
  }
}

void EdgeUploader::cleanupLocalFiles(const std::string& mcap_path, const std::string& json_path) {
  static FileSystemImpl default_filesystem;  // LCOV_EXCL_BR_LINE
  cleanupLocalFilesImpl(mcap_path, json_path, default_filesystem);

  // Remove from state DB
  state_manager_->remove(mcap_path);
}

void EdgeUploader::moveToFailedDir(const std::string& mcap_path, const std::string& json_path) {
  static FileSystemImpl default_filesystem;  // LCOV_EXCL_BR_LINE
  moveToFailedDirImpl(mcap_path, json_path, config_.failed_uploads_dir, default_filesystem);
}

void EdgeUploader::checkBackpressure() {
  uint64_t pending = queue_->pending_bytes();

  if (pending > config_.alert_pending_bytes) {
    AXON_LOG_ERROR(
      "ALERT: Upload queue pending bytes (" << pending << ") exceeds threshold ("
                                            << config_.alert_pending_bytes << ")"
    );
  } else if (pending > config_.warn_pending_bytes) {
    AXON_LOG_WARN(
      "Upload queue pending bytes (" << pending << ") exceeds warning threshold ("
                                     << config_.warn_pending_bytes << ")"
    );
  }
}

}  // namespace uploader
}  // namespace axon
