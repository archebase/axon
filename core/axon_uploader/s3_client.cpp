// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#include "s3_client.hpp"

#include <aws/core/Aws.h>
#include <aws/core/auth/AWSCredentials.h>
#include <aws/core/client/DefaultRetryStrategy.h>
#include <aws/core/utils/DateTime.h>
#include <aws/core/utils/memory/stl/AWSStringStream.h>
#include <aws/core/utils/ratelimiter/DefaultRateLimiter.h>
#include <aws/core/utils/threading/Executor.h>
#include <aws/s3/S3Client.h>
#include <aws/s3/S3Errors.h>
#include <aws/s3/model/HeadObjectRequest.h>
#include <aws/transfer/TransferHandle.h>
#include <aws/transfer/TransferManager.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <mutex>
#include <thread>

#include "retry_handler.hpp"
#include "uploader_impl.hpp"

// Logging infrastructure (optional - only if axon_logging is linked)
#ifdef AXON_HAS_LOGGING
#define AXON_LOG_COMPONENT "s3_client"
#include <axon_log_macros.hpp>
#else
// Fallback to stderr when logging is not available
#define AXON_LOG_DEBUG(msg) \
  do { \
  } while (0)
#define AXON_LOG_INFO(msg) \
  do { \
  } while (0)
#define AXON_LOG_WARN(msg) std::cerr << "[WARN] " << msg << std::endl
#define AXON_LOG_ERROR(msg) std::cerr << "[ERROR] " << msg << std::endl
#endif

namespace axon {
namespace uploader {

namespace {

int64_t bandwidthLimitBytesPerSec(double bandwidth_limit_mbps) {
  if (!std::isfinite(bandwidth_limit_mbps) || bandwidth_limit_mbps <= 0.0) {
    return 0;
  }

  constexpr double BYTES_PER_NETWORK_MEGABIT = 1000.0 * 1000.0 / 8.0;
  const double bytes_per_sec = bandwidth_limit_mbps * BYTES_PER_NETWORK_MEGABIT;
  if (bytes_per_sec >= static_cast<double>(std::numeric_limits<int64_t>::max())) {
    return std::numeric_limits<int64_t>::max();
  }

  const auto rounded = static_cast<int64_t>(bytes_per_sec + 0.5);
  return rounded <= 0 ? 1 : rounded;
}

}  // namespace

// =============================================================================
// AWS SDK Lifecycle Management
// =============================================================================
// The AWS SDK requires InitAPI/ShutdownAPI to be called exactly once per process.
// We use a reference-counted singleton to manage this lifecycle.
// =============================================================================

class AwsSdkManager {
public:
  static AwsSdkManager& instance() {
    static AwsSdkManager instance;  // LCOV_EXCL_BR_LINE
    return instance;
  }

  void addRef() {
    std::lock_guard<std::mutex> lock(mutex_);
    // Initialize SDK if not already initialized (or if it was shut down)
    // The mutex ensures thread safety - no need for std::call_once
    if (!initialized_) {
      Aws::SDKOptions options;
      // Disable logging by default - can be enabled for debugging
      options.loggingOptions.logLevel = Aws::Utils::Logging::LogLevel::Off;
      Aws::InitAPI(options);
      options_ = options;
      initialized_ = true;
    }
    ++ref_count_;
  }

  void release() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (ref_count_ > 0) {
      --ref_count_;
      if (ref_count_ == 0 && initialized_) {
        Aws::ShutdownAPI(options_);
        initialized_ = false;
      }
    }
  }

private:
  AwsSdkManager() = default;
  ~AwsSdkManager() = default;

  std::mutex mutex_;
  bool initialized_ = false;
  int ref_count_ = 0;
  Aws::SDKOptions options_;
};

// =============================================================================
// S3Client Implementation
// =============================================================================

class S3Client::Impl {
public:
  S3Config config;
  std::shared_ptr<Aws::S3::S3Client> client;
  std::shared_ptr<Aws::Utils::Threading::PooledThreadExecutor> executor;
  std::shared_ptr<Aws::Transfer::TransferManager> transfer_manager;

  Impl() {
    AwsSdkManager::instance().addRef();
  }

  ~Impl() {
    // IMPORTANT: All AWS SDK objects must be destroyed BEFORE calling release(),
    // which may invoke Aws::ShutdownAPI() when the reference count reaches zero.
    // Using SDK objects after ShutdownAPI() causes undefined behavior/crashes.
    //
    // Destruction order matters:
    // 1. TransferManager (uses S3Client and Executor)
    // 2. S3Client (uses SDK internals)
    // 3. Executor (manages threads)
    // 4. Release SDK reference (may shut down SDK)
    // LCOV_EXCL_BR_START - Smart pointer operations generate exception-safety branches
    // that are standard library implementation details
    transfer_manager.reset();
    client.reset();
    executor.reset();
    // LCOV_EXCL_BR_STOP
    AwsSdkManager::instance().release();
  }

  void initClient() {
    Aws::Client::ClientConfiguration client_config;  // LCOV_EXCL_BR_LINE

    // Set region
    client_config.region = config.region;

    // Set custom endpoint for S3-compatible storage (MinIO, etc.)
    // The endpoint should NOT include the bucket name
    if (!config.endpoint_url.empty()) {
      // Remove trailing slash if present
      // LCOV_EXCL_BR_START - exception safety branches for string movement and modification
      std::string endpoint = config.endpoint_url;
      if (!endpoint.empty() && endpoint.back() == '/') {
        endpoint.pop_back();
      }
      client_config.endpointOverride = endpoint;
      // LCOV_EXCL_BR_STOP
    }

    // Configure SSL
    client_config.verifySSL = config.verify_ssl;
    if (config.use_ssl) {
      client_config.scheme = Aws::Http::Scheme::HTTPS;
    } else {
      client_config.scheme = Aws::Http::Scheme::HTTP;
    }

    // Set timeouts
    client_config.connectTimeoutMs = config.connect_timeout_ms;
    client_config.requestTimeoutMs = config.request_timeout_ms;

    // Configure retry strategy
    // This controls AWS SDK's internal retries (separate from EdgeUploader's retry logic)
    // LCOV_EXCL_BR_START - Smart pointer operations generate exception-safety branches
    // that are standard library implementation details
    client_config.retryStrategy =
      std::make_shared<Aws::Client::DefaultRetryStrategy>(config.max_sdk_retries);
    // LCOV_EXCL_BR_STOP

    const auto bandwidth_limit_bytes_per_sec =
      bandwidthLimitBytesPerSec(config.bandwidth_limit_mbps);
    if (bandwidth_limit_bytes_per_sec > 0) {
      client_config.writeRateLimiter =
        std::make_shared<Aws::Utils::RateLimits::DefaultRateLimiter<>>(
          bandwidth_limit_bytes_per_sec
        );
    }

    // Create credentials
    Aws::Auth::AWSCredentials credentials(
      config.access_key, config.secret_key
    );  // LCOV_EXCL_BR_LINE

    // Configure addressing style for S3 vs S3-compatible storage (MinIO, etc.)
    // The S3Client constructor's 4th parameter is 'useVirtualAddressing':
    // - true  = virtual-hosted style (bucket.s3.amazonaws.com/key) - default for AWS S3
    // - false = path style (s3.amazonaws.com/bucket/key) - required for MinIO
    //
    // For custom endpoints (MinIO), we need path-style, so useVirtualAddressing = false
    // For AWS S3 (no custom endpoint), we use virtual-hosted, so useVirtualAddressing = true
    bool use_virtual_addressing = config.endpoint_url.empty();

    // Create S3 client
    // LCOV_EXCL_BR_START - Smart pointer operations generate exception-safety branches
    // that are standard library implementation details
    client = std::make_shared<Aws::S3::S3Client>(
      credentials,
      client_config,
      Aws::Client::AWSAuthV4Signer::PayloadSigningPolicy::Never,
      use_virtual_addressing  // false for MinIO (path style), true for AWS S3 (virtual hosted)
    );
    // LCOV_EXCL_BR_STOP

    // Create thread pool executor for TransferManager
    // LCOV_EXCL_BR_START - Smart pointer operations generate exception-safety branches
    // that are standard library implementation details
    executor = Aws::MakeShared<Aws::Utils::Threading::PooledThreadExecutor>(
      "S3Executor", config.executor_thread_count
    );
    // LCOV_EXCL_BR_STOP

    // Configure TransferManager for multipart uploads
    Aws::Transfer::TransferManagerConfiguration transfer_config(
      executor.get()
    );  // LCOV_EXCL_BR_LINE
    transfer_config.s3Client = client;

    // Enforce S3 part size constraints (5MB minimum, 5GB maximum)
    constexpr uint64_t MIN_PART_SIZE = 5 * 1024 * 1024;            // 5MB
    constexpr uint64_t MAX_PART_SIZE = 5ULL * 1024 * 1024 * 1024;  // 5GB
    uint64_t validated_part_size = config.part_size;
    if (validated_part_size < MIN_PART_SIZE) {
      AXON_LOG_WARN(
        "part_size " << config.part_size << " is below S3 minimum (5MB), using 5MB"
      );  // LCOV_EXCL_BR_LINE
      validated_part_size = MIN_PART_SIZE;
    } else if (validated_part_size > MAX_PART_SIZE) {
      AXON_LOG_WARN(
        "part_size " << config.part_size << " exceeds S3 maximum (5GB), using 5GB"
      );  // LCOV_EXCL_BR_LINE
      validated_part_size = MAX_PART_SIZE;
    }
    transfer_config.bufferSize = validated_part_size;
    // TransferManager will automatically use multipart upload for files > 5MB

    // LCOV_EXCL_BR_START - Smart pointer operations generate exception-safety branches
    // that are standard library implementation details
    transfer_manager = Aws::Transfer::TransferManager::Create(transfer_config);
    // LCOV_EXCL_BR_STOP
  }
};

S3Client::S3Client(const S3Config& config)
    : impl_(std::make_unique<Impl>())  // LCOV_EXCL_BR_LINE
{
  impl_->config = config;  // LCOV_EXCL_BR_LINE
  // Load credentials from environment if not provided
  if (impl_->config.access_key.empty()) {
    if (const char* key = std::getenv("AWS_ACCESS_KEY_ID")) {  // LCOV_EXCL_BR_LINE
      impl_->config.access_key = key;                          // LCOV_EXCL_BR_LINE
    }
  }
  if (impl_->config.secret_key.empty()) {
    if (const char* key = std::getenv("AWS_SECRET_ACCESS_KEY")) {  // LCOV_EXCL_BR_LINE
      impl_->config.secret_key = key;                              // LCOV_EXCL_BR_LINE
    }
  }

  impl_->initClient();
}

S3Client::~S3Client() = default;

// Convert AWS TransferStatus to error code string
// Extracted for testability - see test_s3_client.cpp
std::string transferStatusToErrorCode(int status) {
  using namespace Aws::Transfer;
  switch (static_cast<TransferStatus>(status)) {
    case TransferStatus::CANCELED:
      return "TransferCanceled";
    case TransferStatus::FAILED:
      return "TransferFailed";
    case TransferStatus::ABORTED:
      return "TransferAborted";
    case TransferStatus::NOT_STARTED:
      return "TransferNotStarted";
    case TransferStatus::IN_PROGRESS:
      return "TransferInProgress";
    default:
      return "TransferError";
  }
}

// Internal implementation with dependency injection
// Exposed for testing via s3_client_test_helpers.hpp
uint64_t getFileSizeForUploadImpl(
  const std::string& local_path, IFileStreamFactory& stream_factory
) {
  // LCOV_EXCL_BR_START - Smart pointer operations generate exception-safety branches
  // that are standard library implementation details
  auto file = stream_factory.create_file_stream(local_path, std::ios::binary | std::ios::ate);
  if (!file) {
    return 0;  // Indicates failure
  }
  // LCOV_EXCL_BR_STOP
  std::streampos pos = file->tellg();
  // Check for tellg() error: -1 indicates failure
  // Also check stream state for robustness
  if (pos == std::streampos(-1) || !file->good()) {
    return 0;  // Indicates failure
  }
  uint64_t file_size = static_cast<uint64_t>(pos);
  return file_size;
}

UploadResult S3Client::uploadFile(
  const std::string& local_path, const std::string& s3_key,
  const std::map<std::string, std::string>& metadata, ProgressCallback progress_cb
) {
  // Check file exists and get size
  static FileStreamFactoryImpl default_stream_factory;  // LCOV_EXCL_BR_LINE
  uint64_t file_size = getFileSizeForUploadImpl(local_path, default_stream_factory);
  if (file_size == 0) {
    // Check if file actually exists (might be empty file or open failure)
    // For testing with mocks, we need to handle the case where stream_factory returns nullptr
    // In production, we fall back to direct ifstream check
    std::ifstream test_file(local_path, std::ios::binary | std::ios::ate);
    if (!test_file) {
      return UploadResult::Failure(
        "Cannot open local file: " + local_path, "FileNotFound", false
      );  // LCOV_EXCL_BR_LINE
    }
    // File exists - get size (might be 0 for empty file)
    std::streampos pos = test_file.tellg();
    // Check for tellg() error: -1 indicates failure
    if (pos == std::streampos(-1) || !test_file.good()) {
      return UploadResult::Failure(
        "Cannot determine file size: " + local_path, "FileSizeError", false
      );  // LCOV_EXCL_BR_LINE
    }
    file_size = static_cast<uint64_t>(pos);
    test_file.close();
  }

  // Determine content type based on file extension
  std::string content_type = "application/octet-stream";
  if (s3_key.size() >= 5 && s3_key.substr(s3_key.size() - 5) == ".json") {
    content_type = "application/json";
  }

  // Convert metadata to AWS format
  // LCOV_EXCL_BR_START - String map operations generate exception-safety branches
  Aws::Map<Aws::String, Aws::String> aws_metadata;
  for (const auto& [key, value] : metadata) {
    aws_metadata[key] = value;
  }
  // LCOV_EXCL_BR_STOP

  // Create upload handle using TransferManager
  // TransferManager automatically uses multipart upload for files > 5MB
  // and handles retries, chunking, and concurrent part uploads
  // LCOV_EXCL_BR_START - Smart pointer operations generate exception-safety branches
  // that are standard library implementation details
  auto upload_handle = impl_->transfer_manager->UploadFile(
    local_path.c_str(),
    impl_->config.bucket.c_str(),
    s3_key.c_str(),
    content_type.c_str(),
    aws_metadata
  );
  // LCOV_EXCL_BR_STOP

  // Wait for upload to complete with optional progress polling
  // Note: TransferManager's progress callbacks are global (set on configuration),
  // not per-upload. For per-upload progress, we poll the handle's state.
  if (progress_cb) {
    // Poll progress while upload is in progress
    constexpr auto poll_interval = std::chrono::milliseconds(100);
    while (upload_handle->GetStatus() == Aws::Transfer::TransferStatus::IN_PROGRESS ||
           upload_handle->GetStatus() == Aws::Transfer::TransferStatus::NOT_STARTED) {
      uint64_t transferred = upload_handle->GetBytesTransferred();
      progress_cb(transferred, file_size);
      std::this_thread::sleep_for(poll_interval);
    }
    // Final progress update
    progress_cb(upload_handle->GetBytesTransferred(), file_size);
  } else {
    upload_handle->WaitUntilFinished();
  }

  // Check result
  auto status = upload_handle->GetStatus();

  if (status == Aws::Transfer::TransferStatus::COMPLETED) {
    // Get multipart upload ID as ETag equivalent for multipart uploads
    // For single-part uploads, this will be the actual ETag
    std::string etag;

    // For multipart uploads, the ETag is a composite; we need to fetch it from S3
    // TransferHandle doesn't expose the final ETag, so we retrieve it via HeadObject
    auto meta = getObjectMetadata(s3_key);
    auto it = meta.find("etag");
    if (it != meta.end()) {
      etag = it->second;
    }

    AXON_LOG_DEBUG("S3 upload succeeded: " << s3_key << " (size: " << file_size << " bytes)");
    return UploadResult::Success(etag, "");
  } else {
    // Handle failure
    auto error = upload_handle->GetLastError();
    std::string error_code = error.GetExceptionName();
    if (error_code.empty()) {
      error_code = transferStatusToErrorCode(static_cast<int>(status));
    }
    std::string error_msg = error.GetMessage();
    if (error_msg.empty()) {
      // LCOV_EXCL_BR_START - String concatenation
      error_msg = "Transfer failed with status: " + std::to_string(static_cast<int>(status));
      // LCOV_EXCL_BR_STOP
    }
    bool retryable = isRetryableError(error_code) || error.ShouldRetry();

    AXON_LOG_ERROR(
      "S3 upload failed: " << s3_key << " - " << error_msg << " (code: " << error_code
                           << ", retryable: " << (retryable ? "yes" : "no") << ")"
    );
    return UploadResult::Failure(error_msg, error_code, retryable);
  }
}

bool S3Client::objectExists(const std::string& s3_key) {
  Aws::S3::Model::HeadObjectRequest request;
  request.SetBucket(impl_->config.bucket);
  request.SetKey(s3_key);

  auto outcome = impl_->client->HeadObject(request);
  return outcome.IsSuccess();
}

std::map<std::string, std::string> S3Client::getObjectMetadata(const std::string& s3_key) {
  Aws::S3::Model::HeadObjectRequest request;
  request.SetBucket(impl_->config.bucket);
  request.SetKey(s3_key);

  auto outcome = impl_->client->HeadObject(request);

  std::map<std::string, std::string> result;
  if (outcome.IsSuccess()) {
    const auto& head_result = outcome.GetResult();

    // Get ETag (remove quotes if present)
    // LCOV_EXCL_BR_START - String operations and map insertions generate exception-safety branches
    std::string etag = head_result.GetETag();
    if (etag.size() >= 2 && etag.front() == '"' && etag.back() == '"') {
      etag = etag.substr(1, etag.size() - 2);
    }
    result["etag"] = etag;

    // Get size
    result["size"] = std::to_string(head_result.GetContentLength());

    // Get last modified
    result["last_modified"] =
      head_result.GetLastModified().ToGmtString(Aws::Utils::DateFormat::ISO_8601);

    // Get version ID
    result["version_id"] = head_result.GetVersionId();

    // Copy user metadata
    for (const auto& [key, value] : head_result.GetMetadata()) {
      result[key] = value;
    }
    // LCOV_EXCL_BR_STOP
  }
  return result;
}

bool S3Client::verifyUpload(const std::string& s3_key, const std::string& expected_checksum) {
  auto metadata = getObjectMetadata(s3_key);

  // Look for checksum in user metadata
  // AWS SDK returns metadata keys in lowercase
  auto it = metadata.find("checksum-sha256");
  if (it == metadata.end()) {
    // Try with different case variations
    it = metadata.find("Checksum-Sha256");
  }
  if (it == metadata.end()) {
    it = metadata.find("x-amz-meta-checksum-sha256");
  }

  if (it == metadata.end()) {
    return false;  // Checksum not found in metadata
  }

  return it->second == expected_checksum;
}

bool S3Client::isRetryableError(const std::string& error_code) {
  // Delegate to RetryHandler for single source of truth on retryable errors
  return RetryHandler::isRetryableError(error_code);
}

const std::string& S3Client::bucket() const {
  return impl_->config.bucket;
}

const std::string& S3Client::endpoint() const {
  return impl_->config.endpoint_url;
}

}  // namespace uploader
}  // namespace axon
