// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#include "file_scanner.hpp"

#include <openssl/evp.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <utility>

#include "upload_state_manager.hpp"

namespace axon {
namespace transfer {

namespace fs = boost::filesystem;

namespace {

fs::path sidecar_path_for(const fs::path& mcap_path, const std::string& extension) {
  return mcap_path.parent_path() / (mcap_path.stem().string() + extension);
}

fs::path marker_path_for(const fs::path& mcap_path, const ScannerConfig& config) {
  return fs::path(mcap_path.string() + config.completion_marker_suffix);
}

bool exists_regular(const fs::path& path) {
  return fs::exists(path) && fs::is_regular_file(path);
}

bool is_old_enough(const fs::path& path, std::chrono::milliseconds min_age) {
  if (min_age.count() <= 0) {
    return true;
  }

  const std::time_t modified_time = fs::last_write_time(path);
  const auto modified_at = std::chrono::system_clock::from_time_t(modified_time);
  return std::chrono::system_clock::now() - modified_at >= min_age;
}

bool completion_sentinel_ready(
  const fs::path& mcap_path, const fs::path& sentinel_path, std::chrono::milliseconds min_age
) {
  if (!exists_regular(sentinel_path) || !is_old_enough(sentinel_path, min_age)) {
    return false;
  }

  return fs::last_write_time(sentinel_path) >= fs::last_write_time(mcap_path);
}

bool is_blocked_by_upload_state(
  const axon::uploader::UploadRecord& record, bool allow_finished_source_records
) {
  if (allow_finished_source_records && (record.status == axon::uploader::UploadStatus::COMPLETED ||
                                        record.status == axon::uploader::UploadStatus::SKIPPED)) {
    return false;
  }

  switch (record.status) {
    case axon::uploader::UploadStatus::PENDING:
    case axon::uploader::UploadStatus::ACTIVE:
    case axon::uploader::UploadStatus::RETRY_WAIT:
    case axon::uploader::UploadStatus::UPLOADED_WAIT_ACK:
    case axon::uploader::UploadStatus::COMPLETED:
    case axon::uploader::UploadStatus::SKIPPED:
    case axon::uploader::UploadStatus::FAILED:
      return true;
  }
  return true;
}

std::string sha256_file(const fs::path& path) {
  std::ifstream input(path.string(), std::ios::binary);
  if (!input) {
    return "";
  }

  EVP_MD_CTX* context = EVP_MD_CTX_new();
  if (!context) {
    return "";
  }

  std::string checksum;
  if (EVP_DigestInit_ex(context, EVP_sha256(), nullptr) == 1) {
    std::array<char, 64 * 1024> buffer{};
    while (input.good()) {
      input.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
      const std::streamsize read_count = input.gcount();
      if (read_count > 0 &&
          EVP_DigestUpdate(context, buffer.data(), static_cast<size_t>(read_count)) != 1) {
        EVP_MD_CTX_free(context);
        return "";
      }
    }

    std::array<unsigned char, EVP_MAX_MD_SIZE> digest{};
    unsigned int digest_len = 0;
    if (!input.bad() && EVP_DigestFinal_ex(context, digest.data(), &digest_len) == 1) {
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

std::optional<FileGroup> build_file_group(
  const ScannerConfig& config,
  const std::shared_ptr<axon::uploader::UploadStateManager>& state_manager,
  const fs::path& mcap_path, bool require_completion, bool allow_finished_source_records
) {
  if (!exists_regular(mcap_path)) {
    return std::nullopt;
  }

  const fs::path json_path = sidecar_path_for(mcap_path, ".json");
  const fs::path marker_path = marker_path_for(mcap_path, config);
  const fs::path& sentinel_path = config.require_json_sidecar ? json_path : marker_path;
  const bool completion_ready =
    completion_sentinel_ready(mcap_path, sentinel_path, config.min_ready_age_ms);
  if (require_completion && !completion_ready) {
    return std::nullopt;
  }

  if (!is_old_enough(mcap_path, config.min_ready_age_ms)) {
    return std::nullopt;
  }

  auto record = state_manager->getBySourcePath(mcap_path.string());
  if (record && is_blocked_by_upload_state(*record, allow_finished_source_records)) {
    return std::nullopt;
  }

  const std::string checksum = sha256_file(mcap_path);
  if (checksum.empty()) {
    return std::nullopt;
  }

  FileGroup group;
  group.mcap_path = mcap_path;
  group.json_path = config.require_json_sidecar && completion_ready ? json_path : fs::path();
  group.completion_marker_path =
    !config.require_json_sidecar && completion_ready ? marker_path : fs::path();
  group.task_id = mcap_path.stem().string();
  group.mcap_size_bytes = fs::file_size(mcap_path);
  group.checksum_sha256 = checksum;
  group.completion_ready = completion_ready;
  return group;
}

}  // namespace

FileScanner::FileScanner(
  const ScannerConfig& config, std::shared_ptr<axon::uploader::UploadStateManager> state_manager
)
    : config_(config)
    , state_manager_(std::move(state_manager)) {}

std::optional<FileGroup> FileScanner::find(const std::string& task_id) const {
  fs::path data_dir(config_.data_dir);
  fs::path mcap_path = data_dir / (task_id + ".mcap");
  return build_file_group(config_, state_manager_, mcap_path, true, false);
}

std::vector<FileGroup> FileScanner::scan_all() const {
  std::vector<FileGroup> results;

  fs::path data_dir(config_.data_dir);
  if (!fs::exists(data_dir) || !fs::is_directory(data_dir)) {
    return results;
  }

  for (const auto& entry : fs::recursive_directory_iterator(data_dir)) {
    if (!fs::is_regular_file(entry)) {
      continue;
    }

    if (entry.path().extension() != ".mcap") {
      continue;
    }

    auto group = build_file_group(config_, state_manager_, entry.path(), true, false);
    if (group) {
      results.push_back(std::move(*group));
    }
  }

  std::sort(results.begin(), results.end(), [](const FileGroup& a, const FileGroup& b) {
    return fs::last_write_time(a.mcap_path) < fs::last_write_time(b.mcap_path);
  });

  return results;
}

std::optional<FileGroup> FileScanner::find_candidate(
  const std::string& task_id, bool allow_finished_source_records
) const {
  fs::path data_dir(config_.data_dir);
  fs::path mcap_path = data_dir / (task_id + ".mcap");
  return build_file_group(config_, state_manager_, mcap_path, false, allow_finished_source_records);
}

std::vector<FileGroup> FileScanner::scan_all_candidates(bool allow_finished_source_records) const {
  std::vector<FileGroup> results;

  fs::path data_dir(config_.data_dir);
  if (!fs::exists(data_dir) || !fs::is_directory(data_dir)) {
    return results;
  }

  for (const auto& entry : fs::recursive_directory_iterator(data_dir)) {
    if (!fs::is_regular_file(entry) || entry.path().extension() != ".mcap") {
      continue;
    }

    auto group =
      build_file_group(config_, state_manager_, entry.path(), false, allow_finished_source_records);
    if (group) {
      results.push_back(std::move(*group));
    }
  }

  std::sort(results.begin(), results.end(), [](const FileGroup& a, const FileGroup& b) {
    return fs::last_write_time(a.mcap_path) < fs::last_write_time(b.mcap_path);
  });

  return results;
}

}  // namespace transfer
}  // namespace axon
