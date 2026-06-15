// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#include <boost/asio.hpp>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>

#include "edge_uploader.hpp"
#include "file_scanner.hpp"
#include "mcap_writer_wrapper.hpp"
#include "upload_coordinator.hpp"
#include "upload_state_manager.hpp"
#include "ws_client.hpp"

namespace fs = std::filesystem;

namespace axon {
namespace transfer {
namespace {

class UploadCoordinatorTest : public ::testing::Test {
protected:
  void SetUp() override {
    test_dir_ = fs::temp_directory_path() /
                ("axon_transfer_coordinator_test_" +
                 std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    data_dir_ = test_dir_ / "data";
    staging_dir_ = test_dir_ / "staging";
    fs::create_directories(data_dir_);
    fs::create_directories(staging_dir_);
  }

  void TearDown() override {
    uploader_.reset();
    state_manager_.reset();
    std::error_code ec;
    fs::remove_all(test_dir_, ec);
  }

  TransferConfig base_config() const {
    TransferConfig config;
    config.device_id = "device";
    config.factory_id = "factory";
    config.scanner.data_dir = data_dir_.string();
    config.scanner.require_json_sidecar = true;
    config.uploader.state_db_path = (test_dir_ / "state.db").string();
    config.uploader.failed_uploads_dir = (test_dir_ / "failed").string();
    config.uploader.policy.staging_dir = staging_dir_.string();
    return config;
  }

  void create_recording(
    const std::string& task_id, bool write_sidecar = true, int extra_odom_messages = 0,
    bool include_writer_health = false
  ) {
    const auto mcap_path = data_dir_ / (task_id + ".mcap");
    axon::mcap_wrapper::McapWriterWrapper writer;
    axon::mcap_wrapper::McapWriterOptions options;
    options.compression = axon::mcap_wrapper::Compression::None;
    ASSERT_TRUE(writer.open(mcap_path.string(), options)) << writer.get_last_error();

    const auto odom_schema =
      writer.register_schema("nav_msgs/msg/Odometry", "ros2msg", "string child_frame_id");
    const auto image_schema =
      writer.register_schema("sensor_msgs/msg/Image", "ros2msg", "uint32 height");
    ASSERT_NE(odom_schema, 0);
    ASSERT_NE(image_schema, 0);

    const auto odom_channel = writer.register_channel("/odom", "cdr", odom_schema);
    const auto image_channel = writer.register_channel("/camera/image", "cdr", image_schema);
    ASSERT_NE(odom_channel, 0);
    ASSERT_NE(image_channel, 0);

    const std::string payload = "x";
    ASSERT_TRUE(writer.write(odom_channel, 1, 1, payload.data(), payload.size()));
    ASSERT_TRUE(writer.write(image_channel, 2, 2, payload.data(), payload.size()));
    for (int i = 0; i < extra_odom_messages; ++i) {
      const auto timestamp = static_cast<uint64_t>(3 + i);
      ASSERT_TRUE(writer.write(odom_channel, timestamp, timestamp, payload.data(), payload.size()));
    }
    writer.close();

    if (write_sidecar) {
      nlohmann::json sidecar = {
        {"mcap_file", task_id + ".mcap"},
        {"task", {{"task_id", task_id}}},
        {"recording",
         {{"topics_recorded", nlohmann::json::array({"/odom", "/camera/image"})},
          {"message_count", 2},
          {"file_size_bytes", fs::file_size(mcap_path)},
          {"checksum_sha256", "raw-checksum"}}},
        {"topics_summary",
         nlohmann::json::array(
           {{{"topic", "/odom"},
             {"message_type", "nav_msgs/msg/Odometry"},
             {"message_count", 1},
             {"frequency_hz", 0.0}},
            {{"topic", "/camera/image"},
             {"message_type", "sensor_msgs/msg/Image"},
             {"message_count", 1},
             {"frequency_hz", 0.0}}}
         )}
      };
      if (include_writer_health) {
        sidecar["writer_health"] = {
          {"state", "critical"},
          {"writer_stall_state", "critical"},
          {"writer_stall_suspected", true},
          {"writer_partial_failures", 2},
          {"writer_queue_overflows", 1},
          {"error", "writer_partial_failures=2"}
        };
      }
      std::ofstream(data_dir_ / (task_id + ".json")) << sidecar.dump(2);
    }
  }

  void make_uploader(const TransferConfig& config) {
    state_manager_ =
      std::make_shared<axon::uploader::UploadStateManager>(config.uploader.state_db_path);

    axon::uploader::UploaderConfig uploader_config;
    uploader_config.state_db_path = config.uploader.state_db_path;
    uploader_config.failed_uploads_dir = config.uploader.failed_uploads_dir;
    uploader_config.delete_after_upload = config.uploader.delete_after_upload;
    uploader_config.num_workers = 1;
    uploader_ = std::make_shared<axon::uploader::EdgeUploader>(uploader_config);
  }

  std::unique_ptr<UploadCoordinator> make_coordinator(const TransferConfig& config) {
    make_uploader(config);
    scanner_ = std::make_unique<FileScanner>(config.scanner, state_manager_);

    WsConfig ws_config;
    ws_config.url = "ws://127.0.0.1:1/transfer";
    ws_client_ = std::make_unique<WsClient>(ioc_, ws_config);

    return std::make_unique<UploadCoordinator>(
      config, *ws_client_, *scanner_, uploader_, state_manager_, ioc_
    );
  }

  fs::path test_dir_;
  fs::path data_dir_;
  fs::path staging_dir_;
  boost::asio::io_context ioc_;
  std::shared_ptr<axon::uploader::UploadStateManager> state_manager_;
  std::shared_ptr<axon::uploader::EdgeUploader> uploader_;
  std::unique_ptr<FileScanner> scanner_;
  std::unique_ptr<WsClient> ws_client_;
};

UploadPolicyConfig single_topic_policy(
  bool dry_run, const std::string& rule_name, const std::string& topic, int priority = 10
) {
  UploadPolicyConfig policy;
  policy.enabled = true;
  policy.dry_run = dry_run;
  PolicyRuleConfig rule;
  rule.name = rule_name;
  rule.priority = priority;
  rule.topics.include_exact = {topic};
  policy.rules.push_back(rule);
  return policy;
}

UploadPolicyConfig odom_policy(bool dry_run) {
  return single_topic_policy(dry_run, "navigation-core", "/odom");
}

}  // namespace

TEST_F(UploadCoordinatorTest, DryRunKeepsRawUploadAndWritesPolicyMetadata) {
  create_recording("task_dry_run");
  auto config = base_config();
  config.uploader.policy = odom_policy(true);
  config.uploader.policy.staging_dir = staging_dir_.string();
  config.uploader.policy.rules[0].bandwidth_limit_mbps = 3.5;

  auto coordinator = make_coordinator(config);
  coordinator->on_upload_request("task_dry_run");

  const auto raw_path = (data_dir_ / "task_dry_run.mcap").string();
  auto record = state_manager_->get(raw_path);
  ASSERT_TRUE(record.has_value());
  EXPECT_EQ(record->status, axon::uploader::UploadStatus::PENDING);
  EXPECT_EQ(record->file_path, raw_path);
  EXPECT_FALSE(record->json_path.empty());
  EXPECT_EQ(record->artifact_type, "raw_mcap");
  EXPECT_EQ(record->source_path, raw_path);
  EXPECT_EQ(record->artifact_path, raw_path);
  EXPECT_TRUE(record->policy_dry_run);
  EXPECT_EQ(record->generation_status, "dry_run");
  EXPECT_EQ(record->actual_topics_json, R"(["/odom"])");
  EXPECT_EQ(record->priority, 10);
  EXPECT_DOUBLE_EQ(record->bandwidth_limit_mbps, 3.5);
}

TEST_F(UploadCoordinatorTest, NonDryRunUploadsFilteredArtifactAndBlocksSourceRescan) {
  create_recording("task_filtered", true, 0, true);
  auto config = base_config();
  config.uploader.policy = odom_policy(false);
  config.uploader.policy.staging_dir = staging_dir_.string();
  config.uploader.policy.rules[0].bandwidth_limit_mbps = 5.5;

  auto coordinator = make_coordinator(config);
  coordinator->on_upload_request("task_filtered");

  const auto raw_path = (data_dir_ / "task_filtered.mcap").string();
  auto record = state_manager_->getBySourcePath(raw_path);
  ASSERT_TRUE(record.has_value());
  EXPECT_EQ(record->status, axon::uploader::UploadStatus::PENDING);
  EXPECT_NE(record->file_path, raw_path);
  EXPECT_TRUE(fs::exists(record->file_path));
  EXPECT_FALSE(record->json_path.empty());
  EXPECT_TRUE(fs::exists(record->json_path));
  EXPECT_EQ(record->artifact_type, "filtered_mcap");
  EXPECT_EQ(record->source_path, raw_path);
  EXPECT_EQ(record->artifact_path, record->file_path);
  EXPECT_FALSE(record->policy_dry_run);
  EXPECT_EQ(record->generation_status, "generated");
  EXPECT_EQ(record->actual_topics_json, R"(["/odom"])");
  EXPECT_EQ(record->priority, 10);
  EXPECT_DOUBLE_EQ(record->bandwidth_limit_mbps, 5.5);

  std::ifstream sidecar_input(record->json_path);
  ASSERT_TRUE(sidecar_input.good());
  const auto sidecar = nlohmann::json::parse(sidecar_input, nullptr, false);
  ASSERT_FALSE(sidecar.is_discarded());
  EXPECT_EQ(sidecar["mcap_file"], "task_filtered.mcap");
  EXPECT_EQ(sidecar["recording"]["topics_recorded"], nlohmann::json::array({"/odom"}));
  EXPECT_EQ(sidecar["recording"]["message_count"], 1);
  EXPECT_EQ(sidecar["recording"]["file_size_bytes"], record->file_size_bytes);
  EXPECT_EQ(sidecar["recording"]["checksum_sha256"], record->checksum_sha256);
  ASSERT_EQ(sidecar["topics_summary"].size(), 1);
  EXPECT_EQ(sidecar["topics_summary"][0]["topic"], "/odom");
  EXPECT_EQ(sidecar["upload_policy"]["artifact_type"], "filtered_mcap");
  EXPECT_EQ(sidecar["upload_policy"]["source_mcap_file"], "task_filtered.mcap");
  EXPECT_EQ(sidecar["upload_policy"]["filter_hash"], record->filter_hash);
  EXPECT_EQ(sidecar["upload_policy"]["rule_name"], "navigation-core");
  EXPECT_DOUBLE_EQ(sidecar["upload_policy"]["bandwidth_limit_mbps"].get<double>(), 5.5);
  EXPECT_EQ(sidecar["upload_policy"]["actual_topics"], nlohmann::json::array({"/odom"}));
  EXPECT_EQ(sidecar["upload_policy"]["messages_written"], 1);
  ASSERT_TRUE(sidecar.contains("writer_health"));
  EXPECT_EQ(sidecar["writer_health"]["state"], "critical");
  EXPECT_EQ(sidecar["writer_health"]["writer_partial_failures"], 2);
  EXPECT_EQ(sidecar["writer_health"]["writer_queue_overflows"], 1);
  EXPECT_EQ(sidecar["writer_health"]["error"], "writer_partial_failures=2");

  EXPECT_FALSE(scanner_->find("task_filtered").has_value());
}

TEST_F(UploadCoordinatorTest, ReusesExistingFilteredArtifactWhenPolicyAndSourceChecksumMatch) {
  create_recording("task_reuse");
  auto config = base_config();
  config.uploader.policy = odom_policy(false);
  config.uploader.policy.staging_dir = staging_dir_.string();

  auto coordinator = make_coordinator(config);
  coordinator->on_upload_request("task_reuse");

  const auto raw_path = (data_dir_ / "task_reuse.mcap").string();
  auto first_record = state_manager_->getBySourcePath(raw_path);
  ASSERT_TRUE(first_record.has_value());
  const auto artifact_path = first_record->file_path;
  const auto sidecar_path = first_record->json_path;
  ASSERT_TRUE(fs::exists(artifact_path));
  ASSERT_TRUE(fs::exists(sidecar_path));

  const auto old_time = fs::file_time_type::clock::now() - std::chrono::hours(2);
  fs::last_write_time(artifact_path, old_time);
  const auto expected_retry_mtime = fs::last_write_time(artifact_path);
  ASSERT_TRUE(
    state_manager_->markRetryWait(artifact_path, "2026-03-02T12:30:00Z", "temporary network error")
  );

  coordinator->on_upload_request("task_reuse");

  auto retry_record = state_manager_->getBySourcePath(raw_path);
  ASSERT_TRUE(retry_record.has_value());
  EXPECT_EQ(retry_record->file_path, artifact_path);
  EXPECT_EQ(retry_record->status, axon::uploader::UploadStatus::RETRY_WAIT);
  EXPECT_EQ(retry_record->next_retry_at, "2026-03-02T12:30:00Z");
  EXPECT_EQ(retry_record->last_error, "temporary network error");
  EXPECT_EQ(state_manager_->countByStatus(axon::uploader::UploadStatus::PENDING), 0U);
  EXPECT_EQ(state_manager_->countByStatus(axon::uploader::UploadStatus::RETRY_WAIT), 1U);
  EXPECT_EQ(fs::last_write_time(artifact_path), expected_retry_mtime);

  ASSERT_TRUE(state_manager_->remove(artifact_path));
  const auto expected_mtime = fs::last_write_time(artifact_path);

  coordinator->on_upload_request("task_reuse");

  auto reused_record = state_manager_->getBySourcePath(raw_path);
  ASSERT_TRUE(reused_record.has_value());
  EXPECT_EQ(reused_record->file_path, artifact_path);
  EXPECT_EQ(reused_record->json_path, sidecar_path);
  EXPECT_EQ(reused_record->generation_status, "reused");
  EXPECT_EQ(reused_record->actual_topics_json, R"(["/odom"])");
  EXPECT_EQ(fs::last_write_time(artifact_path), expected_mtime);
}

TEST_F(UploadCoordinatorTest, ChangedPolicyUsesDifferentFilteredArtifactPath) {
  create_recording("task_policy_change");
  const auto raw_path = (data_dir_ / "task_policy_change.mcap").string();
  std::string first_artifact_path;

  {
    auto config = base_config();
    config.uploader.policy = odom_policy(false);
    config.uploader.policy.staging_dir = staging_dir_.string();
    auto coordinator = make_coordinator(config);
    coordinator->on_upload_request("task_policy_change");

    auto first_record = state_manager_->getBySourcePath(raw_path);
    ASSERT_TRUE(first_record.has_value());
    first_artifact_path = first_record->file_path;
    ASSERT_TRUE(state_manager_->remove(first_artifact_path));
  }

  auto config = base_config();
  config.uploader.policy = single_topic_policy(false, "camera-only", "/camera/image", 20);
  config.uploader.policy.staging_dir = staging_dir_.string();
  auto coordinator = make_coordinator(config);
  coordinator->on_upload_request("task_policy_change");

  auto second_record = state_manager_->getBySourcePath(raw_path);
  ASSERT_TRUE(second_record.has_value());
  EXPECT_NE(second_record->file_path, first_artifact_path);
  EXPECT_EQ(second_record->generation_status, "generated");
  EXPECT_EQ(second_record->actual_topics_json, R"(["/camera/image"])");
}

TEST_F(UploadCoordinatorTest, StagingCleanupRemovesOldUntrackedFilteredArtifactsOnly) {
  create_recording("task_cleanup");
  auto config = base_config();
  config.uploader.policy = odom_policy(false);
  config.uploader.policy.staging_dir = staging_dir_.string();
  config.uploader.policy.staging_cleanup_age_hours = 1;
  config.uploader.policy.staging_cleanup_interval_ms = 1;

  auto coordinator = make_coordinator(config);
  coordinator->on_upload_request("task_cleanup");

  const auto raw_path = (data_dir_ / "task_cleanup.mcap").string();
  auto record = state_manager_->getBySourcePath(raw_path);
  ASSERT_TRUE(record.has_value());
  ASSERT_TRUE(fs::exists(record->file_path));
  ASSERT_TRUE(fs::exists(record->json_path));

  const auto orphan_mcap = staging_dir_ / "orphan.filtered.mcap";
  const auto orphan_json = staging_dir_ / "orphan.filtered.json";
  const auto unrelated_mcap = staging_dir_ / "manual.mcap";
  std::ofstream(orphan_mcap) << "old mcap";
  std::ofstream(orphan_json) << "{}";
  std::ofstream(unrelated_mcap) << "manual";

  const auto old_time = fs::file_time_type::clock::now() - std::chrono::hours(2);
  fs::last_write_time(record->file_path, old_time);
  fs::last_write_time(record->json_path, old_time);
  fs::last_write_time(orphan_mcap, old_time);
  fs::last_write_time(orphan_json, old_time);
  fs::last_write_time(unrelated_mcap, old_time);

  ioc_.restart();
  ioc_.run_for(std::chrono::milliseconds(50));

  EXPECT_TRUE(fs::exists(record->file_path));
  EXPECT_TRUE(fs::exists(record->json_path));
  EXPECT_FALSE(fs::exists(orphan_mcap));
  EXPECT_FALSE(fs::exists(orphan_json));
  EXPECT_TRUE(fs::exists(unrelated_mcap));
}

TEST_F(UploadCoordinatorTest, EmptyFilterResultWritesSkippedStateWithoutArtifact) {
  create_recording("task_empty");
  auto config = base_config();
  config.uploader.policy.enabled = true;
  config.uploader.policy.staging_dir = staging_dir_.string();
  PolicyRuleConfig rule;
  rule.name = "missing-topic";
  rule.priority = 7;
  rule.topics.include_exact = {"/does/not/exist"};
  config.uploader.policy.rules.push_back(rule);

  auto coordinator = make_coordinator(config);
  coordinator->on_upload_request("task_empty");

  const auto raw_path = (data_dir_ / "task_empty.mcap").string();
  auto record = state_manager_->get(raw_path);
  ASSERT_TRUE(record.has_value());
  EXPECT_EQ(record->status, axon::uploader::UploadStatus::SKIPPED);
  EXPECT_EQ(record->artifact_type, "filtered_mcap");
  EXPECT_EQ(record->source_path, raw_path);
  EXPECT_TRUE(record->artifact_path.empty());
  EXPECT_EQ(record->skipped_reason, "skipped_empty_filter_result");
  EXPECT_EQ(record->priority, 7);
  EXPECT_EQ(record->generation_status, "skipped");
  EXPECT_TRUE(fs::is_empty(staging_dir_));
}

TEST_F(UploadCoordinatorTest, MinFileSizeTriggerUploadsPolicyCandidateWithoutCompletionSentinel) {
  create_recording("task_size", false);
  auto config = base_config();
  config.uploader.policy = odom_policy(false);
  config.uploader.policy.staging_dir = staging_dir_.string();
  config.uploader.policy.rules[0].trigger.on_task_complete = false;
  config.uploader.policy.rules[0].trigger.min_file_size_mb = 0.000001;

  auto coordinator = make_coordinator(config);
  coordinator->on_upload_all();

  const auto raw_path = (data_dir_ / "task_size.mcap").string();
  auto record = state_manager_->getBySourcePath(raw_path);
  ASSERT_TRUE(record.has_value());
  EXPECT_EQ(record->status, axon::uploader::UploadStatus::PENDING);
  EXPECT_EQ(record->artifact_type, "filtered_mcap");
  EXPECT_EQ(record->source_path, raw_path);
  EXPECT_TRUE(record->json_path.empty());
  EXPECT_EQ(record->actual_topics_json, R"(["/odom"])");
}

TEST_F(UploadCoordinatorTest, MinFileSizeTriggerDefersCandidateBelowThresholdWithoutState) {
  create_recording("task_too_small", false);
  auto config = base_config();
  config.uploader.policy = odom_policy(false);
  config.uploader.policy.staging_dir = staging_dir_.string();
  config.uploader.policy.rules[0].trigger.on_task_complete = false;
  config.uploader.policy.rules[0].trigger.min_file_size_mb = 1024;

  auto coordinator = make_coordinator(config);
  coordinator->on_upload_all();

  const auto raw_path = (data_dir_ / "task_too_small.mcap").string();
  EXPECT_FALSE(state_manager_->getBySourcePath(raw_path).has_value());
  EXPECT_TRUE(fs::is_empty(staging_dir_));
}

TEST_F(UploadCoordinatorTest, IntervalTriggerUploadsOldPolicyCandidateWithoutCompletionSentinel) {
  create_recording("task_interval", false);
  const auto mcap_path = data_dir_ / "task_interval.mcap";
  fs::last_write_time(mcap_path, fs::file_time_type::clock::now() - std::chrono::seconds(10));

  auto config = base_config();
  config.uploader.policy = odom_policy(false);
  config.uploader.policy.staging_dir = staging_dir_.string();
  config.uploader.policy.rules[0].trigger.on_task_complete = false;
  config.uploader.policy.rules[0].trigger.interval_sec = 1;

  auto coordinator = make_coordinator(config);
  coordinator->on_upload_all();

  auto record = state_manager_->getBySourcePath(mcap_path.string());
  ASSERT_TRUE(record.has_value());
  EXPECT_EQ(record->status, axon::uploader::UploadStatus::PENDING);
  EXPECT_EQ(record->actual_topics_json, R"(["/odom"])");
}

TEST_F(UploadCoordinatorTest, IntervalTriggerDoesNotReenqueueUnchangedCompletedSnapshot) {
  create_recording("task_interval_unchanged", false);
  const auto mcap_path = data_dir_ / "task_interval_unchanged.mcap";
  fs::last_write_time(mcap_path, fs::file_time_type::clock::now() - std::chrono::seconds(10));

  auto config = base_config();
  config.uploader.policy = odom_policy(false);
  config.uploader.policy.staging_dir = staging_dir_.string();
  config.uploader.policy.rules[0].trigger.on_task_complete = false;
  config.uploader.policy.rules[0].trigger.interval_sec = 1;

  auto coordinator = make_coordinator(config);
  coordinator->on_upload_all();

  auto first_record = state_manager_->getBySourcePath(mcap_path.string());
  ASSERT_TRUE(first_record.has_value());
  const auto first_artifact_path = first_record->file_path;
  ASSERT_TRUE(fs::exists(first_artifact_path));
  ASSERT_TRUE(state_manager_->markCompleted(first_artifact_path));

  coordinator->on_upload_all();

  auto latest_record = state_manager_->getBySourcePath(mcap_path.string());
  ASSERT_TRUE(latest_record.has_value());
  EXPECT_EQ(latest_record->file_path, first_artifact_path);
  EXPECT_EQ(latest_record->status, axon::uploader::UploadStatus::COMPLETED);
  EXPECT_EQ(state_manager_->countByStatus(axon::uploader::UploadStatus::PENDING), 0U);
  EXPECT_EQ(state_manager_->countByStatus(axon::uploader::UploadStatus::COMPLETED), 1U);
  EXPECT_TRUE(fs::exists(first_artifact_path));
}

TEST_F(UploadCoordinatorTest, IntervalTriggerEnqueuesNewSnapshotAfterCompletedSourceChanges) {
  create_recording("task_interval_repeat", false);
  const auto mcap_path = data_dir_ / "task_interval_repeat.mcap";
  fs::last_write_time(mcap_path, fs::file_time_type::clock::now() - std::chrono::seconds(10));

  auto config = base_config();
  config.uploader.policy = odom_policy(false);
  config.uploader.policy.staging_dir = staging_dir_.string();
  config.uploader.policy.rules[0].trigger.on_task_complete = false;
  config.uploader.policy.rules[0].trigger.interval_sec = 1;

  auto coordinator = make_coordinator(config);
  coordinator->on_upload_all();

  auto first_record = state_manager_->getBySourcePath(mcap_path.string());
  ASSERT_TRUE(first_record.has_value());
  const auto first_artifact_path = first_record->file_path;
  ASSERT_TRUE(fs::exists(first_artifact_path));
  ASSERT_TRUE(state_manager_->markCompleted(first_artifact_path));

  create_recording("task_interval_repeat", false, 1);
  fs::last_write_time(mcap_path, fs::file_time_type::clock::now() - std::chrono::seconds(10));

  coordinator->on_upload_all();

  auto second_record = state_manager_->getBySourcePath(mcap_path.string());
  ASSERT_TRUE(second_record.has_value());
  EXPECT_NE(second_record->file_path, first_artifact_path);
  EXPECT_EQ(second_record->status, axon::uploader::UploadStatus::PENDING);
  EXPECT_EQ(second_record->source_path, mcap_path.string());
  EXPECT_EQ(second_record->actual_topics_json, R"(["/odom"])");
  EXPECT_EQ(state_manager_->countByStatus(axon::uploader::UploadStatus::PENDING), 1U);
  EXPECT_EQ(state_manager_->countByStatus(axon::uploader::UploadStatus::COMPLETED), 1U);
  EXPECT_TRUE(fs::exists(first_artifact_path));
  EXPECT_TRUE(fs::exists(second_record->file_path));
}

TEST_F(UploadCoordinatorTest, CompletionReadyFileDefersWhenCompletionTriggerDisabled) {
  create_recording("task_no_completion_trigger");
  auto config = base_config();
  config.uploader.policy = odom_policy(false);
  config.uploader.policy.staging_dir = staging_dir_.string();
  config.uploader.policy.rules[0].trigger.on_task_complete = false;

  auto coordinator = make_coordinator(config);
  coordinator->on_upload_request("task_no_completion_trigger");

  const auto raw_path = (data_dir_ / "task_no_completion_trigger.mcap").string();
  EXPECT_FALSE(state_manager_->getBySourcePath(raw_path).has_value());
  EXPECT_TRUE(fs::is_empty(staging_dir_));
}

}  // namespace transfer
}  // namespace axon
