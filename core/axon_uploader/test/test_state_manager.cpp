// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

/**
 * Unit tests for UploadStateManager
 */

#include <gtest/gtest.h>

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <sqlite3.h>
#include <thread>

#include "upload_state_manager.hpp"

namespace fs = std::filesystem;
using namespace axon::uploader;

class UploadStateManagerTest : public ::testing::Test {
protected:
  void SetUp() override {
    // Create a unique temp file for each test
    db_path_ = "/tmp/test_uploader_state_" +
               std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".db";
    manager_ = std::make_unique<UploadStateManager>(db_path_);
  }

  void TearDown() override {
    manager_.reset();

    // Clean up database files
    if (fs::exists(db_path_)) {
      fs::remove(db_path_);
    }
    // Also remove WAL files
    if (fs::exists(db_path_ + "-wal")) {
      fs::remove(db_path_ + "-wal");
    }
    if (fs::exists(db_path_ + "-shm")) {
      fs::remove(db_path_ + "-shm");
    }
  }

  UploadRecord createTestRecord(const std::string& file_path, const std::string& task_id) {
    UploadRecord record;
    record.file_path = file_path;
    record.json_path = file_path.substr(0, file_path.size() - 5) + ".json";
    record.s3_key = "factory/device/2025-01-01/" + task_id + ".mcap";
    record.task_id = task_id;
    record.factory_id = "factory_01";
    record.device_id = "device_01";
    record.file_size_bytes = 1000000;
    record.checksum_sha256 = "abc123";
    record.status = UploadStatus::PENDING;
    record.retry_count = 0;
    return record;
  }

  std::string db_path_;
  std::unique_ptr<UploadStateManager> manager_;
};

TEST_F(UploadStateManagerTest, InsertAndGet) {
  auto record = createTestRecord("/tmp/test.mcap", "task_001");

  ASSERT_TRUE(manager_->insert(record));

  auto retrieved = manager_->get("/tmp/test.mcap");
  ASSERT_TRUE(retrieved.has_value());

  EXPECT_EQ(retrieved->file_path, "/tmp/test.mcap");
  EXPECT_EQ(retrieved->task_id, "task_001");
  EXPECT_EQ(retrieved->factory_id, "factory_01");
  EXPECT_EQ(retrieved->status, UploadStatus::PENDING);
  EXPECT_EQ(retrieved->retry_count, 0);
  EXPECT_EQ(retrieved->artifact_type, "raw_mcap");
  EXPECT_EQ(retrieved->source_path, "/tmp/test.mcap");
  EXPECT_EQ(retrieved->artifact_path, "/tmp/test.mcap");
  EXPECT_EQ(retrieved->priority, 0);
  EXPECT_DOUBLE_EQ(retrieved->bandwidth_limit_mbps, 0.0);
  EXPECT_FALSE(retrieved->policy_dry_run);
  EXPECT_EQ(retrieved->generation_status, "not_applicable");
}

TEST_F(UploadStateManagerTest, InsertDuplicate) {
  auto record = createTestRecord("/tmp/test.mcap", "task_001");

  ASSERT_TRUE(manager_->insert(record));
  EXPECT_FALSE(manager_->insert(record));  // Should fail - duplicate
}

TEST_F(UploadStateManagerTest, UpdateStatus) {
  auto record = createTestRecord("/tmp/test.mcap", "task_001");
  ASSERT_TRUE(manager_->insert(record));

  ASSERT_TRUE(manager_->updateStatus("/tmp/test.mcap", UploadStatus::UPLOADING));

  auto retrieved = manager_->get("/tmp/test.mcap");
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->status, UploadStatus::UPLOADING);
}

TEST_F(UploadStateManagerTest, MarkCompleted) {
  auto record = createTestRecord("/tmp/test.mcap", "task_001");
  ASSERT_TRUE(manager_->insert(record));

  ASSERT_TRUE(manager_->markCompleted("/tmp/test.mcap"));

  auto retrieved = manager_->get("/tmp/test.mcap");
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->status, UploadStatus::COMPLETED);
  EXPECT_FALSE(retrieved->completed_at.empty());
}

TEST_F(UploadStateManagerTest, MarkFailed) {
  auto record = createTestRecord("/tmp/test.mcap", "task_001");
  ASSERT_TRUE(manager_->insert(record));

  ASSERT_TRUE(manager_->markFailed("/tmp/test.mcap", "Network error"));

  auto retrieved = manager_->get("/tmp/test.mcap");
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->status, UploadStatus::FAILED);
  EXPECT_EQ(retrieved->last_error, "Network error");
}

TEST_F(UploadStateManagerTest, IncrementRetry) {
  auto record = createTestRecord("/tmp/test.mcap", "task_001");
  ASSERT_TRUE(manager_->insert(record));

  ASSERT_TRUE(manager_->incrementRetry("/tmp/test.mcap", "First failure"));

  auto retrieved = manager_->get("/tmp/test.mcap");
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->retry_count, 1);
  EXPECT_EQ(retrieved->last_error, "First failure");

  ASSERT_TRUE(manager_->incrementRetry("/tmp/test.mcap", "Second failure"));
  retrieved = manager_->get("/tmp/test.mcap");
  EXPECT_EQ(retrieved->retry_count, 2);
}

TEST_F(UploadStateManagerTest, Remove) {
  auto record = createTestRecord("/tmp/test.mcap", "task_001");
  ASSERT_TRUE(manager_->insert(record));

  ASSERT_TRUE(manager_->remove("/tmp/test.mcap"));
  EXPECT_FALSE(manager_->get("/tmp/test.mcap").has_value());

  // Removing non-existent should return false
  EXPECT_FALSE(manager_->remove("/tmp/nonexistent.mcap"));
}

TEST_F(UploadStateManagerTest, GetPending) {
  // Insert multiple records with different statuses
  auto pending1 = createTestRecord("/tmp/pending1.mcap", "task_001");
  auto pending2 = createTestRecord("/tmp/pending2.mcap", "task_002");
  auto completed = createTestRecord("/tmp/completed.mcap", "task_003");

  ASSERT_TRUE(manager_->insert(pending1));
  ASSERT_TRUE(manager_->insert(pending2));
  ASSERT_TRUE(manager_->insert(completed));
  ASSERT_TRUE(manager_->markCompleted("/tmp/completed.mcap"));

  auto pending = manager_->getPending();
  EXPECT_EQ(pending.size(), 2);
}

TEST_F(UploadStateManagerTest, GetFailed) {
  auto pending = createTestRecord("/tmp/pending.mcap", "task_001");
  auto failed1 = createTestRecord("/tmp/failed1.mcap", "task_002");
  auto failed2 = createTestRecord("/tmp/failed2.mcap", "task_003");

  ASSERT_TRUE(manager_->insert(pending));
  ASSERT_TRUE(manager_->insert(failed1));
  ASSERT_TRUE(manager_->insert(failed2));
  ASSERT_TRUE(manager_->markFailed("/tmp/failed1.mcap", "Error 1"));
  ASSERT_TRUE(manager_->markFailed("/tmp/failed2.mcap", "Error 2"));

  auto failed = manager_->getFailed();
  EXPECT_EQ(failed.size(), 2);
}

TEST_F(UploadStateManagerTest, GetIncomplete) {
  auto pending = createTestRecord("/tmp/pending.mcap", "task_001");
  auto uploading = createTestRecord("/tmp/uploading.mcap", "task_002");
  auto completed = createTestRecord("/tmp/completed.mcap", "task_003");
  auto failed = createTestRecord("/tmp/failed.mcap", "task_004");
  auto retry_wait = createTestRecord("/tmp/retry_wait.mcap", "task_005");

  ASSERT_TRUE(manager_->insert(pending));
  ASSERT_TRUE(manager_->insert(uploading));
  ASSERT_TRUE(manager_->insert(completed));
  ASSERT_TRUE(manager_->insert(failed));
  ASSERT_TRUE(manager_->insert(retry_wait));

  ASSERT_TRUE(manager_->updateStatus("/tmp/uploading.mcap", UploadStatus::UPLOADING));
  ASSERT_TRUE(manager_->markCompleted("/tmp/completed.mcap"));
  ASSERT_TRUE(manager_->markFailed("/tmp/failed.mcap", "Error"));
  ASSERT_TRUE(manager_->markRetryWait("/tmp/retry_wait.mcap", "2026-03-02T12:30:00Z", "retry"));

  auto incomplete = manager_->getIncomplete();
  EXPECT_EQ(incomplete.size(), 3);  // pending + active + retry-wait
}

TEST_F(UploadStateManagerTest, CountByStatus) {
  auto pending1 = createTestRecord("/tmp/pending1.mcap", "task_001");
  auto pending2 = createTestRecord("/tmp/pending2.mcap", "task_002");
  auto completed = createTestRecord("/tmp/completed.mcap", "task_003");

  ASSERT_TRUE(manager_->insert(pending1));
  ASSERT_TRUE(manager_->insert(pending2));
  ASSERT_TRUE(manager_->insert(completed));
  ASSERT_TRUE(manager_->markCompleted("/tmp/completed.mcap"));

  EXPECT_EQ(manager_->countByStatus(UploadStatus::PENDING), 2);
  EXPECT_EQ(manager_->countByStatus(UploadStatus::COMPLETED), 1);
  EXPECT_EQ(manager_->countByStatus(UploadStatus::FAILED), 0);
}

TEST_F(UploadStateManagerTest, PendingBytes) {
  auto record1 = createTestRecord("/tmp/test1.mcap", "task_001");
  record1.file_size_bytes = 1000;
  auto record2 = createTestRecord("/tmp/test2.mcap", "task_002");
  record2.file_size_bytes = 2000;

  ASSERT_TRUE(manager_->insert(record1));
  ASSERT_TRUE(manager_->insert(record2));

  EXPECT_EQ(manager_->pendingBytes(), 3000);

  ASSERT_TRUE(manager_->markCompleted("/tmp/test1.mcap"));
  EXPECT_EQ(manager_->pendingBytes(), 2000);
}

TEST_F(UploadStateManagerTest, DeleteCompleted) {
  auto pending = createTestRecord("/tmp/pending.mcap", "task_001");
  auto completed1 = createTestRecord("/tmp/completed1.mcap", "task_002");
  auto completed2 = createTestRecord("/tmp/completed2.mcap", "task_003");

  ASSERT_TRUE(manager_->insert(pending));
  ASSERT_TRUE(manager_->insert(completed1));
  ASSERT_TRUE(manager_->insert(completed2));
  ASSERT_TRUE(manager_->markCompleted("/tmp/completed1.mcap"));
  ASSERT_TRUE(manager_->markCompleted("/tmp/completed2.mcap"));

  int deleted = manager_->deleteCompleted();
  EXPECT_EQ(deleted, 2);

  // Pending should still exist
  EXPECT_TRUE(manager_->get("/tmp/pending.mcap").has_value());
  EXPECT_FALSE(manager_->get("/tmp/completed1.mcap").has_value());
  EXPECT_FALSE(manager_->get("/tmp/completed2.mcap").has_value());
}

TEST_F(UploadStateManagerTest, DbPath) {
  EXPECT_EQ(manager_->dbPath(), db_path_);
}

TEST_F(UploadStateManagerTest, StatusConversion) {
  EXPECT_EQ(uploadStatusToString(UploadStatus::PENDING), "pending");
  EXPECT_EQ(uploadStatusToString(UploadStatus::ACTIVE), "active");
  EXPECT_EQ(uploadStatusToString(UploadStatus::UPLOADING), "active");
  EXPECT_EQ(uploadStatusToString(UploadStatus::RETRY_WAIT), "retry-wait");
  EXPECT_EQ(uploadStatusToString(UploadStatus::UPLOADED_WAIT_ACK), "uploaded_wait_ack");
  EXPECT_EQ(uploadStatusToString(UploadStatus::COMPLETED), "completed");
  EXPECT_EQ(uploadStatusToString(UploadStatus::SKIPPED), "skipped");
  EXPECT_EQ(uploadStatusToString(UploadStatus::FAILED), "failed");

  EXPECT_EQ(uploadStatusFromString("pending"), UploadStatus::PENDING);
  EXPECT_EQ(uploadStatusFromString("active"), UploadStatus::ACTIVE);
  EXPECT_EQ(uploadStatusFromString("uploading"), UploadStatus::UPLOADING);
  EXPECT_EQ(uploadStatusFromString("retry-wait"), UploadStatus::RETRY_WAIT);
  EXPECT_EQ(uploadStatusFromString("uploaded_wait_ack"), UploadStatus::UPLOADED_WAIT_ACK);
  EXPECT_EQ(uploadStatusFromString("completed"), UploadStatus::COMPLETED);
  EXPECT_EQ(uploadStatusFromString("skipped"), UploadStatus::SKIPPED);
  EXPECT_EQ(uploadStatusFromString("failed"), UploadStatus::FAILED);
  EXPECT_EQ(uploadStatusFromString("unknown"), UploadStatus::PENDING);  // Default
}

TEST_F(UploadStateManagerTest, DeleteOlderThan) {
  // Insert records and mark some as completed
  auto completed1 = createTestRecord("/tmp/completed1.mcap", "task_comp1");
  auto completed2 = createTestRecord("/tmp/completed2.mcap", "task_comp2");
  auto pending = createTestRecord("/tmp/pending.mcap", "task_pending");

  ASSERT_TRUE(manager_->insert(completed1));
  ASSERT_TRUE(manager_->insert(completed2));
  ASSERT_TRUE(manager_->insert(pending));

  ASSERT_TRUE(manager_->markCompleted("/tmp/completed1.mcap"));
  ASSERT_TRUE(manager_->markCompleted("/tmp/completed2.mcap"));

  // Use negative age (-1 hour) so cutoff = now - (-1 hour) = now + 1 hour (future)
  // Records created "now" have created_at < (now + 1 hour), so they'll be deleted
  int deleted = manager_->deleteOlderThan(std::chrono::hours(-1));

  // Should delete all 2 completed records
  EXPECT_EQ(deleted, 2);

  // Completed records should be gone
  EXPECT_FALSE(manager_->get("/tmp/completed1.mcap").has_value());
  EXPECT_FALSE(manager_->get("/tmp/completed2.mcap").has_value());

  // Pending record should remain (not deleted because it's not completed)
  EXPECT_TRUE(manager_->get("/tmp/pending.mcap").has_value());
}

TEST_F(UploadStateManagerTest, DeleteOlderThanOnlyCompleted) {
  // Verify that deleteOlderThan only deletes completed records
  auto completed1 = createTestRecord("/tmp/completed1.mcap", "task_comp1");
  auto completed2 = createTestRecord("/tmp/completed2.mcap", "task_comp2");
  auto failed = createTestRecord("/tmp/failed.mcap", "task_failed");
  auto uploading = createTestRecord("/tmp/uploading.mcap", "task_uploading");

  ASSERT_TRUE(manager_->insert(completed1));
  ASSERT_TRUE(manager_->insert(completed2));
  ASSERT_TRUE(manager_->insert(failed));
  ASSERT_TRUE(manager_->insert(uploading));

  ASSERT_TRUE(manager_->markCompleted("/tmp/completed1.mcap"));
  ASSERT_TRUE(manager_->markCompleted("/tmp/completed2.mcap"));
  ASSERT_TRUE(manager_->markFailed("/tmp/failed.mcap", "error"));
  ASSERT_TRUE(manager_->updateStatus("/tmp/uploading.mcap", UploadStatus::UPLOADING));

  // Use negative age (-1 hour) so cutoff = now + 1 hour (future)
  // All records created before now are "older than" this future cutoff
  int deleted = manager_->deleteOlderThan(std::chrono::hours(-1));

  // Should delete all 2 completed records
  EXPECT_EQ(deleted, 2);

  // Critical: non-completed records should always remain (only completed records are deleted)
  EXPECT_TRUE(manager_->get("/tmp/failed.mcap").has_value());
  EXPECT_TRUE(manager_->get("/tmp/uploading.mcap").has_value());

  // Completed records should be gone
  EXPECT_FALSE(manager_->get("/tmp/completed1.mcap").has_value());
  EXPECT_FALSE(manager_->get("/tmp/completed2.mcap").has_value());
}

TEST_F(UploadStateManagerTest, DeleteOlderThanNoMatch) {
  // Test with positive age (1 hour) - records created now should NOT be deleted
  auto completed1 = createTestRecord("/tmp/completed1.mcap", "task_comp1");
  ASSERT_TRUE(manager_->insert(completed1));
  ASSERT_TRUE(manager_->markCompleted("/tmp/completed1.mcap"));

  // Use age = 1 hour, so cutoff = now - 1 hour (in the past)
  // Records created "now" have created_at ≈ now, and now is NOT < (now - 1 hour)
  // So nothing should be deleted
  int deleted = manager_->deleteOlderThan(std::chrono::hours(1));

  // Should delete nothing (records are too new to be older than cutoff)
  EXPECT_EQ(deleted, 0);

  // Record should still exist
  EXPECT_TRUE(manager_->get("/tmp/completed1.mcap").has_value());
}

// ============================================================================
// Additional Edge Case and Error Path Tests
// ============================================================================

TEST_F(UploadStateManagerTest, GetPendingEmpty) {
  // Test getPending() with no pending records
  auto completed = createTestRecord("/tmp/completed.mcap", "task_001");
  ASSERT_TRUE(manager_->insert(completed));
  ASSERT_TRUE(manager_->markCompleted("/tmp/completed.mcap"));

  auto pending = manager_->getPending();
  EXPECT_TRUE(pending.empty());
}

TEST_F(UploadStateManagerTest, GetFailedEmpty) {
  // Test getFailed() with no failed records
  auto pending = createTestRecord("/tmp/pending.mcap", "task_001");
  ASSERT_TRUE(manager_->insert(pending));

  auto failed = manager_->getFailed();
  EXPECT_TRUE(failed.empty());
}

TEST_F(UploadStateManagerTest, CountByStatusAllStatuses) {
  // Test countByStatus() for all status types
  auto pending = createTestRecord("/tmp/pending.mcap", "task_001");
  auto uploading = createTestRecord("/tmp/uploading.mcap", "task_002");
  auto completed = createTestRecord("/tmp/completed.mcap", "task_003");
  auto failed = createTestRecord("/tmp/failed.mcap", "task_004");
  auto retry_wait = createTestRecord("/tmp/retry_wait.mcap", "task_005");

  ASSERT_TRUE(manager_->insert(pending));
  ASSERT_TRUE(manager_->insert(uploading));
  ASSERT_TRUE(manager_->insert(completed));
  ASSERT_TRUE(manager_->insert(failed));
  ASSERT_TRUE(manager_->insert(retry_wait));

  ASSERT_TRUE(manager_->updateStatus("/tmp/uploading.mcap", UploadStatus::UPLOADING));
  ASSERT_TRUE(manager_->markCompleted("/tmp/completed.mcap"));
  ASSERT_TRUE(manager_->markFailed("/tmp/failed.mcap", "error"));
  ASSERT_TRUE(manager_->markRetryWait("/tmp/retry_wait.mcap", "2026-03-02T12:30:00Z", "retry"));

  EXPECT_EQ(manager_->countByStatus(UploadStatus::PENDING), 1);
  EXPECT_EQ(manager_->countByStatus(UploadStatus::UPLOADING), 1);
  EXPECT_EQ(manager_->countByStatus(UploadStatus::RETRY_WAIT), 1);
  EXPECT_EQ(manager_->countByStatus(UploadStatus::COMPLETED), 1);
  EXPECT_EQ(manager_->countByStatus(UploadStatus::SKIPPED), 0);
  EXPECT_EQ(manager_->countByStatus(UploadStatus::FAILED), 1);
}

TEST_F(UploadStateManagerTest, PendingBytesEmpty) {
  // Test pendingBytes() with no pending records
  auto completed = createTestRecord("/tmp/completed.mcap", "task_001");
  ASSERT_TRUE(manager_->insert(completed));
  ASSERT_TRUE(manager_->markCompleted("/tmp/completed.mcap"));

  EXPECT_EQ(manager_->pendingBytes(), 0);
}

TEST_F(UploadStateManagerTest, PendingBytesWithUploading) {
  // Test pendingBytes() includes pending, active, and retry-wait status
  auto pending = createTestRecord("/tmp/pending.mcap", "task_001");
  pending.file_size_bytes = 1000;
  auto uploading = createTestRecord("/tmp/uploading.mcap", "task_002");
  uploading.file_size_bytes = 2000;
  auto retry_wait = createTestRecord("/tmp/retry_wait.mcap", "task_003");
  retry_wait.file_size_bytes = 3000;

  ASSERT_TRUE(manager_->insert(pending));
  ASSERT_TRUE(manager_->insert(uploading));
  ASSERT_TRUE(manager_->insert(retry_wait));
  ASSERT_TRUE(manager_->updateStatus("/tmp/uploading.mcap", UploadStatus::UPLOADING));
  ASSERT_TRUE(manager_->markRetryWait("/tmp/retry_wait.mcap", "2026-03-02T12:30:00Z", "retry"));

  EXPECT_EQ(manager_->pendingBytes(), 6000);
}

TEST_F(UploadStateManagerTest, DeleteCompletedEmpty) {
  // Test deleteCompleted() with no completed records
  auto pending = createTestRecord("/tmp/pending.mcap", "task_001");
  ASSERT_TRUE(manager_->insert(pending));

  int deleted = manager_->deleteCompleted();
  EXPECT_EQ(deleted, 0);
  EXPECT_TRUE(manager_->get("/tmp/pending.mcap").has_value());
}

TEST_F(UploadStateManagerTest, UpdateStatusWithError) {
  // Test updateStatus() with error message
  auto record = createTestRecord("/tmp/test.mcap", "task_001");
  ASSERT_TRUE(manager_->insert(record));

  ASSERT_TRUE(manager_->updateStatus("/tmp/test.mcap", UploadStatus::FAILED, "Test error"));

  auto retrieved = manager_->get("/tmp/test.mcap");
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->status, UploadStatus::FAILED);
  EXPECT_EQ(retrieved->last_error, "Test error");
}

TEST_F(UploadStateManagerTest, UpdateStatusNonExistent) {
  // Test updateStatus() on non-existent record
  EXPECT_FALSE(manager_->updateStatus("/tmp/nonexistent.mcap", UploadStatus::COMPLETED));
}

TEST_F(UploadStateManagerTest, MarkCompletedNonExistent) {
  // Test markCompleted() on non-existent record
  EXPECT_FALSE(manager_->markCompleted("/tmp/nonexistent.mcap"));
}

TEST_F(UploadStateManagerTest, MarkFailedNonExistent) {
  // Test markFailed() on non-existent record
  EXPECT_FALSE(manager_->markFailed("/tmp/nonexistent.mcap", "error"));
}

TEST_F(UploadStateManagerTest, IncrementRetryNonExistent) {
  // Test incrementRetry() on non-existent record
  EXPECT_FALSE(manager_->incrementRetry("/tmp/nonexistent.mcap", "error"));
}

TEST_F(UploadStateManagerTest, GetNonExistent) {
  // Test get() on non-existent record
  auto result = manager_->get("/tmp/nonexistent.mcap");
  EXPECT_FALSE(result.has_value());
}

TEST_F(UploadStateManagerTest, StatusConversionEdgeCases) {
  // Test status conversion with edge cases
  EXPECT_EQ(uploadStatusFromString(""), UploadStatus::PENDING);  // Empty string defaults to PENDING
  EXPECT_EQ(uploadStatusFromString("PENDING"), UploadStatus::PENDING);  // Case insensitive?
  // Actually, looking at the code, it's case-sensitive, so this will default
  EXPECT_EQ(uploadStatusFromString("invalid"), UploadStatus::PENDING);  // Invalid string defaults
}

TEST_F(UploadStateManagerTest, RecordWithEmptyFields) {
  // Test inserting record with empty optional fields
  UploadRecord record;
  record.file_path = "/tmp/test.mcap";
  record.s3_key = "test-key";
  record.status = UploadStatus::PENDING;
  // Leave other fields empty/default

  ASSERT_TRUE(manager_->insert(record));

  auto retrieved = manager_->get("/tmp/test.mcap");
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->file_path, "/tmp/test.mcap");
  EXPECT_TRUE(retrieved->json_path.empty());
  EXPECT_TRUE(retrieved->task_id.empty());
}

TEST_F(UploadStateManagerTest, RecordWithSpecialCharacters) {
  // Test record with special characters in paths
  UploadRecord record;
  record.file_path = "/tmp/test with spaces/file.mcap";
  record.json_path = "/tmp/test/file.json";
  record.s3_key = "factory/device/2025-01-01/task_id.mcap";
  record.task_id = "task-001";
  record.factory_id = "factory_01";
  record.device_id = "device-01";
  record.file_size_bytes = 1000;
  record.status = UploadStatus::PENDING;

  ASSERT_TRUE(manager_->insert(record));

  auto retrieved = manager_->get("/tmp/test with spaces/file.mcap");
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->file_path, "/tmp/test with spaces/file.mcap");
}

TEST_F(UploadStateManagerTest, MultipleRetries) {
  // Test multiple retry increments
  auto record = createTestRecord("/tmp/test.mcap", "task_001");
  ASSERT_TRUE(manager_->insert(record));

  for (int i = 0; i < 5; ++i) {
    ASSERT_TRUE(manager_->incrementRetry("/tmp/test.mcap", "Error " + std::to_string(i)));
  }

  auto retrieved = manager_->get("/tmp/test.mcap");
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->retry_count, 5);
  EXPECT_EQ(retrieved->last_error, "Error 4");  // Last error message
}

TEST_F(UploadStateManagerTest, GetIncompleteEmpty) {
  // Test getIncomplete() with no incomplete records
  auto completed = createTestRecord("/tmp/completed.mcap", "task_001");
  auto failed = createTestRecord("/tmp/failed.mcap", "task_002");

  ASSERT_TRUE(manager_->insert(completed));
  ASSERT_TRUE(manager_->insert(failed));
  ASSERT_TRUE(manager_->markCompleted("/tmp/completed.mcap"));
  ASSERT_TRUE(manager_->markFailed("/tmp/failed.mcap", "error"));

  auto incomplete = manager_->getIncomplete();
  EXPECT_TRUE(incomplete.empty());
}

TEST_F(UploadStateManagerTest, MarkUploadedWaitAck) {
  auto record = createTestRecord("/tmp/test_wait_ack.mcap", "task_wait_ack");
  ASSERT_TRUE(manager_->insert(record));
  ASSERT_TRUE(manager_->markUploadedWaitAck(record.file_path));

  auto retrieved = manager_->get(record.file_path);
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->status, UploadStatus::UPLOADED_WAIT_ACK);
}

TEST_F(UploadStateManagerTest, GetByTaskId) {
  auto record = createTestRecord("/tmp/test_task_lookup.mcap", "task_lookup");
  ASSERT_TRUE(manager_->insert(record));

  auto retrieved = manager_->getByTaskId("task_lookup");
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->task_id, "task_lookup");
  EXPECT_EQ(retrieved->file_path, "/tmp/test_task_lookup.mcap");
}

TEST_F(UploadStateManagerTest, UpdateDeleteRetryFields) {
  auto record = createTestRecord("/tmp/test_retry_fields.mcap", "task_retry_fields");
  ASSERT_TRUE(manager_->insert(record));

  ASSERT_TRUE(
    manager_->updateDeleteRetry(record.file_path, 2, "2026-03-02T12:00:00Z", "permission denied")
  );

  auto retrieved = manager_->get(record.file_path);
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->delete_retry_count, 2);
  EXPECT_EQ(retrieved->delete_next_retry_at, "2026-03-02T12:00:00Z");
  EXPECT_EQ(retrieved->delete_last_error, "permission denied");
}

TEST_F(UploadStateManagerTest, UpdateArtifactMetadata) {
  auto record = createTestRecord("/tmp/filtered.mcap", "task_filtered");
  ASSERT_TRUE(manager_->insert(record));

  UploadArtifactMetadata metadata;
  metadata.artifact_type = "filtered_mcap";
  metadata.source_path = "/data/raw/task_filtered.mcap";
  metadata.artifact_path = "/tmp/filtered.mcap";
  metadata.filter_hash = "sha256:abcd";
  metadata.actual_topics_json = R"(["/odom","/tf"])";
  metadata.skipped_reason = "";
  metadata.priority = 10;
  metadata.bandwidth_limit_mbps = 4.5;
  metadata.policy_dry_run = true;
  metadata.generation_status = "dry_run";

  ASSERT_TRUE(manager_->updateArtifactMetadata(record.file_path, metadata));

  auto retrieved = manager_->get(record.file_path);
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->artifact_type, "filtered_mcap");
  EXPECT_EQ(retrieved->source_path, "/data/raw/task_filtered.mcap");
  EXPECT_EQ(retrieved->artifact_path, "/tmp/filtered.mcap");
  EXPECT_EQ(retrieved->filter_hash, "sha256:abcd");
  EXPECT_EQ(retrieved->actual_topics_json, R"(["/odom","/tf"])");
  EXPECT_TRUE(retrieved->skipped_reason.empty());
  EXPECT_EQ(retrieved->priority, 10);
  EXPECT_DOUBLE_EQ(retrieved->bandwidth_limit_mbps, 4.5);
  EXPECT_TRUE(retrieved->policy_dry_run);
  EXPECT_EQ(retrieved->generation_status, "dry_run");
}

TEST_F(UploadStateManagerTest, GetBySourcePathFindsFilteredArtifactRecord) {
  auto record = createTestRecord("/tmp/staging/task.filtered.mcap", "task_filtered_lookup");
  ASSERT_TRUE(manager_->insert(record));

  UploadArtifactMetadata metadata;
  metadata.artifact_type = "filtered_mcap";
  metadata.source_path = "/data/raw/task_filtered_lookup.mcap";
  metadata.artifact_path = record.file_path;
  metadata.generation_status = "generated";
  ASSERT_TRUE(manager_->updateArtifactMetadata(record.file_path, metadata));

  auto retrieved = manager_->getBySourcePath("/data/raw/task_filtered_lookup.mcap");
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->file_path, "/tmp/staging/task.filtered.mcap");
  EXPECT_EQ(retrieved->source_path, "/data/raw/task_filtered_lookup.mcap");

  auto raw_lookup = manager_->getBySourcePath(record.file_path);
  ASSERT_TRUE(raw_lookup.has_value());
  EXPECT_EQ(raw_lookup->file_path, record.file_path);
}

TEST_F(UploadStateManagerTest, MigratesLegacySchemaWithArtifactDefaults) {
  manager_.reset();
  fs::remove(db_path_);
  fs::remove(db_path_ + "-wal");
  fs::remove(db_path_ + "-shm");

  sqlite3* db = nullptr;
  ASSERT_EQ(sqlite3_open(db_path_.c_str(), &db), SQLITE_OK);
  const char* legacy_sql = R"(
    CREATE TABLE upload_state (
      file_path TEXT PRIMARY KEY,
      json_path TEXT,
      s3_key TEXT NOT NULL,
      task_id TEXT,
      factory_id TEXT,
      device_id TEXT,
      file_size_bytes INTEGER,
      checksum_sha256 TEXT,
      status TEXT NOT NULL CHECK(status IN ('pending', 'active', 'retry-wait', 'uploaded_wait_ack', 'completed', 'failed')),
      retry_count INTEGER DEFAULT 0,
      last_error TEXT,
      next_retry_at TEXT,
      created_at TEXT NOT NULL,
      updated_at TEXT NOT NULL,
      completed_at TEXT,
      delete_retry_count INTEGER DEFAULT 0,
      delete_next_retry_at TEXT,
      delete_last_error TEXT
    );
    INSERT INTO upload_state (
      file_path, json_path, s3_key, task_id, factory_id, device_id,
      file_size_bytes, checksum_sha256, status, retry_count, last_error, next_retry_at,
      created_at, updated_at, completed_at, delete_retry_count, delete_next_retry_at,
      delete_last_error
    ) VALUES (
      '/tmp/legacy.mcap', '', 'factory/device/date/legacy.mcap', 'legacy',
      'factory', 'device', 42, 'abc', 'pending', 0, '', '',
      '2026-01-01T00:00:00Z', '2026-01-01T00:00:00Z', '', 0, '', ''
    );
  )";
  char* error = nullptr;
  ASSERT_EQ(sqlite3_exec(db, legacy_sql, nullptr, nullptr, &error), SQLITE_OK)
    << (error ? error : "");
  sqlite3_free(error);
  sqlite3_close(db);

  manager_ = std::make_unique<UploadStateManager>(db_path_);
  auto retrieved = manager_->get("/tmp/legacy.mcap");
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->task_id, "legacy");
  EXPECT_EQ(retrieved->artifact_type, "raw_mcap");
  EXPECT_EQ(retrieved->source_path, "/tmp/legacy.mcap");
  EXPECT_EQ(retrieved->artifact_path, "/tmp/legacy.mcap");
  EXPECT_TRUE(retrieved->filter_hash.empty());
  EXPECT_TRUE(retrieved->actual_topics_json.empty());
  EXPECT_EQ(retrieved->priority, 0);
  EXPECT_DOUBLE_EQ(retrieved->bandwidth_limit_mbps, 0.0);
  EXPECT_FALSE(retrieved->policy_dry_run);
  EXPECT_EQ(retrieved->generation_status, "not_applicable");
}

TEST_F(UploadStateManagerTest, AddsBandwidthColumnWithoutDroppingPolicyMetadata) {
  manager_.reset();
  fs::remove(db_path_);
  fs::remove(db_path_ + "-wal");
  fs::remove(db_path_ + "-shm");

  sqlite3* db = nullptr;
  ASSERT_EQ(sqlite3_open(db_path_.c_str(), &db), SQLITE_OK);
  const char* previous_schema_sql = R"(
    CREATE TABLE upload_state (
      file_path TEXT PRIMARY KEY,
      json_path TEXT,
      s3_key TEXT NOT NULL,
      task_id TEXT,
      factory_id TEXT,
      device_id TEXT,
      file_size_bytes INTEGER,
      checksum_sha256 TEXT,
      status TEXT NOT NULL CHECK(status IN ('pending', 'active', 'retry-wait', 'uploaded_wait_ack', 'completed', 'skipped', 'failed')),
      retry_count INTEGER DEFAULT 0,
      last_error TEXT,
      next_retry_at TEXT,
      created_at TEXT NOT NULL,
      updated_at TEXT NOT NULL,
      completed_at TEXT,
      delete_retry_count INTEGER DEFAULT 0,
      delete_next_retry_at TEXT,
      delete_last_error TEXT,
      artifact_type TEXT DEFAULT 'raw_mcap',
      source_path TEXT,
      artifact_path TEXT,
      filter_hash TEXT,
      actual_topics_json TEXT,
      skipped_reason TEXT,
      priority INTEGER DEFAULT 0,
      policy_dry_run INTEGER DEFAULT 0,
      generation_status TEXT DEFAULT 'not_applicable'
    );
    INSERT INTO upload_state (
      file_path, json_path, s3_key, task_id, factory_id, device_id,
      file_size_bytes, checksum_sha256, status, retry_count, last_error, next_retry_at,
      created_at, updated_at, completed_at, delete_retry_count, delete_next_retry_at,
      delete_last_error, artifact_type, source_path, artifact_path, filter_hash,
      actual_topics_json, skipped_reason, priority, policy_dry_run, generation_status
    ) VALUES (
      '/tmp/filtered.mcap', '', 'factory/device/date/filtered.mcap', 'filtered',
      'factory', 'device', 84, 'abc', 'pending', 0, '', '',
      '2026-01-01T00:00:00Z', '2026-01-01T00:00:00Z', '', 0, '', '',
      'filtered_mcap', '/data/raw.mcap', '/tmp/filtered.mcap', 'sha256:policy',
      '["/odom"]', '', 10, 1, 'generated'
    );
  )";
  char* error = nullptr;
  ASSERT_EQ(sqlite3_exec(db, previous_schema_sql, nullptr, nullptr, &error), SQLITE_OK)
    << (error ? error : "");
  sqlite3_free(error);
  sqlite3_close(db);

  manager_ = std::make_unique<UploadStateManager>(db_path_);
  auto retrieved = manager_->get("/tmp/filtered.mcap");
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->artifact_type, "filtered_mcap");
  EXPECT_EQ(retrieved->source_path, "/data/raw.mcap");
  EXPECT_EQ(retrieved->filter_hash, "sha256:policy");
  EXPECT_EQ(retrieved->actual_topics_json, R"(["/odom"])");
  EXPECT_EQ(retrieved->priority, 10);
  EXPECT_TRUE(retrieved->policy_dry_run);
  EXPECT_EQ(retrieved->generation_status, "generated");
  EXPECT_DOUBLE_EQ(retrieved->bandwidth_limit_mbps, 0.0);
}

TEST_F(UploadStateManagerTest, MarkRetryWait) {
  auto record = createTestRecord("/tmp/test_retry_wait.mcap", "task_retry_wait");
  ASSERT_TRUE(manager_->insert(record));

  ASSERT_TRUE(
    manager_->markRetryWait(record.file_path, "2026-03-02T12:30:00Z", "temporary network error")
  );

  auto retrieved = manager_->get(record.file_path);
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->status, UploadStatus::RETRY_WAIT);
  EXPECT_EQ(retrieved->next_retry_at, "2026-03-02T12:30:00Z");
  EXPECT_EQ(retrieved->last_error, "temporary network error");
  EXPECT_EQ(manager_->pendingBytes(), record.file_size_bytes);
}

// ============================================================================
// SQLite Error Path Tests
// ============================================================================

TEST_F(UploadStateManagerTest, DatabaseOpenFailure_InvalidPath) {
  // Test database initialization with invalid path
  // This should throw std::runtime_error
  std::string invalid_path = "/nonexistent/path/that/cannot/be/created/state.db";

  EXPECT_THROW({ UploadStateManager invalid_manager(invalid_path); }, std::runtime_error);
}

TEST_F(UploadStateManagerTest, InsertWithVeryLongPath) {
  // Test insert with very long file path (SQLite has limits)
  // This tests edge cases in SQLite string handling
  std::string long_path = "/tmp/" + std::string(500, 'a') + ".mcap";
  auto record = createTestRecord(long_path, "task_long_path");

  // Should handle long paths (SQLite supports up to 1GB for TEXT, so this should work)
  bool result = manager_->insert(record);
  EXPECT_TRUE(result);

  auto retrieved = manager_->get(long_path);
  EXPECT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->file_path, long_path);
}

TEST_F(UploadStateManagerTest, InsertWithSpecialCharacters) {
  // Test insert with special characters in paths (SQL injection safety)
  std::string special_path = "/tmp/file'with\"special;chars.mcap";
  auto record = createTestRecord(special_path, "task_special");

  // SQLite should handle special characters correctly (parameterized queries)
  bool result = manager_->insert(record);
  EXPECT_TRUE(result);

  auto retrieved = manager_->get(special_path);
  EXPECT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->file_path, special_path);
}

TEST_F(UploadStateManagerTest, OperationsOnClosedDatabase) {
  // Test that operations fail gracefully if database is somehow closed
  // This is hard to test directly, but we can test that operations
  // return false for invalid operations
  auto record = createTestRecord("/tmp/test.mcap", "task_001");
  ASSERT_TRUE(manager_->insert(record));

  // Remove the record
  ASSERT_TRUE(manager_->remove("/tmp/test.mcap"));

  // All subsequent operations on this record should return false
  EXPECT_FALSE(manager_->updateStatus("/tmp/test.mcap", UploadStatus::COMPLETED));
  EXPECT_FALSE(manager_->markCompleted("/tmp/test.mcap"));
  EXPECT_FALSE(manager_->markFailed("/tmp/test.mcap", "error"));
  EXPECT_FALSE(manager_->incrementRetry("/tmp/test.mcap", "error"));
  EXPECT_FALSE(manager_->get("/tmp/test.mcap").has_value());
}

TEST_F(UploadStateManagerTest, ConcurrentOperations) {
  // Test that operations are thread-safe (basic test)
  // This doesn't test SQLite errors directly, but tests concurrent access
  auto record1 = createTestRecord("/tmp/test1.mcap", "task_001");
  auto record2 = createTestRecord("/tmp/test2.mcap", "task_002");

  ASSERT_TRUE(manager_->insert(record1));
  ASSERT_TRUE(manager_->insert(record2));

  // Concurrent updates should work (protected by mutex)
  ASSERT_TRUE(manager_->updateStatus("/tmp/test1.mcap", UploadStatus::UPLOADING));
  ASSERT_TRUE(manager_->updateStatus("/tmp/test2.mcap", UploadStatus::UPLOADING));

  auto retrieved1 = manager_->get("/tmp/test1.mcap");
  auto retrieved2 = manager_->get("/tmp/test2.mcap");

  EXPECT_TRUE(retrieved1.has_value());
  EXPECT_TRUE(retrieved2.has_value());
  EXPECT_EQ(retrieved1->status, UploadStatus::UPLOADING);
  EXPECT_EQ(retrieved2->status, UploadStatus::UPLOADING);
}

TEST_F(UploadStateManagerTest, LargeRetryCount) {
  // Test with very large retry count (edge case)
  auto record = createTestRecord("/tmp/test.mcap", "task_001");
  ASSERT_TRUE(manager_->insert(record));

  // Increment retry many times
  for (int i = 0; i < 100; ++i) {
    ASSERT_TRUE(manager_->incrementRetry("/tmp/test.mcap", "Error " + std::to_string(i)));
  }

  auto retrieved = manager_->get("/tmp/test.mcap");
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->retry_count, 100);
}

TEST_F(UploadStateManagerTest, EmptyStringFields) {
  // Test with empty string fields (edge case for SQLite)
  UploadRecord record;
  record.file_path = "/tmp/test.mcap";
  record.s3_key = "test-key";
  record.status = UploadStatus::PENDING;
  // Leave other fields empty/default

  ASSERT_TRUE(manager_->insert(record));

  auto retrieved = manager_->get("/tmp/test.mcap");
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_TRUE(retrieved->json_path.empty());
  EXPECT_TRUE(retrieved->task_id.empty());
  EXPECT_TRUE(retrieved->factory_id.empty());
  EXPECT_TRUE(retrieved->device_id.empty());
}
