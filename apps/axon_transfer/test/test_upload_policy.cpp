// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#include <gtest/gtest.h>
#include <mcap/reader.hpp>

#include <chrono>
#include <filesystem>
#include <string>
#include <vector>

#include "mcap_writer_wrapper.hpp"
#include "upload_policy.hpp"

namespace fs = std::filesystem;

namespace axon {
namespace transfer {
namespace {

class UploadPolicyTest : public ::testing::Test {
protected:
  void SetUp() override {
    test_dir_ = fs::temp_directory_path() /
                ("axon_transfer_policy_test_" +
                 std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(test_dir_);
  }

  void TearDown() override {
    std::error_code ec;
    fs::remove_all(test_dir_, ec);
  }

  std::string create_test_mcap(const std::string& filename) {
    const auto path = (test_dir_ / filename).string();
    axon::mcap_wrapper::McapWriterWrapper writer;
    axon::mcap_wrapper::McapWriterOptions options;
    options.compression = axon::mcap_wrapper::Compression::None;
    EXPECT_TRUE(writer.open(path, options)) << writer.get_last_error();

    const auto odom_schema =
      writer.register_schema("nav_msgs/msg/Odometry", "ros2msg", "string child_frame_id");
    const auto path_schema =
      writer.register_schema("nav_msgs/msg/Path", "ros2msg", "geometry_msgs/PoseStamped[] poses");
    const auto image_schema =
      writer.register_schema("sensor_msgs/msg/Image", "ros2msg", "uint32 height");
    const auto debug_schema =
      writer.register_schema("sensor_msgs/msg/PointCloud2", "ros2msg", "uint32 height");
    EXPECT_NE(odom_schema, 0);
    EXPECT_NE(path_schema, 0);
    EXPECT_NE(image_schema, 0);
    EXPECT_NE(debug_schema, 0);

    const auto odom_channel = writer.register_channel("/odom", "cdr", odom_schema);
    const auto path_channel = writer.register_channel("/nav/path", "cdr", path_schema);
    const auto image_channel = writer.register_channel("/camera/image", "cdr", image_schema);
    const auto debug_channel =
      writer.register_channel("/debug/raw_pointcloud", "cdr", debug_schema);
    EXPECT_NE(odom_channel, 0);
    EXPECT_NE(path_channel, 0);
    EXPECT_NE(image_channel, 0);
    EXPECT_NE(debug_channel, 0);

    const std::string payload = "x";
    EXPECT_TRUE(writer.write(odom_channel, 1, 1, payload.data(), payload.size()));
    EXPECT_TRUE(writer.write(path_channel, 2, 2, payload.data(), payload.size()));
    EXPECT_TRUE(writer.write(image_channel, 3, 3, payload.data(), payload.size()));
    EXPECT_TRUE(writer.write(debug_channel, 4, 4, payload.data(), payload.size()));
    writer.close();
    return path;
  }

  fs::path test_dir_;
};

UploadPolicyConfig make_enabled_policy() {
  UploadPolicyConfig policy;
  policy.enabled = true;
  policy.dry_run = true;

  PolicyRuleConfig low_priority;
  low_priority.name = "camera-fallback";
  low_priority.priority = 1;
  low_priority.topics.include_exact = {"/camera/image"};
  policy.rules.push_back(low_priority);

  PolicyRuleConfig high_priority;
  high_priority.name = "navigation-core";
  high_priority.priority = 10;
  high_priority.topics.include_exact = {"/odom"};
  high_priority.topics.include_regex = {"^/nav/.*"};
  high_priority.topics.exclude_regex = {"^/debug/.*"};
  high_priority.message_types.include_regex = {"^nav_msgs/msg/.*"};
  high_priority.bandwidth_limit_mbps = 6.0;
  policy.rules.push_back(high_priority);

  return policy;
}

std::size_t count_mcap_messages(const std::string& path) {
  mcap::McapReader reader;
  EXPECT_TRUE(reader.open(path).ok());
  std::size_t count = 0;
  for (const auto& view : reader.readMessages()) {
    (void)view;
    ++count;
  }
  return count;
}

}  // namespace

TEST_F(UploadPolicyTest, ReadMcapTopicInfoExtractsTopicsAndTypes) {
  const auto path = create_test_mcap("topics.mcap");

  std::string error;
  const auto topics = read_mcap_topic_info(path, &error);

  EXPECT_TRUE(error.empty()) << error;
  ASSERT_EQ(topics.size(), 4);
  EXPECT_EQ(topics[0], (McapTopicInfo{"/camera/image", "sensor_msgs/msg/Image", "cdr"}));
  EXPECT_EQ(
    topics[1], (McapTopicInfo{"/debug/raw_pointcloud", "sensor_msgs/msg/PointCloud2", "cdr"})
  );
  EXPECT_EQ(topics[2], (McapTopicInfo{"/nav/path", "nav_msgs/msg/Path", "cdr"}));
  EXPECT_EQ(topics[3], (McapTopicInfo{"/odom", "nav_msgs/msg/Odometry", "cdr"}));
}

TEST_F(UploadPolicyTest, DisabledPolicyPreservesLegacySelection) {
  const std::vector<McapTopicInfo> topics = {
    {"/odom", "nav_msgs/msg/Odometry", "cdr"},
    {"/camera/image", "sensor_msgs/msg/Image", "cdr"},
  };

  UploadPolicyConfig policy;
  const auto result = evaluate_upload_policy(policy, topics);

  EXPECT_FALSE(result.policy_enabled);
  EXPECT_TRUE(result.selected);
  EXPECT_EQ(result.actual_topics, topics);
  EXPECT_TRUE(result.rule_name.empty());
  EXPECT_TRUE(result.skipped_reason.empty());
}

TEST_F(UploadPolicyTest, EvaluatePolicySelectsHighestPriorityMatchingRule) {
  const auto path = create_test_mcap("policy.mcap");
  std::string error;
  const auto topics = read_mcap_topic_info(path, &error);
  ASSERT_TRUE(error.empty()) << error;

  const auto result = evaluate_upload_policy(make_enabled_policy(), topics);

  EXPECT_TRUE(result.policy_enabled);
  EXPECT_TRUE(result.dry_run);
  EXPECT_TRUE(result.selected);
  EXPECT_EQ(result.rule_name, "navigation-core");
  EXPECT_EQ(result.priority, 10);
  EXPECT_DOUBLE_EQ(result.bandwidth_limit_mbps, 6.0);
  ASSERT_EQ(result.actual_topics.size(), 2);
  EXPECT_EQ(result.actual_topics[0], (McapTopicInfo{"/nav/path", "nav_msgs/msg/Path", "cdr"}));
  EXPECT_EQ(result.actual_topics[1], (McapTopicInfo{"/odom", "nav_msgs/msg/Odometry", "cdr"}));
  EXPECT_TRUE(result.skipped_reason.empty());
}

TEST_F(UploadPolicyTest, EvaluatePolicySkipsEmptyFilterResult) {
  UploadPolicyConfig policy;
  policy.enabled = true;
  PolicyRuleConfig rule;
  rule.name = "missing-topic";
  rule.priority = 10;
  rule.topics.include_exact = {"/does/not/exist"};
  policy.rules.push_back(rule);

  const std::vector<McapTopicInfo> topics = {
    {"/odom", "nav_msgs/msg/Odometry", "cdr"},
  };

  const auto result = evaluate_upload_policy(policy, topics);

  EXPECT_TRUE(result.policy_enabled);
  EXPECT_FALSE(result.selected);
  EXPECT_EQ(result.skipped_reason, "skipped_empty_filter_result");
  EXPECT_EQ(result.priority, 10);
  EXPECT_TRUE(result.actual_topics.empty());
}

TEST_F(UploadPolicyTest, EvaluatePolicyReportsInvalidRegex) {
  UploadPolicyConfig policy;
  policy.enabled = true;
  PolicyRuleConfig rule;
  rule.name = "bad-regex";
  rule.priority = 10;
  rule.topics.include_regex = {"["};
  policy.rules.push_back(rule);

  const std::vector<McapTopicInfo> topics = {
    {"/odom", "nav_msgs/msg/Odometry", "cdr"},
  };

  const auto result = evaluate_upload_policy(policy, topics);

  EXPECT_FALSE(result.selected);
  EXPECT_EQ(result.skipped_reason, "invalid_filter_regex");
  EXPECT_NE(result.error_message.find("topics.include_regex"), std::string::npos);
}

TEST_F(UploadPolicyTest, FilterHashIsStableForSamePolicy) {
  const auto policy = make_enabled_policy();

  const auto hash1 = compute_upload_policy_filter_hash(policy);
  const auto hash2 = compute_upload_policy_filter_hash(policy);

  EXPECT_FALSE(hash1.empty());
  EXPECT_EQ(hash1, hash2);
  EXPECT_EQ(hash1.rfind("sha256:", 0), 0);
}

TEST_F(UploadPolicyTest, ActualTopicsToJsonReturnsSortedUniqueTopicNames) {
  const std::vector<McapTopicInfo> topics = {
    {"/tf", "tf2_msgs/msg/TFMessage", "cdr"},
    {"/odom", "nav_msgs/msg/Odometry", "cdr"},
    {"/tf", "tf2_msgs/msg/TFMessage", "cdr"},
  };

  EXPECT_EQ(actual_topics_to_json(topics), R"(["/odom","/tf"])");
}

TEST_F(UploadPolicyTest, WriteFilteredMcapCopyKeepsSelectedTopicsOnly) {
  const auto source_path = create_test_mcap("source.mcap");
  std::string error;
  const auto topics = read_mcap_topic_info(source_path, &error);
  ASSERT_TRUE(error.empty()) << error;
  const auto evaluation = evaluate_upload_policy(make_enabled_policy(), topics);
  ASSERT_TRUE(evaluation.selected);

  const auto output_path = (test_dir_ / "staging" / "filtered.mcap").string();
  const auto result = write_filtered_mcap_copy(source_path, output_path, evaluation.actual_topics);

  EXPECT_TRUE(result.success) << result.error_message;
  EXPECT_TRUE(result.skipped_reason.empty());
  EXPECT_EQ(result.messages_written, 2);
  EXPECT_EQ(result.actual_topics, evaluation.actual_topics);
  EXPECT_TRUE(fs::exists(output_path));
  EXPECT_EQ(count_mcap_messages(output_path), 2);

  const auto filtered_topics = read_mcap_topic_info(output_path, &error);
  EXPECT_TRUE(error.empty()) << error;
  EXPECT_EQ(filtered_topics, evaluation.actual_topics);
}

TEST_F(UploadPolicyTest, WriteFilteredMcapCopySkipsEmptySelection) {
  const auto source_path = create_test_mcap("source-empty-selection.mcap");
  const auto output_path = (test_dir_ / "staging" / "empty.mcap").string();

  const auto result = write_filtered_mcap_copy(source_path, output_path, {});

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.skipped_reason, "skipped_empty_filter_result");
  EXPECT_TRUE(result.error_message.empty());
  EXPECT_FALSE(fs::exists(output_path));
}

}  // namespace transfer
}  // namespace axon
