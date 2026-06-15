// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#include "upload_policy.hpp"

#include <mcap/reader.hpp>
#include <mcap/writer.hpp>
#include <nlohmann/json.hpp>
#include <openssl/evp.h>

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace axon {
namespace transfer {

namespace {

bool topic_info_less(const McapTopicInfo& lhs, const McapTopicInfo& rhs) {
  if (lhs.topic != rhs.topic) {
    return lhs.topic < rhs.topic;
  }
  if (lhs.message_type != rhs.message_type) {
    return lhs.message_type < rhs.message_type;
  }
  return lhs.message_encoding < rhs.message_encoding;
}

std::string topic_info_key(const McapTopicInfo& info) {
  return info.topic + '\x1f' + info.message_type + '\x1f' + info.message_encoding;
}

bool contains_exact(const std::vector<std::string>& values, const std::string& candidate) {
  return std::find(values.begin(), values.end(), candidate) != values.end();
}

bool matches_any_regex(
  const std::vector<std::string>& patterns, const std::string& candidate,
  const std::string& field_name, std::string* error_message
) {
  for (const auto& pattern : patterns) {
    try {
      if (std::regex_match(candidate, std::regex(pattern))) {
        return true;
      }
    } catch (const std::regex_error& e) {
      if (error_message != nullptr) {
        *error_message =
          "invalid upload policy regex in " + field_name + " '" + pattern + "': " + e.what();
      }
      return false;
    }
  }
  return false;
}

bool validate_regex_patterns(
  const std::vector<std::string>& patterns, const std::string& field_name,
  std::string* error_message
) {
  for (const auto& pattern : patterns) {
    try {
      (void)std::regex(pattern);
    } catch (const std::regex_error& e) {
      if (error_message != nullptr) {
        *error_message =
          "invalid upload policy regex in " + field_name + " '" + pattern + "': " + e.what();
      }
      return false;
    }
  }
  return true;
}

bool validate_filter_regexes(
  const PolicyFilterSet& filter, const std::string& field_name, std::string* error_message
) {
  return validate_regex_patterns(
           filter.include_regex, field_name + ".include_regex", error_message
         ) &&
         validate_regex_patterns(
           filter.exclude_regex, field_name + ".exclude_regex", error_message
         );
}

bool filter_matches(
  const PolicyFilterSet& filter, const std::string& candidate, const std::string& field_name,
  std::string* error_message
) {
  const bool has_include = !filter.include_exact.empty() || !filter.include_regex.empty();
  bool included = !has_include || contains_exact(filter.include_exact, candidate);
  if (!included && matches_any_regex(
                     filter.include_regex, candidate, field_name + ".include_regex", error_message
                   )) {
    included = true;
  }
  if (error_message != nullptr && !error_message->empty()) {
    return false;
  }
  if (!included) {
    return false;
  }

  if (contains_exact(filter.exclude_exact, candidate)) {
    return false;
  }
  if (matches_any_regex(
        filter.exclude_regex, candidate, field_name + ".exclude_regex", error_message
      )) {
    return false;
  }
  return !(error_message != nullptr && !error_message->empty());
}

std::vector<McapTopicInfo> evaluate_rule_topics(
  const PolicyRuleConfig& rule, const std::vector<McapTopicInfo>& topics, std::string* error_message
) {
  std::vector<McapTopicInfo> selected;
  for (const auto& topic : topics) {
    if (!filter_matches(rule.topics, topic.topic, "topics", error_message)) {
      if (error_message != nullptr && !error_message->empty()) {
        return {};
      }
      continue;
    }
    if (!filter_matches(rule.message_types, topic.message_type, "message_types", error_message)) {
      if (error_message != nullptr && !error_message->empty()) {
        return {};
      }
      continue;
    }
    selected.push_back(topic);
  }
  return selected;
}

std::string mcap_status_message(const mcap::Status& status) {
  if (!status.message.empty()) {
    return status.message;
  }
  std::ostringstream out;
  out << "status code " << static_cast<int>(status.code);
  return out.str();
}

void remove_file_if_exists(const std::string& path) {
  std::error_code ec;
  std::filesystem::remove(path, ec);
}

bool ensure_parent_dir(const std::string& path, std::string* error_message) {
  const std::filesystem::path output_path(path);
  if (!output_path.has_parent_path()) {
    return true;
  }

  std::error_code ec;
  std::filesystem::create_directories(output_path.parent_path(), ec);
  if (ec) {
    if (error_message != nullptr) {
      *error_message = "failed to create filtered MCAP directory '" +
                       output_path.parent_path().string() + "': " + ec.message();
    }
    return false;
  }
  return true;
}

McapTopicInfo topic_info_for_channel(
  const mcap::Channel& channel, const std::unordered_map<mcap::SchemaId, mcap::SchemaPtr>& schemas
) {
  std::string message_type;
  const auto schema_it = schemas.find(channel.schemaId);
  if (schema_it != schemas.end() && schema_it->second) {
    message_type = schema_it->second->name;
  }
  return McapTopicInfo{channel.topic, message_type, channel.messageEncoding};
}

std::vector<McapTopicInfo> unique_sorted_topics(std::vector<McapTopicInfo> topics) {
  std::sort(topics.begin(), topics.end(), topic_info_less);
  topics.erase(std::unique(topics.begin(), topics.end()), topics.end());
  return topics;
}

nlohmann::json filter_set_to_json(const PolicyFilterSet& filter) {
  return {
    {"include_exact", filter.include_exact},
    {"include_regex", filter.include_regex},
    {"exclude_exact", filter.exclude_exact},
    {"exclude_regex", filter.exclude_regex},
  };
}

nlohmann::json policy_to_canonical_json(const UploadPolicyConfig& policy) {
  nlohmann::json rules = nlohmann::json::array();
  for (const auto& rule : policy.rules) {
    rules.push_back(
      {{"name", rule.name},
       {"priority", rule.priority},
       {"topics", filter_set_to_json(rule.topics)},
       {"message_types", filter_set_to_json(rule.message_types)},
       {"trigger",
        {{"on_task_complete", rule.trigger.on_task_complete},
         {"min_file_size_mb", rule.trigger.min_file_size_mb},
         {"interval_sec", rule.trigger.interval_sec}}},
       {"bandwidth_limit_mbps", rule.bandwidth_limit_mbps}}
    );
  }
  return {
    {"enabled", policy.enabled},
    {"dry_run", policy.dry_run},
    {"staging_dir", policy.staging_dir},
    {"rules", std::move(rules)},
  };
}

std::string sha256_hex(const std::string& value) {
  EVP_MD_CTX* context = EVP_MD_CTX_new();
  if (context == nullptr) {
    return "";
  }

  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned int digest_len = 0;
  const bool ok = EVP_DigestInit_ex(context, EVP_sha256(), nullptr) == 1 &&
                  EVP_DigestUpdate(context, value.data(), value.size()) == 1 &&
                  EVP_DigestFinal_ex(context, digest, &digest_len) == 1;
  EVP_MD_CTX_free(context);

  if (!ok) {
    return "";
  }

  std::ostringstream out;
  out << std::hex << std::setfill('0');
  for (unsigned int i = 0; i < digest_len; ++i) {
    out << std::setw(2) << static_cast<int>(digest[i]);
  }
  return out.str();
}

std::string sha256_file_hex(const std::string& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) {
    return "";
  }

  EVP_MD_CTX* context = EVP_MD_CTX_new();
  if (context == nullptr) {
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

nlohmann::json actual_topic_names_json(const std::vector<McapTopicInfo>& topics) {
  std::set<std::string> names;
  for (const auto& topic : topics) {
    names.insert(topic.topic);
  }

  nlohmann::json result = nlohmann::json::array();
  for (const auto& name : names) {
    result.push_back(name);
  }
  return result;
}

nlohmann::json filtered_topics_summary_json(
  const nlohmann::json& source_summary, const std::vector<McapTopicInfo>& actual_topics
) {
  std::set<std::string> selected_names;
  for (const auto& topic : actual_topics) {
    selected_names.insert(topic.topic);
  }

  nlohmann::json filtered = nlohmann::json::array();
  if (source_summary.is_array()) {
    for (const auto& entry : source_summary) {
      if (!entry.is_object() || !entry.contains("topic") || !entry["topic"].is_string()) {
        continue;
      }
      if (selected_names.find(entry["topic"].get<std::string>()) != selected_names.end()) {
        filtered.push_back(entry);
      }
    }
  }

  if (!filtered.empty()) {
    return filtered;
  }

  for (const auto& topic : actual_topics) {
    nlohmann::json entry = {
      {"topic", topic.topic},
      {"message_type", topic.message_type},
      {"message_encoding", topic.message_encoding}
    };
    filtered.push_back(std::move(entry));
  }
  return filtered;
}

uint64_t message_count_from_summary(const nlohmann::json& topics_summary, uint64_t fallback) {
  if (!topics_summary.is_array()) {
    return fallback;
  }

  uint64_t total = 0;
  bool found_count = false;
  for (const auto& entry : topics_summary) {
    if (!entry.is_object() || !entry.contains("message_count") ||
        !entry["message_count"].is_number_unsigned()) {
      continue;
    }
    total += entry["message_count"].get<uint64_t>();
    found_count = true;
  }
  return found_count ? total : fallback;
}

}  // namespace

std::vector<McapTopicInfo> read_mcap_topic_info(
  const std::string& mcap_path, std::string* error_message
) {
  if (error_message != nullptr) {
    error_message->clear();
  }

  mcap::McapReader reader;
  auto status = reader.open(mcap_path);
  if (!status.ok()) {
    if (error_message != nullptr) {
      *error_message =
        "failed to open MCAP file '" + mcap_path + "': " + mcap_status_message(status);
    }
    return {};
  }

  status = reader.readSummary(mcap::ReadSummaryMethod::AllowFallbackScan);
  if (!status.ok()) {
    if (error_message != nullptr) {
      *error_message =
        "failed to read MCAP summary for '" + mcap_path + "': " + mcap_status_message(status);
    }
    return {};
  }

  const auto schemas = reader.schemas();
  std::vector<McapTopicInfo> topics;
  for (const auto& [channel_id, channel] : reader.channels()) {
    (void)channel_id;
    if (!channel) {
      continue;
    }

    topics.push_back(topic_info_for_channel(*channel, schemas));
  }

  return unique_sorted_topics(std::move(topics));
}

PolicyEvaluationResult evaluate_upload_policy(
  const UploadPolicyConfig& policy, const std::vector<McapTopicInfo>& topics
) {
  return evaluate_upload_policy(policy, topics, nullptr);
}

PolicyEvaluationResult evaluate_upload_policy(
  const UploadPolicyConfig& policy, const std::vector<McapTopicInfo>& topics,
  const std::function<bool(const PolicyRuleConfig&)>& rule_trigger_ready
) {
  PolicyEvaluationResult result;
  result.policy_enabled = policy.enabled;
  result.dry_run = policy.dry_run;

  if (!policy.enabled) {
    result.selected = true;
    result.actual_topics = topics;
    return result;
  }

  if (policy.rules.empty()) {
    result.skipped_reason = "skipped_no_policy_rules";
    return result;
  }

  std::vector<std::size_t> order(policy.rules.size());
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), [&policy](std::size_t lhs, std::size_t rhs) {
    return policy.rules[lhs].priority > policy.rules[rhs].priority;
  });
  if (!order.empty()) {
    result.priority = policy.rules[order.front()].priority;
  }

  bool trigger_deferred = false;
  for (const auto index : order) {
    const auto& rule = policy.rules[index];
    std::string error;
    if (!validate_filter_regexes(rule.topics, "topics", &error) ||
        !validate_filter_regexes(rule.message_types, "message_types", &error)) {
      result.skipped_reason = "invalid_filter_regex";
      result.error_message = error;
      return result;
    }

    auto selected_topics = evaluate_rule_topics(rule, topics, &error);
    if (!error.empty()) {
      result.skipped_reason = "invalid_filter_regex";
      result.error_message = error;
      return result;
    }
    if (selected_topics.empty()) {
      continue;
    }
    if (rule_trigger_ready && !rule_trigger_ready(rule)) {
      trigger_deferred = true;
      continue;
    }

    result.selected = true;
    result.rule_name = rule.name;
    result.priority = rule.priority;
    result.bandwidth_limit_mbps = rule.bandwidth_limit_mbps;
    result.trigger = rule.trigger;
    result.actual_topics = std::move(selected_topics);
    return result;
  }

  if (trigger_deferred) {
    result.trigger_deferred = true;
    result.skipped_reason = "policy_trigger_not_satisfied";
    return result;
  }

  result.skipped_reason = "skipped_empty_filter_result";
  return result;
}

std::string compute_upload_policy_filter_hash(const UploadPolicyConfig& policy) {
  const auto canonical = policy_to_canonical_json(policy).dump();
  const auto digest = sha256_hex(canonical);
  return digest.empty() ? "" : "sha256:" + digest;
}

std::string actual_topics_to_json(const std::vector<McapTopicInfo>& topics) {
  std::set<std::string> names;
  for (const auto& topic : topics) {
    names.insert(topic.topic);
  }

  nlohmann::json actual_topics = nlohmann::json::array();
  for (const auto& name : names) {
    actual_topics.push_back(name);
  }
  return actual_topics.dump();
}

FilteredMcapWriteResult write_filtered_mcap_copy(
  const std::string& source_path, const std::string& output_path,
  const std::vector<McapTopicInfo>& selected_topics
) {
  FilteredMcapWriteResult result;
  result.source_path = source_path;
  result.output_path = output_path;

  if (selected_topics.empty()) {
    result.skipped_reason = "skipped_empty_filter_result";
    remove_file_if_exists(output_path);
    return result;
  }

  std::unordered_set<std::string> selected_keys;
  for (const auto& topic : selected_topics) {
    selected_keys.insert(topic_info_key(topic));
  }

  mcap::McapReader reader;
  auto status = reader.open(source_path);
  if (!status.ok()) {
    result.error_message =
      "failed to open source MCAP file '" + source_path + "': " + mcap_status_message(status);
    return result;
  }

  status = reader.readSummary(mcap::ReadSummaryMethod::AllowFallbackScan);
  if (!status.ok()) {
    result.error_message =
      "failed to read source MCAP summary '" + source_path + "': " + mcap_status_message(status);
    return result;
  }

  if (!ensure_parent_dir(output_path, &result.error_message)) {
    return result;
  }

  std::string profile = "ros2";
  std::string library = "axon-transfer filtered";
  if (reader.header()) {
    if (!reader.header()->profile.empty()) {
      profile = reader.header()->profile;
    }
    if (!reader.header()->library.empty()) {
      library = reader.header()->library;
    }
  }

  mcap::McapWriterOptions writer_options(profile);
  writer_options.library = library;
  writer_options.compression = mcap::Compression::None;

  mcap::McapWriter writer;
  status = writer.open(output_path, writer_options);
  if (!status.ok()) {
    result.error_message =
      "failed to open filtered MCAP file '" + output_path + "': " + mcap_status_message(status);
    return result;
  }

  const auto schemas = reader.schemas();
  std::unordered_map<mcap::SchemaId, mcap::SchemaId> schema_id_map;
  std::unordered_map<mcap::ChannelId, mcap::ChannelId> channel_id_map;
  std::unordered_map<mcap::ChannelId, McapTopicInfo> selected_channel_topics;

  for (const auto& [channel_id, channel] : reader.channels()) {
    (void)channel_id;
    if (!channel) {
      continue;
    }
    const auto info = topic_info_for_channel(*channel, schemas);
    if (selected_keys.find(topic_info_key(info)) == selected_keys.end()) {
      continue;
    }

    mcap::SchemaId output_schema_id = 0;
    if (channel->schemaId != 0) {
      const auto mapped_schema = schema_id_map.find(channel->schemaId);
      if (mapped_schema != schema_id_map.end()) {
        output_schema_id = mapped_schema->second;
      } else {
        const auto schema_it = schemas.find(channel->schemaId);
        if (schema_it == schemas.end() || !schema_it->second) {
          writer.terminate();
          remove_file_if_exists(output_path);
          result.error_message = "selected MCAP channel references missing schema id " +
                                 std::to_string(channel->schemaId);
          return result;
        }
        mcap::Schema output_schema = *schema_it->second;
        const auto source_schema_id = output_schema.id;
        writer.addSchema(output_schema);
        output_schema_id = output_schema.id;
        schema_id_map[source_schema_id] = output_schema_id;
      }
    }

    mcap::Channel output_channel(
      channel->topic, channel->messageEncoding, output_schema_id, channel->metadata
    );
    writer.addChannel(output_channel);
    channel_id_map[channel->id] = output_channel.id;
    selected_channel_topics[channel->id] = info;
  }

  if (channel_id_map.empty()) {
    writer.terminate();
    remove_file_if_exists(output_path);
    result.skipped_reason = "skipped_empty_filter_result";
    return result;
  }

  std::string read_error;
  std::unordered_set<mcap::ChannelId> written_source_channels;
  auto messages = reader.readMessages([&read_error](const mcap::Status& read_status) {
    if (!read_status.ok() && read_error.empty()) {
      read_error = mcap_status_message(read_status);
    }
  });

  for (const auto& view : messages) {
    const auto channel_it = channel_id_map.find(view.message.channelId);
    if (channel_it == channel_id_map.end()) {
      continue;
    }

    mcap::Message output_message = view.message;
    output_message.channelId = channel_it->second;
    status = writer.write(output_message);
    if (!status.ok()) {
      writer.terminate();
      remove_file_if_exists(output_path);
      result.error_message =
        "failed to write filtered MCAP message: " + mcap_status_message(status);
      return result;
    }

    ++result.messages_written;
    written_source_channels.insert(view.message.channelId);
  }

  if (!read_error.empty()) {
    writer.terminate();
    remove_file_if_exists(output_path);
    result.error_message = "failed to read source MCAP messages: " + read_error;
    return result;
  }

  if (result.messages_written == 0) {
    writer.terminate();
    remove_file_if_exists(output_path);
    result.skipped_reason = "skipped_empty_filter_result";
    return result;
  }

  writer.close();
  result.success = true;
  for (const auto source_channel_id : written_source_channels) {
    const auto info_it = selected_channel_topics.find(source_channel_id);
    if (info_it != selected_channel_topics.end()) {
      result.actual_topics.push_back(info_it->second);
    }
  }
  result.actual_topics = unique_sorted_topics(std::move(result.actual_topics));
  return result;
}

FilteredMcapWriteResult inspect_reusable_filtered_mcap_copy(
  const std::string& output_path, const std::vector<McapTopicInfo>& expected_topics
) {
  FilteredMcapWriteResult result;
  result.output_path = output_path;

  std::error_code ec;
  if (!std::filesystem::is_regular_file(output_path, ec)) {
    return result;
  }

  std::string topic_error;
  auto actual_topics = read_mcap_topic_info(output_path, &topic_error);
  if (!topic_error.empty()) {
    result.error_message = topic_error;
    return result;
  }

  auto expected_sorted = unique_sorted_topics(expected_topics);
  if (actual_topics != expected_sorted) {
    result.error_message = "existing filtered MCAP topics do not match current policy";
    return result;
  }

  mcap::McapReader reader;
  auto status = reader.open(output_path);
  if (!status.ok()) {
    result.error_message =
      "failed to open existing filtered MCAP '" + output_path + "': " + mcap_status_message(status);
    return result;
  }

  std::string read_error;
  auto messages = reader.readMessages([&read_error](const mcap::Status& read_status) {
    if (!read_status.ok() && read_error.empty()) {
      read_error = mcap_status_message(read_status);
    }
  });
  for (const auto& view : messages) {
    (void)view;
    ++result.messages_written;
  }

  if (!read_error.empty()) {
    result.error_message = "failed to read existing filtered MCAP messages: " + read_error;
    return result;
  }
  if (result.messages_written == 0) {
    result.skipped_reason = "skipped_empty_filter_result";
    return result;
  }

  result.success = true;
  result.actual_topics = std::move(actual_topics);
  return result;
}

FilteredSidecarWriteResult write_filtered_sidecar_copy(
  const std::string& source_sidecar_path, const std::string& output_sidecar_path,
  const std::string& source_mcap_path, const std::string& artifact_mcap_path,
  const std::string& upload_mcap_filename, const std::vector<McapTopicInfo>& actual_topics,
  const std::string& filter_hash, const std::string& rule_name, int priority,
  double bandwidth_limit_mbps, uint64_t messages_written
) {
  FilteredSidecarWriteResult result;

  if (source_sidecar_path.empty()) {
    result.success = true;
    return result;
  }

  result.output_path = output_sidecar_path;
  if (output_sidecar_path.empty()) {
    result.error_message = "filtered sidecar output path is empty";
    return result;
  }

  std::ifstream input(source_sidecar_path);
  if (!input) {
    result.error_message = "failed to open source sidecar '" + source_sidecar_path + "'";
    return result;
  }

  nlohmann::json sidecar = nlohmann::json::parse(input, nullptr, false);
  if (sidecar.is_discarded()) {
    result.error_message = "failed to parse source sidecar '" + source_sidecar_path + "'";
    return result;
  }
  if (!sidecar.is_object()) {
    result.error_message = "source sidecar root must be a JSON object";
    return result;
  }

  std::error_code size_ec;
  const auto artifact_size = std::filesystem::file_size(artifact_mcap_path, size_ec);
  if (size_ec) {
    result.error_message =
      "failed to stat filtered MCAP '" + artifact_mcap_path + "': " + size_ec.message();
    return result;
  }

  const auto checksum = sha256_file_hex(artifact_mcap_path);
  if (checksum.empty()) {
    result.error_message = "failed to compute filtered MCAP checksum '" + artifact_mcap_path + "'";
    return result;
  }

  const auto topics_summary = filtered_topics_summary_json(
    sidecar.value("topics_summary", nlohmann::json::array()), actual_topics
  );
  const auto actual_topics_json = actual_topic_names_json(actual_topics);

  sidecar["mcap_file"] = upload_mcap_filename.empty()
                           ? std::filesystem::path(artifact_mcap_path).filename().string()
                           : upload_mcap_filename;
  sidecar["topics_summary"] = topics_summary;
  if (!sidecar.contains("recording") || !sidecar["recording"].is_object()) {
    sidecar["recording"] = nlohmann::json::object();
  }
  sidecar["recording"]["topics_recorded"] = actual_topics_json;
  sidecar["recording"]["message_count"] =
    message_count_from_summary(topics_summary, messages_written);
  sidecar["recording"]["file_size_bytes"] = artifact_size;
  sidecar["recording"]["checksum_sha256"] = checksum;
  sidecar["upload_policy"] = {
    {"artifact_type", "filtered_mcap"},
    {"source_mcap_file", std::filesystem::path(source_mcap_path).filename().string()},
    {"source_path", source_mcap_path},
    {"artifact_mcap_file", std::filesystem::path(artifact_mcap_path).filename().string()},
    {"filter_hash", filter_hash.empty() ? nlohmann::json(nullptr) : nlohmann::json(filter_hash)},
    {"rule_name", rule_name.empty() ? nlohmann::json(nullptr) : nlohmann::json(rule_name)},
    {"priority", priority},
    {"bandwidth_limit_mbps", bandwidth_limit_mbps},
    {"actual_topics", actual_topics_json},
    {"messages_written", messages_written}
  };

  if (!ensure_parent_dir(output_sidecar_path, &result.error_message)) {
    return result;
  }

  const std::filesystem::path tmp_path =
    std::filesystem::path(output_sidecar_path).string() + ".tmp";
  try {
    std::ofstream output(tmp_path);
    if (!output) {
      result.error_message =
        "failed to open filtered sidecar temp file '" + tmp_path.string() + "'";
      return result;
    }
    output << sidecar.dump(2);
    output.close();
    if (!output) {
      result.error_message = "failed to write filtered sidecar '" + tmp_path.string() + "'";
      remove_file_if_exists(tmp_path.string());
      return result;
    }

    std::filesystem::rename(tmp_path, output_sidecar_path);
    result.success = true;
    return result;
  } catch (const std::exception& e) {
    remove_file_if_exists(tmp_path.string());
    result.error_message =
      "failed to write filtered sidecar '" + output_sidecar_path + "': " + e.what();
    return result;
  }
}

}  // namespace transfer
}  // namespace axon
