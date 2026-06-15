// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#include <gtest/gtest.h>

#include "../../src/config/callback_allowlist.hpp"

using namespace axon::recorder;

TEST(CallbackAllowlistTest, EmptyPolicyAllowsExistingCallbackUrls) {
  CallbackAllowlistConfig allowlist;
  TaskConfig task;
  task.start_callback_url = "http://unlisted.local/api/start";
  task.finish_callback_url = "https://other.local/finish";

  std::string error;
  EXPECT_TRUE(validate_task_callbacks_against_allowlist(task, allowlist, &error));
  EXPECT_TRUE(error.empty());
}

TEST(CallbackAllowlistTest, AllowsMatchingHostAndPathPrefix) {
  CallbackAllowlistConfig allowlist;
  allowlist.allowed_hosts = {"keystone.local", "ops.local:18080"};
  allowlist.allowed_path_prefixes = {"/api/axon/callbacks/"};

  TaskConfig task;
  task.start_callback_url = "http://keystone.local/api/axon/callbacks/start";
  task.finish_callback_url = "http://ops.local:18080/api/axon/callbacks/finish";

  std::string error;
  EXPECT_TRUE(validate_task_callbacks_against_allowlist(task, allowlist, &error));
  EXPECT_TRUE(error.empty());
}

TEST(CallbackAllowlistTest, HostOnlyRuleIgnoresCallbackPort) {
  CallbackAllowlistConfig allowlist;
  allowlist.allowed_hosts = {"keystone.local"};

  TaskConfig task;
  task.start_callback_url = "http://keystone.local:19090/recorder/start";

  std::string error;
  EXPECT_TRUE(validate_task_callbacks_against_allowlist(task, allowlist, &error));
}

TEST(CallbackAllowlistTest, HostWithPortRequiresExactCallbackPort) {
  CallbackAllowlistConfig allowlist;
  allowlist.allowed_hosts = {"keystone.local:9443"};

  TaskConfig task;
  task.start_callback_url = "https://keystone.local:9444/api/axon/callbacks/start";

  std::string error;
  EXPECT_FALSE(validate_task_callbacks_against_allowlist(task, allowlist, &error));
  EXPECT_NE(error.find("host rejected"), std::string::npos);
  EXPECT_NE(error.find("keystone.local:9444"), std::string::npos);
}

TEST(CallbackAllowlistTest, RejectsUnlistedHost) {
  CallbackAllowlistConfig allowlist;
  allowlist.allowed_hosts = {"keystone.local"};

  TaskConfig task;
  task.start_callback_url = "http://evil.local/api/axon/callbacks/start";

  std::string error;
  EXPECT_FALSE(validate_task_callbacks_against_allowlist(task, allowlist, &error));
  EXPECT_NE(error.find("host rejected"), std::string::npos);
  EXPECT_NE(error.find("evil.local:80"), std::string::npos);
}

TEST(CallbackAllowlistTest, RejectsUnlistedPathPrefixAfterDecodeAndNormalize) {
  CallbackAllowlistConfig allowlist;
  allowlist.allowed_hosts = {"keystone.local"};
  allowlist.allowed_path_prefixes = {"/api/axon/callbacks/"};

  TaskConfig task;
  task.start_callback_url = "http://keystone.local/api%2fadmin/../internal/start";

  std::string error;
  EXPECT_FALSE(validate_task_callbacks_against_allowlist(task, allowlist, &error));
  EXPECT_NE(error.find("path rejected"), std::string::npos);
  EXPECT_NE(error.find("/internal/start"), std::string::npos);
}

TEST(CallbackAllowlistTest, RejectsNonHttpSchemeWhenSchemeListIsImplicit) {
  CallbackAllowlistConfig allowlist;
  allowlist.allowed_hosts = {"keystone.local"};

  TaskConfig task;
  task.start_callback_url = "ftp://keystone.local/api/axon/callbacks/start";

  std::string error;
  EXPECT_FALSE(validate_task_callbacks_against_allowlist(task, allowlist, &error));
  EXPECT_NE(error.find("scheme rejected"), std::string::npos);
}

TEST(CallbackAllowlistTest, RejectsUrlsWithUserInfo) {
  CallbackAllowlistConfig allowlist;
  allowlist.allowed_hosts = {"keystone.local"};

  TaskConfig task;
  task.start_callback_url = "http://user:token@keystone.local/api/axon/callbacks/start";

  std::string error;
  EXPECT_FALSE(validate_task_callbacks_against_allowlist(task, allowlist, &error));
  EXPECT_NE(error.find("userinfo"), std::string::npos);
  EXPECT_EQ(error.find("user:token"), std::string::npos);
}
