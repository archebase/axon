// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#include <boost/beast/http.hpp>
#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>

#include "../../src/http/rpc_auth.hpp"

namespace http = boost::beast::http;
namespace fs = std::filesystem;

using namespace axon::recorder;

namespace {

fs::path make_temp_dir(const std::string& prefix) {
  const auto path =
    fs::temp_directory_path() /
    (prefix + "_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  fs::create_directories(path);
  return path;
}

void write_text_file(const fs::path& path, const std::string& content) {
  std::ofstream output(path);
  output << content;
}

http::request<http::empty_body> make_request() {
  http::request<http::empty_body> request{http::verb::get, "/rpc/state", 11};
  return request;
}

}  // namespace

TEST(RpcAuthTest, DisabledAuthAllowsMissingCredentials) {
  auto request = make_request();
  const auto result = check_rpc_auth_headers(request.base(), LocalRpcAuthConfig{});

  EXPECT_TRUE(result.authorized);
  EXPECT_EQ(result.status_code, 200);
}

TEST(RpcAuthTest, MissingCredentialsReturn401) {
  auto request = make_request();
  const auto result = check_rpc_auth_headers(request.base(), LocalRpcAuthConfig{"secret"});

  EXPECT_FALSE(result.authorized);
  EXPECT_EQ(result.status_code, 401);
  EXPECT_EQ(result.message, "missing RPC credentials");
}

TEST(RpcAuthTest, InvalidCredentialsReturn403) {
  auto request = make_request();
  request.set(http::field::authorization, "Bearer wrong");
  const auto result = check_rpc_auth_headers(request.base(), LocalRpcAuthConfig{"secret"});

  EXPECT_FALSE(result.authorized);
  EXPECT_EQ(result.status_code, 403);
  EXPECT_EQ(result.message, "invalid RPC credentials");
}

TEST(RpcAuthTest, AcceptsBearerToken) {
  auto request = make_request();
  request.set(http::field::authorization, "Bearer secret");
  const auto result = check_rpc_auth_headers(request.base(), LocalRpcAuthConfig{"secret"});

  EXPECT_TRUE(result.authorized);
}

TEST(RpcAuthTest, AcceptsXApiKeyToken) {
  auto request = make_request();
  request.set("X-API-Key", " secret ");
  const auto result = check_rpc_auth_headers(request.base(), LocalRpcAuthConfig{"secret"});

  EXPECT_TRUE(result.authorized);
}

TEST(RpcAuthTest, TokenFileOverridesInlineToken) {
  const auto root = make_temp_dir("axon_rpc_auth");
  const auto token_path = root / "local.token";
  write_text_file(token_path, "\n file-token \n");

  LocalRpcAuthConfig config;
  std::string error;
  EXPECT_TRUE(resolve_local_rpc_auth_config("inline-token", token_path.string(), &config, &error));
  EXPECT_TRUE(error.empty());
  EXPECT_EQ(config.token, "file-token");

  fs::remove_all(root);
}

TEST(RpcAuthTest, MissingLocalTokenFileIsGenerated) {
  const auto root = make_temp_dir("axon_rpc_auth_generate");
  const auto token_path = root / "generated.token";

  LocalRpcAuthConfig config;
  std::string error;
  EXPECT_TRUE(resolve_local_rpc_auth_config("", token_path.string(), &config, &error));
  EXPECT_TRUE(error.empty());
  EXPECT_FALSE(config.token.empty());
  EXPECT_TRUE(fs::exists(token_path));

  std::string file_token;
  EXPECT_TRUE(read_auth_token_file(token_path.string(), &file_token, &error));
  EXPECT_EQ(config.token, file_token);

  fs::remove_all(root);
}

TEST(RpcAuthTest, GeneratedLocalTokenFileUses0640PermissionsAndIsReused) {
  const auto root = make_temp_dir("axon_rpc_auth_generate_reuse");
  const auto token_path = root / "generated.token";

  LocalRpcAuthConfig first_config;
  std::string error;
  ASSERT_TRUE(resolve_local_rpc_auth_config("", token_path.string(), &first_config, &error));
  ASSERT_TRUE(error.empty());
  ASSERT_FALSE(first_config.token.empty());

  const auto token_perms = fs::status(token_path).permissions();
  EXPECT_NE((token_perms & fs::perms::owner_read), fs::perms::none);
  EXPECT_NE((token_perms & fs::perms::owner_write), fs::perms::none);
  EXPECT_NE((token_perms & fs::perms::group_read), fs::perms::none);
  EXPECT_EQ((token_perms & fs::perms::group_write), fs::perms::none);
  EXPECT_EQ((token_perms & fs::perms::others_read), fs::perms::none);
  EXPECT_EQ((token_perms & fs::perms::others_write), fs::perms::none);

  LocalRpcAuthConfig second_config;
  ASSERT_TRUE(resolve_local_rpc_auth_config(
    "different-inline-token", token_path.string(), &second_config, &error
  ));
  EXPECT_EQ(second_config.token, first_config.token);

  std::string file_token;
  ASSERT_TRUE(read_auth_token_file(token_path.string(), &file_token, &error));
  EXPECT_EQ(file_token, first_config.token);

  fs::remove_all(root);
}

TEST(RpcAuthTest, UpdatedLocalTokenFileIsResolvedOnNextLoad) {
  const auto root = make_temp_dir("axon_rpc_auth_rotate");
  const auto token_path = root / "local.token";
  write_text_file(token_path, "first-token\n");

  LocalRpcAuthConfig first_config;
  std::string error;
  ASSERT_TRUE(resolve_local_rpc_auth_config("", token_path.string(), &first_config, &error));
  ASSERT_TRUE(error.empty());
  EXPECT_EQ(first_config.token, "first-token");

  write_text_file(token_path, "\n rotated-token \n");

  LocalRpcAuthConfig rotated_config;
  ASSERT_TRUE(resolve_local_rpc_auth_config("", token_path.string(), &rotated_config, &error));
  ASSERT_TRUE(error.empty());
  EXPECT_EQ(rotated_config.token, "rotated-token");

  auto old_request = make_request();
  old_request.set(http::field::authorization, "Bearer first-token");
  const auto old_result = check_rpc_auth_headers(old_request.base(), rotated_config);
  EXPECT_FALSE(old_result.authorized);
  EXPECT_EQ(old_result.status_code, 403);

  auto rotated_request = make_request();
  rotated_request.set(http::field::authorization, "Bearer rotated-token");
  const auto rotated_result = check_rpc_auth_headers(rotated_request.base(), rotated_config);
  EXPECT_TRUE(rotated_result.authorized);

  fs::remove_all(root);
}
