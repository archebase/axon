// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#ifndef AXON_RECORDER_RPC_AUTH_HPP
#define AXON_RECORDER_RPC_AUTH_HPP

#include <boost/beast/http.hpp>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <system_error>

namespace axon {
namespace recorder {

namespace http = boost::beast::http;

struct LocalRpcAuthConfig {
  std::string token;

  bool enabled() const {
    return !token.empty();
  }
};

struct RpcAuthCheckResult {
  bool authorized = true;
  int status_code = 200;
  std::string message;
};

inline std::string trim_auth_token(std::string value) {
  const auto is_space = [](unsigned char c) {
    return std::isspace(c) != 0;
  };
  const auto first = std::find_if_not(value.begin(), value.end(), is_space);
  const auto last = std::find_if_not(value.rbegin(), value.rend(), is_space).base();
  if (first >= last) {
    return "";
  }
  return std::string(first, last);
}

inline bool constant_time_token_equal(const std::string& lhs, const std::string& rhs) {
  const std::size_t max_size = std::max(lhs.size(), rhs.size());
  unsigned char diff = static_cast<unsigned char>(lhs.size() ^ rhs.size());
  for (std::size_t i = 0; i < max_size; ++i) {
    const unsigned char a = i < lhs.size() ? static_cast<unsigned char>(lhs[i]) : 0;
    const unsigned char b = i < rhs.size() ? static_cast<unsigned char>(rhs[i]) : 0;
    diff |= static_cast<unsigned char>(a ^ b);
  }
  return diff == 0;
}

inline bool read_auth_token_file(
  const std::string& path, std::string* token, std::string* error_message
) {
  if (token == nullptr) {
    if (error_message != nullptr) {
      *error_message = "auth token output pointer is null";
    }
    return false;
  }

  std::ifstream input(path, std::ios::in | std::ios::binary);
  if (!input.good()) {
    if (error_message != nullptr) {
      *error_message = "failed to read auth token file: " + path;
    }
    return false;
  }

  std::ostringstream buffer;
  buffer << input.rdbuf();
  *token = trim_auth_token(buffer.str());
  if (token->empty()) {
    if (error_message != nullptr) {
      *error_message = "auth token file is empty: " + path;
    }
    return false;
  }

  if (error_message != nullptr) {
    error_message->clear();
  }
  return true;
}

inline std::string generate_auth_token(std::size_t byte_count = 32) {
  std::random_device random;
  std::ostringstream token;
  token << std::hex << std::setfill('0');
  for (std::size_t i = 0; i < byte_count; ++i) {
    token << std::setw(2) << (random() & 0xff);
  }
  return token.str();
}

inline bool atomic_write_auth_token_file(
  const std::string& path, const std::string& token, std::string* error_message
) {
  namespace fs = std::filesystem;

  const fs::path final_path(path);
  const auto parent = final_path.parent_path();
  std::error_code ec;
  if (!parent.empty()) {
    fs::create_directories(parent, ec);
    if (ec) {
      if (error_message != nullptr) {
        *error_message = "failed to create auth token directory: " + parent.string();
      }
      return false;
    }
  }

  const auto suffix = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
  const fs::path tmp_path = final_path.string() + ".tmp." + suffix;
  {
    std::ofstream output(tmp_path, std::ios::out | std::ios::binary | std::ios::trunc);
    if (!output.good()) {
      if (error_message != nullptr) {
        *error_message = "failed to write auth token file: " + path;
      }
      return false;
    }
    output << token << "\n";
    output.close();
    if (!output) {
      if (error_message != nullptr) {
        *error_message = "failed to flush auth token file: " + path;
      }
      fs::remove(tmp_path, ec);
      return false;
    }
  }

  fs::permissions(
    tmp_path,
    fs::perms::owner_read | fs::perms::owner_write | fs::perms::group_read,
    fs::perm_options::replace,
    ec
  );
  if (ec) {
    if (error_message != nullptr) {
      *error_message = "failed to set auth token file permissions: " + path;
    }
    fs::remove(tmp_path, ec);
    return false;
  }

  fs::rename(tmp_path, final_path, ec);
  if (ec) {
    if (error_message != nullptr) {
      *error_message = "failed to install auth token file: " + path;
    }
    fs::remove(tmp_path, ec);
    return false;
  }

  if (error_message != nullptr) {
    error_message->clear();
  }
  return true;
}

inline bool resolve_auth_token_config(
  const std::string& inline_token, const std::string& token_file, bool generate_missing_file,
  std::string* resolved_token, std::string* error_message
) {
  if (resolved_token == nullptr) {
    if (error_message != nullptr) {
      *error_message = "auth token config output pointer is null";
    }
    return false;
  }

  resolved_token->clear();
  if (token_file.empty()) {
    *resolved_token = trim_auth_token(inline_token);
    if (error_message != nullptr) {
      error_message->clear();
    }
    return true;
  }

  namespace fs = std::filesystem;
  std::error_code ec;
  if (!fs::exists(token_file, ec)) {
    if (!generate_missing_file) {
      if (error_message != nullptr) {
        *error_message = "auth token file does not exist: " + token_file;
      }
      return false;
    }

    const auto generated_token = generate_auth_token();
    if (!atomic_write_auth_token_file(token_file, generated_token, error_message)) {
      return false;
    }
  }

  return read_auth_token_file(token_file, resolved_token, error_message);
}

inline bool resolve_local_rpc_auth_config(
  const std::string& inline_token, const std::string& token_file, LocalRpcAuthConfig* config,
  std::string* error_message
) {
  if (config == nullptr) {
    if (error_message != nullptr) {
      *error_message = "local RPC auth config output pointer is null";
    }
    return false;
  }

  return resolve_auth_token_config(inline_token, token_file, true, &config->token, error_message);
}

inline std::optional<std::string> bearer_token_from_authorization(
  const std::string& authorization
) {
  constexpr const char* kPrefix = "Bearer ";
  if (authorization.size() <= std::char_traits<char>::length(kPrefix) ||
      authorization.compare(0, std::char_traits<char>::length(kPrefix), kPrefix) != 0) {
    return std::nullopt;
  }
  return trim_auth_token(authorization.substr(std::char_traits<char>::length(kPrefix)));
}

inline RpcAuthCheckResult check_rpc_auth_headers(
  const http::fields& headers, const LocalRpcAuthConfig& config
) {
  if (!config.enabled()) {
    return {};
  }

  bool credential_present = false;
  const std::string authorization = std::string(headers[http::field::authorization]);
  if (!authorization.empty()) {
    credential_present = true;
    const auto bearer_token = bearer_token_from_authorization(authorization);
    if (bearer_token.has_value() && constant_time_token_equal(bearer_token.value(), config.token)) {
      return {};
    }
  }

  const std::string api_key = trim_auth_token(std::string(headers["X-API-Key"]));
  if (!api_key.empty()) {
    credential_present = true;
    if (constant_time_token_equal(api_key, config.token)) {
      return {};
    }
  }

  RpcAuthCheckResult result;
  result.authorized = false;
  result.status_code = credential_present ? 403 : 401;
  result.message = credential_present ? "invalid RPC credentials" : "missing RPC credentials";
  return result;
}

}  // namespace recorder
}  // namespace axon

#endif  // AXON_RECORDER_RPC_AUTH_HPP
