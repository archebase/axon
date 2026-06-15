// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#ifndef AXON_RECORDER_CALLBACK_ALLOWLIST_HPP
#define AXON_RECORDER_CALLBACK_ALLOWLIST_HPP

#include <algorithm>
#include <cctype>
#include <sstream>
#include <string>
#include <vector>

#include "task_config.hpp"

namespace axon {
namespace recorder {

namespace callback_allowlist_detail {

struct ParsedCallbackUrl {
  std::string scheme;
  std::string host;
  std::string port;
  std::string host_with_port;
  std::string path;
};

inline std::string trim_copy(std::string value) {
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

inline std::string lowercase_copy(std::string value) {
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return value;
}

inline bool starts_with(const std::string& value, const std::string& prefix) {
  return value.size() >= prefix.size() && value.compare(0, prefix.size(), prefix) == 0;
}

inline int hex_digit(char c) {
  if (c >= '0' && c <= '9') {
    return c - '0';
  }
  if (c >= 'a' && c <= 'f') {
    return 10 + c - 'a';
  }
  if (c >= 'A' && c <= 'F') {
    return 10 + c - 'A';
  }
  return -1;
}

inline std::string percent_decode_path(const std::string& value) {
  std::string decoded;
  decoded.reserve(value.size());
  for (std::size_t i = 0; i < value.size(); ++i) {
    if (value[i] == '%' && i + 2 < value.size()) {
      const int hi = hex_digit(value[i + 1]);
      const int lo = hex_digit(value[i + 2]);
      if (hi >= 0 && lo >= 0) {
        decoded.push_back(static_cast<char>((hi << 4) | lo));
        i += 2;
        continue;
      }
    }
    decoded.push_back(value[i]);
  }
  return decoded;
}

inline std::vector<std::string> split_path_segments(const std::string& path) {
  std::vector<std::string> segments;
  std::size_t start = 0;
  while (start <= path.size()) {
    const std::size_t end = path.find('/', start);
    segments.push_back(
      path.substr(start, end == std::string::npos ? std::string::npos : end - start)
    );
    if (end == std::string::npos) {
      break;
    }
    start = end + 1;
  }
  return segments;
}

inline std::string normalize_url_path(std::string path) {
  if (path.empty()) {
    path = "/";
  }
  if (path.front() != '/') {
    path = "/" + path;
  }

  const bool trailing_slash = path.size() > 1 && path.back() == '/';
  std::vector<std::string> output;
  for (const auto& segment : split_path_segments(percent_decode_path(path))) {
    if (segment.empty() || segment == ".") {
      continue;
    }
    if (segment == "..") {
      if (!output.empty()) {
        output.pop_back();
      }
      continue;
    }
    output.push_back(segment);
  }

  std::ostringstream normalized;
  normalized << "/";
  for (std::size_t i = 0; i < output.size(); ++i) {
    if (i > 0) {
      normalized << "/";
    }
    normalized << output[i];
  }
  std::string result = normalized.str();
  if (trailing_slash && result != "/") {
    result += "/";
  }
  return result;
}

inline std::string default_port_for_scheme(const std::string& scheme) {
  return scheme == "https" ? "443" : "80";
}

inline bool parse_host_port(
  const std::string& authority, const std::string& scheme, std::string* host, std::string* port,
  std::string* error
) {
  if (authority.empty()) {
    if (error != nullptr) {
      *error = "missing URL host";
    }
    return false;
  }
  if (authority.find('@') != std::string::npos) {
    if (error != nullptr) {
      *error = "URL userinfo is not allowed";
    }
    return false;
  }

  if (authority.front() == '[') {
    const std::size_t close = authority.find(']');
    if (close == std::string::npos) {
      if (error != nullptr) {
        *error = "invalid IPv6 host";
      }
      return false;
    }
    *host = lowercase_copy(authority.substr(0, close + 1));
    if (close + 1 == authority.size()) {
      *port = default_port_for_scheme(scheme);
      return true;
    }
    if (authority[close + 1] != ':') {
      if (error != nullptr) {
        *error = "invalid host/port separator";
      }
      return false;
    }
    *port = authority.substr(close + 2);
    return !port->empty();
  }

  const std::size_t first_colon = authority.find(':');
  const std::size_t last_colon = authority.rfind(':');
  if (first_colon == std::string::npos) {
    *host = lowercase_copy(authority);
    *port = default_port_for_scheme(scheme);
    return true;
  }
  if (first_colon != last_colon) {
    if (error != nullptr) {
      *error = "IPv6 callback hosts must use brackets";
    }
    return false;
  }

  *host = lowercase_copy(authority.substr(0, first_colon));
  *port = authority.substr(first_colon + 1);
  if (host->empty() || port->empty()) {
    if (error != nullptr) {
      *error = "invalid URL host or port";
    }
    return false;
  }
  return true;
}

inline bool parse_callback_url(
  const std::string& url, ParsedCallbackUrl* parsed, std::string* error
) {
  if (parsed == nullptr) {
    if (error != nullptr) {
      *error = "callback URL output pointer is null";
    }
    return false;
  }

  const std::size_t scheme_end = url.find("://");
  if (scheme_end == std::string::npos || scheme_end == 0) {
    if (error != nullptr) {
      *error = "missing URL scheme";
    }
    return false;
  }

  parsed->scheme = lowercase_copy(url.substr(0, scheme_end));
  const std::size_t authority_start = scheme_end + 3;
  const std::size_t path_start = url.find_first_of("/?#", authority_start);
  const std::string authority = url.substr(
    authority_start,
    path_start == std::string::npos ? std::string::npos : path_start - authority_start
  );

  if (!parse_host_port(authority, parsed->scheme, &parsed->host, &parsed->port, error)) {
    return false;
  }

  std::string path = "/";
  if (path_start != std::string::npos && url[path_start] == '/') {
    const std::size_t path_end = url.find_first_of("?#", path_start);
    path = url.substr(
      path_start, path_end == std::string::npos ? std::string::npos : path_end - path_start
    );
  }
  parsed->path = normalize_url_path(path);
  parsed->host_with_port = parsed->host + ":" + parsed->port;
  if (error != nullptr) {
    error->clear();
  }
  return true;
}

inline bool allowed_host_has_port(const std::string& host) {
  if (host.empty()) {
    return false;
  }
  if (host.front() == '[') {
    const std::size_t close = host.find(']');
    return close != std::string::npos && close + 1 < host.size() && host[close + 1] == ':';
  }
  return host.find(':') != std::string::npos;
}

inline bool scheme_allowed(
  const std::vector<std::string>& allowed_schemes, const std::string& scheme
) {
  if (allowed_schemes.empty()) {
    return scheme == "http" || scheme == "https";
  }
  for (const auto& candidate : allowed_schemes) {
    if (lowercase_copy(trim_copy(candidate)) == scheme) {
      return true;
    }
  }
  return false;
}

inline bool host_allowed(
  const std::vector<std::string>& allowed_hosts, const ParsedCallbackUrl& parsed
) {
  if (allowed_hosts.empty()) {
    return true;
  }
  for (const auto& candidate : allowed_hosts) {
    const std::string allowed = lowercase_copy(trim_copy(candidate));
    if (allowed.empty()) {
      continue;
    }
    if (allowed_host_has_port(allowed)) {
      if (allowed == parsed.host_with_port) {
        return true;
      }
    } else if (allowed == parsed.host) {
      return true;
    }
  }
  return false;
}

inline bool path_allowed(
  const std::vector<std::string>& allowed_prefixes, const std::string& path
) {
  if (allowed_prefixes.empty()) {
    return true;
  }
  for (const auto& candidate : allowed_prefixes) {
    const std::string prefix = normalize_url_path(trim_copy(candidate));
    if (starts_with(path, prefix)) {
      return true;
    }
  }
  return false;
}

}  // namespace callback_allowlist_detail

inline bool validate_callback_url_against_allowlist(
  const std::string& field_name, const std::string& url, const CallbackAllowlistConfig& allowlist,
  std::string* error
) {
  if (url.empty() || allowlist.empty()) {
    if (error != nullptr) {
      error->clear();
    }
    return true;
  }

  callback_allowlist_detail::ParsedCallbackUrl parsed;
  std::string parse_error;
  if (!callback_allowlist_detail::parse_callback_url(url, &parsed, &parse_error)) {
    if (error != nullptr) {
      *error = field_name + " callback URL is invalid: " + parse_error;
    }
    return false;
  }

  if (!callback_allowlist_detail::scheme_allowed(allowlist.allowed_schemes, parsed.scheme)) {
    if (error != nullptr) {
      *error = field_name + " callback URL scheme rejected: scheme '" + parsed.scheme +
               "' is not allowed for host '" + parsed.host + "' path '" + parsed.path + "'";
    }
    return false;
  }

  if (!callback_allowlist_detail::host_allowed(allowlist.allowed_hosts, parsed)) {
    if (error != nullptr) {
      *error = field_name + " callback URL host rejected: host '" + parsed.host_with_port +
               "' is not in callback allowlist for path '" + parsed.path + "'";
    }
    return false;
  }

  if (!callback_allowlist_detail::path_allowed(allowlist.allowed_path_prefixes, parsed.path)) {
    if (error != nullptr) {
      *error = field_name + " callback URL path rejected: path '" + parsed.path +
               "' is not in callback allowlist for host '" + parsed.host_with_port + "'";
    }
    return false;
  }

  if (error != nullptr) {
    error->clear();
  }
  return true;
}

inline bool validate_task_callbacks_against_allowlist(
  const TaskConfig& task_config, const CallbackAllowlistConfig& allowlist, std::string* error
) {
  if (!validate_callback_url_against_allowlist(
        "start_callback_url", task_config.start_callback_url, allowlist, error
      )) {
    return false;
  }
  return validate_callback_url_against_allowlist(
    "finish_callback_url", task_config.finish_callback_url, allowlist, error
  );
}

}  // namespace recorder
}  // namespace axon

#endif  // AXON_RECORDER_CALLBACK_ALLOWLIST_HPP
