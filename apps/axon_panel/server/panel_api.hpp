// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#ifndef AXON_PANEL_PANEL_API_HPP
#define AXON_PANEL_PANEL_API_HPP

#include <string>

namespace httplib {
class Server;
}

namespace axon {
namespace panel {

struct PanelApiOptions {
  std::string config_dir;
  std::string recording_dir;
  std::string recorder_host;
  int recorder_rpc_port = 8080;
  std::string recorder_auth_token_file;
  int recorder_request_timeout_ms = 1000;
  bool recorder_proxy_allow_remote_clients = false;
};

PanelApiOptions make_default_panel_api_options();

void register_panel_api(httplib::Server& server, const PanelApiOptions& options);

}  // namespace panel
}  // namespace axon

#endif  // AXON_PANEL_PANEL_API_HPP
