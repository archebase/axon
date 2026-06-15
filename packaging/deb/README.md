# Axon Debian Packaging

<!--
SPDX-FileCopyrightText: 2026 ArcheBase
SPDX-License-Identifier: MulanPSL-2.0
-->

This directory contains Debian packaging configuration for Axon.

## Directory Structure

```
packaging/deb/
├── common/           # Shared files (dirs, install, docs)
├── recorder/         # axon-recorder package
├── config/           # axon-config package
├── dispatcher/       # axon-dispatcher package
├── agent/            # axon-agent package
├── system/           # axon-system package
├── meta-all/         # axon-all meta-package
├── plugin-ros1/      # axon-plugin-ros1 package
├── plugin-ros2-humble/ # axon-plugin-ros2-humble package
├── plugin-ros2-jazzy/  # axon-plugin-ros2-jazzy package
└── plugin-udp/       # axon-plugin-udp-<distro> package
```

## Packages

| Package | Description |
|---------|-------------|
| `axon-recorder-<distro>` | Core recorder with HTTP RPC API |
| `axon-config-<distro>` | Robot configuration CLI tool |
| `axon-panel-<distro>` | Web control panel (embedded assets) |
| `axon-transfer-<distro>` | S3 transfer daemon |
| `axon-system-<distro>` | Host and runtime monitor |
| `axon-dispatcher-<distro>` | Unified CLI dispatcher (`axon` command) |
| `axon-agent-<distro>` | Orchestration and process management agent |
| `axon-all-<distro>` | Meta-package installing all core tools |
| `axon-plugin-ros2-humble` | ROS2 Humble plugin for Jammy |
| `axon-plugin-ros2-jazzy` | ROS2 Jazzy plugin for Noble |
| `axon-plugin-ros1` | ROS1 (Noetic) plugin |
| `axon-plugin-udp-<distro>` | UDP JSON recording plugin for Focal/Jammy/Noble |

## Installation Layout

- **Binaries**: `/opt/axon/bin/` (symlinked to `/usr/bin/`)
- **Libraries**: `/opt/axon/lib/`
- **Plugins**: `/opt/axon/plugins/`
- **Config**: `/opt/axon/share/config/`
- **Runtime data**: `/axon/`
- **System config**: `/etc/axon/`
- **Local secrets**: `/var/lib/axon/secrets/` (`0750`, `axon:axon`)
  - Recorder HTTP token: `recorder_http.token` (`0640`, readable by the local Axon group)
  - Keystone `ws_client` token: `ws_client.token` (`0600`, recorder-owner only)
- **Recorder initial config**: when `/etc/axon/recorder.yaml` is missing,
  `axon-recorder` copies the ROS2 default and hardens its local HTTP profile to
  `127.0.0.1`, `/var/lib/axon/secrets/recorder_http.token`, and
  `security.strict_local_http: true`; existing configs are not overwritten.
- **System recorder probe**: the packaged `system.yaml` uses the same
  `recorder_http.token` for the recorder `/rpc/status` health probe so
  writer-health alert rules keep working with local HTTP auth enabled. Missing
  or empty token files are reported in process health diagnostics, and the probe
  still runs without credentials for development compatibility.
- **Panel local proxy**: the packaged `axon-panel.service` sets
  `AXON_RECORDER_AUTH_TOKEN_FILE=/var/lib/axon/secrets/recorder_http.token`
  so browser HTTP RPC and SSE state/stat requests are proxied through the local
  Panel server without exposing the recorder token to browser JavaScript.

## Building Packages

See [deb-packaging-design.md](../../../docs/designs/deb-packaging-design.md) for complete build instructions.
The top-level `make package-core`, `make package-plugins`, and
`make package-all` targets run Docker package builds in parallel, store logs
under `packaging/deb/logs/`, and return a non-zero exit code if any child build
fails. `make package-plugins` covers ROS1 Noetic, ROS2 Humble/Jazzy, and UDP
Focal/Jammy/Noble plugin packages.

## Versioning

All packages share the same version (e.g., `0.5.0-1`) synchronized at release time.
Standalone and UDP package names include the Ubuntu distro suffix (`focal`,
`jammy`, or `noble`), and build outputs are grouped under
`packaging/deb/output/<distro[-suffix]>/`.
