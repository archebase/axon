#!/bin/bash
# SPDX-FileCopyrightText: 2026 ArcheBase
# SPDX-License-Identifier: MulanPSL-2.0

set -e

# Compatibility wrapper for the old UDP plugin package entry point. The
# distro-aware build-udp.sh script owns the 0.5.x package naming and dependencies.
if [ -d "/axon" ] && [ -f "/axon/CMakeLists.txt" ]; then
    SCRIPT_DIR="/axon/packaging/deb/scripts"
else
    SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
fi

exec "${SCRIPT_DIR}/build-udp.sh" "$@"
