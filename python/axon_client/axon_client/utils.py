# SPDX-FileCopyrightText: 2026 ArcheBase
#
# SPDX-License-Identifier: MulanPSL-2.0

"""
Utility functions for Axon recorder client.
"""


def build_base_url(host: str, port: int) -> str:
    """Build base URL from host and port"""
    host = host.rstrip("/")
    if "://" in host:
        scheme, rest = host.split("://", 1)
        if ":" in rest.rsplit("@", 1)[-1]:
            return host
        return f"{scheme}://{rest}:{port}"
    # Default to http://
    return f"http://{host}:{port}"
