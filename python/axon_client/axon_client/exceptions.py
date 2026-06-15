# SPDX-FileCopyrightText: 2026 ArcheBase
#
# SPDX-License-Identifier: MulanPSL-2.0

"""
Exception hierarchy for Axon recorder client.
"""


class AxonClientError(Exception):
    """Base exception for all Axon client errors."""

    def __init__(self, message: str = "Axon client error", cause: Exception = None):
        super().__init__(message)
        if cause is not None:
            self.__cause__ = cause


class RpcError(AxonClientError):
    """
    RPC call returned success=False

    Attributes:
        message: Error message from the server
        state: Current recorder state (if available)
        data: Additional response data
    """

    def __init__(
        self,
        message: str = "RPC call failed",
        state: str = None,
        data: dict = None,
        error_code: str = None,
        details: dict = None,
    ):
        super().__init__(message)
        self.state = state
        self.data = data or {}
        self.error_code = error_code
        self.details = details if details is not None else {}

    def __str__(self) -> str:
        return super().__str__()


class StateTransitionError(RpcError):
    """Invalid state transition attempted."""

    def __init__(self, message: str, current_state: str = None, target_state: str = None):
        super().__init__(message)
        self.current_state = current_state
        self.target_state = target_state


class TaskIdMismatchError(AxonClientError):
    """Task ID in request doesn't match cached config"""

    def __init__(self, cached_task: str, provided_task: str):
        self.cached_task = cached_task
        self.provided_task = provided_task
        super().__init__(
            f"Task ID mismatch: cached='{cached_task}', provided='{provided_task}'"
        )


class ConnectionError(AxonClientError):
    """Failed to connect to recorder"""

    def __init__(self, message: str = "Connection failed", cause: Exception = None):
        super().__init__(message, cause)


class TimeoutError(ConnectionError):
    """Request timed out"""

    def __init__(self, message: str = "Request timed out", timeout: float = None):
        super().__init__(message)
        self.timeout = timeout


class InvalidResponseError(AxonClientError):
    """Invalid response from server"""

    def __init__(
        self, message: str = "Invalid response", body: str = None, status_code: int = None
    ):
        super().__init__(message)
        self.body = body
        self.status_code = status_code


class ConfigError(AxonClientError):
    """Invalid client configuration."""

    def __init__(self, message: str = "Invalid configuration", field: str = None, details=None):
        super().__init__(message)
        self.field = field
        self.details = details if details is not None else {}
