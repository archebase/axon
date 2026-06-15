# SPDX-FileCopyrightText: 2026 ArcheBase
#
# SPDX-License-Identifier: MulanPSL-2.0

"""
Retry logic with exponential backoff for Axon recorder client.
"""

import builtins
import random
import time
from functools import wraps
from typing import Any, Callable, Optional, Tuple, Type

from .exceptions import AxonClientError, ConnectionError, TimeoutError


class RetryConfig:
    """
    Configuration for retry behavior

    Attributes:
        max_retries: Maximum number of retry attempts
        base_delay: Base delay in seconds before first retry
        max_delay: Maximum delay in seconds
        exponential_base: Multiplier for exponential backoff
        jitter: Whether to add random jitter to delay
    """

    def __init__(
        self,
        max_retries: Optional[int] = None,
        max_attempts: Optional[int] = None,
        base_delay: float = 1.0,
        max_delay: float = 60.0,
        exponential_base: float = 2.0,
        jitter: bool = True,
        jitter_range: float = 0.1,
    ):
        attempts = max_attempts if max_attempts is not None else max_retries
        self.max_attempts = 3 if attempts is None else attempts
        self.base_delay = base_delay
        self.max_delay = max_delay
        self.exponential_base = exponential_base
        self.jitter = jitter
        self.jitter_range = jitter_range

    @property
    def max_retries(self) -> int:
        """Backward-compatible alias for max_attempts."""
        return self.max_attempts

    @max_retries.setter
    def max_retries(self, value: int) -> None:
        self.max_attempts = value


def calculate_delay(
    attempt: int,
    base_delay: float,
    exponential_base: float,
    max_delay: float,
    jitter: bool,
    jitter_range: float = 0.1,
) -> float:
    """Calculate exponential backoff delay for a zero-based retry attempt."""
    delay = min(base_delay * (exponential_base**attempt), max_delay)
    if jitter:
        spread = max(0.0, jitter_range)
        delay *= random.uniform(1.0 - spread, 1.0 + spread)
    return delay


def retry_on_exception(
    config: RetryConfig,
    retryable_exceptions: Tuple[Type[Exception], ...] = (
        ConnectionError,
        TimeoutError,
        builtins.ConnectionError,
    ),
    retry_condition: Callable[[Exception], bool] = None,
    on_retry: Callable[[int, float, Exception], None] = None,
) -> Callable:
    """
    Decorator for retrying function calls on exception

    Args:
        config: Retry configuration
        retryable_exceptions: Tuple of exception types to retry on

    Example:
        @retry_on_exception(RetryConfig(max_retries=3))
        def my_function():
            # Do something that might fail
            pass
    """

    def decorator(func: Callable) -> Callable:
        @wraps(func)
        def wrapper(*args: Any, **kwargs: Any) -> Any:
            last_exception = None

            for attempt in range(1, config.max_attempts + 1):
                try:
                    return func(*args, **kwargs)
                except retryable_exceptions as e:
                    last_exception = e

                    if retry_condition is not None and not retry_condition(e):
                        raise

                    if attempt == config.max_attempts:
                        break

                    delay = calculate_delay(
                        attempt - 1,
                        config.base_delay,
                        config.exponential_base,
                        config.max_delay,
                        config.jitter,
                        config.jitter_range,
                    )
                    if on_retry is not None:
                        on_retry(attempt, delay, e)
                    time.sleep(delay)
                except AxonClientError:
                    # Don't retry on other Axon errors
                    raise

            # All retries exhausted
            if last_exception:
                raise last_exception
            return None

        return wrapper

    return decorator
