# Copyright (c) 2026, Autofactory
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# 1. Redistributions of source code must retain the above copyright notice,
#    this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in the
#    documentation and/or other materials provided with the distribution.
# 3. Neither the name of the copyright holder nor the names of its
#    contributors may be used to endorse or promote products derived from
#    this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
"""Bounded ROS service calls that can block a thread of a multi-threaded executor."""

from __future__ import annotations

from threading import Event
from time import monotonic
from typing import Any

from rclpy.client import Client

from robot_controller.exceptions import RobotControllerError

_WAIT_SLICE_S = 0.1
_POLL_PERIOD_S = 0.01


def wait_for_service(client: Client, timeout_s: float, cancel: Event | None = None) -> bool:
    """Wait (wall clock) until the service of ``client`` is available; False on timeout or cancel."""
    deadline = monotonic() + timeout_s
    while cancel is None or not cancel.is_set():
        remaining = deadline - monotonic()
        if remaining <= 0:
            return False
        if client.wait_for_service(timeout_sec=min(_WAIT_SLICE_S, remaining)):
            return True
    return False


def call_service(client: Client, request: Any, timeout_s: float, cancel: Event | None = None) -> Any:
    """Wait for the service and its response within ``timeout_s`` each.

    The client must be in a callback group that can run while the caller blocks
    (e.g. a ``ReentrantCallbackGroup`` on a ``MultiThreadedExecutor``).

    :raises RobotControllerError: If the service is unavailable, does not respond in time,
        the wait is cancelled or the call fails.
    """
    if not wait_for_service(client, timeout_s, cancel):
        raise RobotControllerError(f"service '{client.srv_name}' not available within {timeout_s} s")
    future = client.call_async(request)
    deadline = monotonic() + timeout_s
    while not future.done():
        remaining = deadline - monotonic()
        cancelled = cancel is not None and cancel.is_set()
        if remaining <= 0 or cancelled:
            client.remove_pending_request(future)
            future.cancel()
            reason = 'was cancelled' if cancelled else f'did not respond within {timeout_s} s'
            raise RobotControllerError(f"service '{client.srv_name}' {reason}")
        (cancel or Event()).wait(min(_POLL_PERIOD_S, remaining))
    try:
        response = future.result()
    except Exception as error:  # noqa: BLE001 - any failure of the call is reported the same way
        raise RobotControllerError(f"service '{client.srv_name}' failed: {error}") from error
    if response is None:
        raise RobotControllerError(f"service '{client.srv_name}' returned no response")
    return response
