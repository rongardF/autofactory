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
"""Collect the status reported by a Universal Robots driver into one snapshot."""

from __future__ import annotations

from collections.abc import Callable
from threading import Condition
from typing import Any

from rclpy.callback_groups import CallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from ur_dashboard_msgs.msg import RobotMode, SafetyMode

from robot_controller.models.ur_status_snapshot_dto import UrStatusSnapshotDTO


SnapshotCallback = Callable[[UrStatusSnapshotDTO], None]


class UrStatusTracker:
    """Holds the latest :class:`UrStatusSnapshotDTO` and notifies about changes (thread-safe)."""

    ROBOT_MODE_TOPIC = '/io_and_status_controller/robot_mode'
    SAFETY_MODE_TOPIC = '/io_and_status_controller/safety_mode'
    PROGRAM_RUNNING_TOPIC = '/io_and_status_controller/robot_program_running'

    # io_and_status_controller publishes these topics latched and only when a value changes.
    STATUS_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def __init__(self) -> None:
        """Start with an empty snapshot and no subscriptions."""
        self._condition = Condition()
        self._snapshot = UrStatusSnapshotDTO()
        self._on_change: SnapshotCallback | None = None
        self._node: Node | None = None
        self._subscriptions: list[Any] = []

    @property
    def snapshot(self) -> UrStatusSnapshotDTO:
        """Latest snapshot."""
        with self._condition:
            return self._snapshot

    def start(self, node: Node, callback_group: CallbackGroup) -> None:
        """Reset the snapshot and subscribe to the driver status topics."""
        self.stop()
        with self._condition:
            self._snapshot = UrStatusSnapshotDTO()
        self._node = node
        self._subscriptions = [
            node.create_subscription(RobotMode, self.ROBOT_MODE_TOPIC, lambda m: self.update(robot_mode=int(m.mode)),
                                     self.STATUS_QOS, callback_group=callback_group),
            node.create_subscription(SafetyMode, self.SAFETY_MODE_TOPIC, lambda m: self.update(safety_mode=int(m.mode)),
                                     self.STATUS_QOS, callback_group=callback_group),
            node.create_subscription(Bool, self.PROGRAM_RUNNING_TOPIC,
                                     lambda m: self.update(program_running=bool(m.data)),
                                     self.STATUS_QOS, callback_group=callback_group),
        ]

    def stop(self) -> None:
        """Remove the subscriptions and the change callback."""
        self._on_change = None
        if self._node is not None:
            for subscription in self._subscriptions:
                self._node.destroy_subscription(subscription)
        self._subscriptions = []
        self._node = None

    def set_on_change(self, callback: SnapshotCallback | None) -> None:
        """Call ``callback`` with the new snapshot after every change."""
        self._on_change = callback

    def update(self, **values: Any) -> None:
        """Replace the given snapshot fields; notify waiters and the change callback if anything changed."""
        with self._condition:
            snapshot = self._snapshot.model_copy(update=values)
            if snapshot == self._snapshot:
                return
            self._snapshot = snapshot
            self._condition.notify_all()
        callback = self._on_change
        if callback is not None:
            callback(snapshot)

    def wait_for(self, predicate: Callable[[UrStatusSnapshotDTO], bool], timeout_s: float) -> bool:
        """Block (wall clock) until ``predicate(snapshot)`` holds; False on timeout."""
        with self._condition:
            return self._condition.wait_for(lambda: predicate(self._snapshot), timeout=max(timeout_s, 0.0))
