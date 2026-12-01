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
"""Calls to the Universal Robots dashboard client node used by the robot controller."""

from __future__ import annotations

from threading import Event

from rclpy.callback_groups import CallbackGroup
from rclpy.node import Node
from ur_dashboard_msgs.srv import GetPolyScopeVersion, GetRobotMode, GetRobotModel

from robot_controller.exceptions import RobotControllerError
from robot_controller.utils.service_call import call_service, wait_for_service




class UrDashboardClient:
    """Robot model, PolyScope version and connection probe through the dashboard server."""

    DASHBOARD_NODE = '/dashboard_client'

    def __init__(self, node: Node, callback_group: CallbackGroup, service_timeout_s: float) -> None:
        """Create the service clients.

        :param node: Owning node, spun by a multi-threaded executor.
        :param callback_group: Group of the clients; must be able to run while a caller blocks.
        :param service_timeout_s: Bound for service availability and for each response.
        """
        self._node = node
        self._timeout_s = service_timeout_s
        self._robot_mode = node.create_client(
            GetRobotMode, f'{self.DASHBOARD_NODE}/get_robot_mode', callback_group=callback_group)
        self._robot_model = node.create_client(
            GetRobotModel, f'{self.DASHBOARD_NODE}/get_robot_model', callback_group=callback_group)
        self._polyscope_version = node.create_client(
            GetPolyScopeVersion, f'{self.DASHBOARD_NODE}/get_polyscope_version', callback_group=callback_group)

    def wait_until_available(self, timeout_s: float, cancel: Event | None = None) -> bool:
        """Wait (wall clock) until the dashboard services are available."""
        return all(
            wait_for_service(client, timeout_s, cancel)
            for client in (self._robot_mode, self._robot_model, self._polyscope_version)
        )

    def robot_model(self) -> str:
        """Base model reported by the robot, e.g. ``UR10``.

        :raises RobotControllerError: If the dashboard server does not answer.
        """
        response = call_service(self._robot_model, GetRobotModel.Request(), self._timeout_s)
        if not response.success:
            raise RobotControllerError(f'dashboard get_robot_model failed: {response.answer}')
        return response.robot_model

    def polyscope_major_version(self) -> int:
        """Major version of the robot's PolyScope software.

        :raises RobotControllerError: If the dashboard server does not answer.
        """
        response = call_service(self._polyscope_version, GetPolyScopeVersion.Request(), self._timeout_s)
        if not response.success:
            raise RobotControllerError(f'dashboard get_polyscope_version failed: {response.answer}')
        return int(response.version.major)

    def probe(self, timeout_s: float) -> bool:
        """True if the dashboard server answered a robot mode request within ``timeout_s``."""
        try:
            return bool(call_service(self._robot_mode, GetRobotMode.Request(), timeout_s).success)
        except RobotControllerError:
            return False

    def destroy(self) -> None:
        """Destroy the service clients."""
        for client in (self._robot_mode, self._robot_model, self._polyscope_version):
            self._node.destroy_client(client)
