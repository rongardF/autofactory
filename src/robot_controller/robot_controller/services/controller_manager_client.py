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
"""Load, activate and deactivate ros2_control controllers through the controller manager services."""

from __future__ import annotations

from threading import Event
from time import monotonic

from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ConfigureController, ListControllers, LoadController, SwitchController
from rclpy.callback_groups import CallbackGroup
from rclpy.node import Node

from robot_controller.exceptions import RobotControllerError
from robot_controller.utils.service_call import call_service, wait_for_service


class ControllerManagerClient:
    """Client of one controller manager (e.g. the one gz_ros2_control runs inside Gazebo)."""

    _ACTIVE = 'active'
    _UNCONFIGURED = 'unconfigured'

    def __init__(
        self, node: Node, controller_manager_name: str, service_timeout_s: float, callback_group: CallbackGroup
    ) -> None:
        """Create the service clients.

        :param node: Owning node, spun by a multi-threaded executor.
        :param controller_manager_name: Fully qualified controller manager name, e.g. ``/controller_manager``.
        :param service_timeout_s: Bound for service availability and for each response.
        :param callback_group: Group of the clients; must be able to run while a caller blocks.
        """
        self._node = node
        self._timeout_s = service_timeout_s
        name = controller_manager_name.rstrip('/')
        self._list = node.create_client(ListControllers, f'{name}/list_controllers', callback_group=callback_group)
        self._load = node.create_client(LoadController, f'{name}/load_controller', callback_group=callback_group)
        self._configure = node.create_client(
            ConfigureController, f'{name}/configure_controller', callback_group=callback_group)
        self._switch = node.create_client(
            SwitchController, f'{name}/switch_controller', callback_group=callback_group)

    def wait_until_available(self, timeout_s: float, cancel: Event | None = None) -> bool:
        """Wait (wall clock) until every controller manager service is available and answers.

        The services of a controller manager inside Gazebo exist before it can process
        requests (it waits for the robot description first), so availability alone is not enough.
        """
        deadline = monotonic() + timeout_s
        if not all(
            wait_for_service(client, timeout_s, cancel)
            for client in (self._list, self._load, self._configure, self._switch)
        ):
            return False
        while cancel is None or not cancel.is_set():
            remaining = deadline - monotonic()
            if remaining <= 0:
                return False
            try:
                call_service(self._list, ListControllers.Request(), min(self._timeout_s, remaining), cancel)
                return True
            except RobotControllerError:
                continue
        return False

    def controller_states(self) -> dict[str, str]:
        """State (``unconfigured``/``inactive``/``active``/``finalized``) of every loaded controller."""
        response = call_service(self._list, ListControllers.Request(), self._timeout_s)
        return {controller.name: controller.state for controller in response.controller}

    def ensure_active(self, names: tuple[str, ...]) -> None:
        """Load, configure and activate ``names``; controllers that are already active are left alone.

        :raises RobotControllerError: If a controller cannot be loaded, configured or activated.
        """
        states = self.controller_states()
        for name in names:
            if name not in states:
                request = LoadController.Request(name=name)
                if not call_service(self._load, request, self._timeout_s).ok:
                    raise RobotControllerError(f"controller '{name}' could not be loaded")
                states[name] = self._UNCONFIGURED
            if states[name] == self._UNCONFIGURED:
                request = ConfigureController.Request(name=name)
                if not call_service(self._configure, request, self._timeout_s).ok:
                    raise RobotControllerError(f"controller '{name}' could not be configured")
        inactive = [name for name in names if states.get(name) != self._ACTIVE]
        if inactive:
            self._switch_controllers(activate=inactive, deactivate=[])

    def deactivate(self, names: tuple[str, ...]) -> None:
        """Deactivate those of ``names`` that are active.

        :raises RobotControllerError: If the switch fails.
        """
        states = self.controller_states()
        active = [name for name in names if states.get(name) == self._ACTIVE]
        if active:
            self._switch_controllers(activate=[], deactivate=active)

    def destroy(self) -> None:
        """Destroy the service clients."""
        for client in (self._list, self._load, self._configure, self._switch):
            self._node.destroy_client(client)

    def _switch_controllers(self, activate: list[str], deactivate: list[str]) -> None:
        request = SwitchController.Request()
        request.activate_controllers = activate
        request.deactivate_controllers = deactivate
        request.strictness = SwitchController.Request.STRICT
        request.timeout = Duration(sec=int(self._timeout_s))
        response = call_service(self._switch, request, self._timeout_s)
        if not response.ok:
            detail = f': {response.message}' if response.message else ''
            raise RobotControllerError(
                f'switching controllers failed (activate {activate}, deactivate {deactivate}){detail}')
