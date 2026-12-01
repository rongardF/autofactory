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
"""Robot controller of a robot simulated in Gazebo with gz_ros2_control."""

from __future__ import annotations

from threading import Lock

from robot_controller.base_robot_controller import BaseRobotController, run_node
from robot_controller.enums.robot_state_enum import RobotStateEnum
from robot_controller.exceptions import RobotControllerError
from robot_controller.models.payload_dto import PayloadDTO
from robot_controller.models.robot_controller_config_dto import SimulatedRobotControllerConfigDTO
from robot_controller.models.robot_status_dto import RobotStatusDTO
from robot_controller.services.controller_manager_client import ControllerManagerClient
from robot_controller.srv import SimulatedRobotError

SIMULATED_ROBOT_ERROR_SERVICE = '~/simulated_robot_error'


class SimulatedRobotController(BaseRobotController):
    """Activates the simulated robot's controllers; its state changes only through ``~/simulated_robot_error``.

    Gazebo, the robot model and the controller manager (gz_ros2_control) are started
    outside this node. Faults cannot be detected in simulation, so the robot is
    ``OPERATIONAL`` unless an error is injected; an injected error persists (and makes
    activation fail) until the service is called with ``OPERATIONAL``.
    """

    def __init__(self, node_name: str = 'robot_controller') -> None:
        """Declare the parameters.

        :param node_name: ROS 2 node name.
        """
        self._injected_lock = Lock()
        self._injected = RobotStatusDTO(state=RobotStateEnum.OPERATIONAL)
        self._controller_manager: ControllerManagerClient | None = None
        self._error_service = None
        self._controllers_up = False
        super().__init__(node_name)

    @property
    def sim_config(self) -> SimulatedRobotControllerConfigDTO:
        """Configuration built in ``on_configure``."""
        return self.config  # type: ignore[return-value]

    # region vendor hooks
    def _declare_vendor_parameters(self) -> None:
        defaults = SimulatedRobotControllerConfigDTO()
        self._declare('controller_manager_name', defaults.controller_manager_name,
                      'Controller manager started by gz_ros2_control')
        self._declare('controller_manager_timeout_s', defaults.controller_manager_timeout_s,
                      'Time to wait for the controller manager services on activation in s')
        self._declare('controllers', list(defaults.controllers),
                      'Controllers activated on activation and deactivated on deactivation')

    def _build_config(self) -> SimulatedRobotControllerConfigDTO:
        return SimulatedRobotControllerConfigDTO(
            flange_frame=self._param('flange_frame'),
            tf_timeout_s=self._param('tf_timeout_s'),
            service_timeout_s=self._param('service_timeout_s'),
            controller_manager_name=self._param('controller_manager_name'),
            controller_manager_timeout_s=self._param('controller_manager_timeout_s'),
            controllers=tuple(self._param('controllers')),
        )

    def _vendor_configure(self) -> None:
        self._controller_manager = ControllerManagerClient(
            self, self.sim_config.controller_manager_name, self.sim_config.service_timeout_s, self._service_group)
        self._error_service = self.create_service(
            SimulatedRobotError, SIMULATED_ROBOT_ERROR_SERVICE, self._on_simulated_robot_error,
            callback_group=self._service_group)

    def _vendor_activate(self) -> RobotStatusDTO:
        injected = self.injected_status
        if not injected.is_operational:
            return injected
        manager = self._controller_manager
        if manager is None:
            raise RobotControllerError('controller manager client not created')
        config = self.sim_config
        if not manager.wait_until_available(config.controller_manager_timeout_s):
            raise RobotControllerError(
                f"controller manager '{config.controller_manager_name}' not available within "
                f'{config.controller_manager_timeout_s} s (is the simulation running?)')
        self._controllers_up = True
        manager.ensure_active(config.controllers)
        return self.injected_status

    def _vendor_deactivate(self) -> None:
        manager = self._controller_manager
        if not self._controllers_up or manager is None:
            return
        self._controllers_up = False
        try:
            manager.deactivate(self.sim_config.controllers)
        except RobotControllerError as error:
            self.get_logger().error(f'Failed to deactivate the controllers: {error}')

    def _vendor_cleanup(self) -> None:
        if self._error_service is not None:
            self.destroy_service(self._error_service)
            self._error_service = None
        if self._controller_manager is not None:
            self._controller_manager.destroy()
            self._controller_manager = None
        with self._injected_lock:
            self._injected = RobotStatusDTO(state=RobotStateEnum.OPERATIONAL)

    def _apply_payload(self, payload: PayloadDTO) -> None:
        self.get_logger().debug('Simulated robot: payload accepted without hardware')
    # endregion vendor hooks

    @property
    def injected_status(self) -> RobotStatusDTO:
        """Robot status injected through ``~/simulated_robot_error``."""
        with self._injected_lock:
            return self._injected

    def _on_simulated_robot_error(
        self, request: SimulatedRobotError.Request, response: SimulatedRobotError.Response
    ) -> SimulatedRobotError.Response:
        state = RobotStateEnum.from_msg_value(request.state)
        if state is None:
            response.success = False
            response.error_message = f'Unknown robot state value {request.state}'
            self.get_logger().error(response.error_message)
            return response
        description = '' if state == RobotStateEnum.OPERATIONAL else (
            request.description or f'simulated {state.value.lower().replace("_", " ")}')
        status = RobotStatusDTO(state=state, description=description)
        with self._injected_lock:
            self._injected = status
        self.get_logger().warning(f'Simulated robot state set to {status.summary()}')
        self._report_status(status)
        response.success = True
        response.error_message = ''
        return response


def main(args: list[str] | None = None) -> None:
    """Entry point of the ``simulated_robot_controller`` executable."""
    run_node(SimulatedRobotController, args)
