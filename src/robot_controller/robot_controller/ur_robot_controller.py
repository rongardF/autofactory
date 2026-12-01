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
"""Robot controller of a Universal Robots arm driven by ``ur_robot_driver``."""

from __future__ import annotations

import os
from threading import Lock
from time import monotonic

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Vector3
from rclpy.clock import Clock, ClockType
from rclpy.timer import Timer
from station_utils.services.ros2_launch import Ros2Launch
from std_srvs.srv import Trigger
from ur_msgs.srv import SetPayload as UrSetPayload

from robot_controller.base_robot_controller import BaseRobotController, run_node
from robot_controller.exceptions import RobotControllerError
from robot_controller.models.payload_dto import PayloadDTO
from robot_controller.models.robot_controller_config_dto import UrRobotControllerConfigDTO
from robot_controller.models.robot_status_dto import RobotStatusDTO
from robot_controller.models.ur_status_snapshot_dto import UrStatusSnapshotDTO
from robot_controller.services.ur_dashboard_client import UrDashboardClient
from robot_controller.services.ur_status_tracker import UrStatusTracker
from robot_controller.utils.service_call import call_service
from robot_controller.utils.ur_model_check import ur_model_mismatch
from robot_controller.utils.ur_state_mapping import map_ur_status, program_restart_allowed


class UniversalRobotsRobotController(BaseRobotController):
    """Starts the UR driver on activation, stops it on deactivation and reports the robot state.

    Activation succeeds only if the connected robot is the configured model and is
    operational. The external control program is (re)started automatically when it is
    the only thing missing; powering on, releasing the brakes and unlocking a protective
    stop are left to the operator.
    """

    DRIVER_LAUNCH_FILE = 'ur_nodes.launch.py'
    DRIVER_RESEND_PROGRAM_SERVICE = '/io_and_status_controller/resend_robot_program'
    DRIVER_SET_PAYLOAD_SERVICE = '/io_and_status_controller/set_payload'
    DRIVER_STOP_TIMEOUT_S = 10.0

    def __init__(self, node_name: str = 'robot_controller') -> None:
        """Declare the parameters.

        :param node_name: ROS 2 node name.
        """
        self._tracker = UrStatusTracker()
        self._dashboard: UrDashboardClient | None = None
        self._resend_program_client = None
        self._set_payload_client = None
        self._launch: Ros2Launch | None = None
        self._probe_timer: Timer | None = None
        self._probe_lock = Lock()
        super().__init__(node_name)

    @property
    def ur_config(self) -> UrRobotControllerConfigDTO:
        """Configuration built in ``on_configure``."""
        return self.config  # type: ignore[return-value]

    # region vendor hooks
    def _declare_vendor_parameters(self) -> None:
        defaults = UrRobotControllerConfigDTO(ur_type='ur10e', robot_ip='0.0.0.0')
        self._declare('ur_type', '', 'Expected UR model (e.g. ur10e), verified against the robot on activation')
        self._declare('robot_ip', '', 'IP address of the robot; must match robot_ip in the URDF ros2_control tag')
        self._declare('controllers_file', defaults.controllers_file,
                      'ros2_control controllers file; empty = driver default')
        self._declare('update_rate_config_file', defaults.update_rate_config_file,
                      'Controller manager update rate file; empty = driver default for ur_type')
        self._declare('tf_prefix', defaults.tf_prefix, 'tf_prefix substituted into the controllers file')
        self._declare('controller_spawner_timeout', defaults.controller_spawner_timeout,
                      'Controller spawner timeout in s')
        self._declare('initial_joint_controller', defaults.initial_joint_controller,
                      'Initially loaded motion controller')
        self._declare('activate_joint_controller', defaults.activate_joint_controller,
                      'Activate the initial motion controller')
        self._declare('use_tool_communication', defaults.use_tool_communication,
                      'Start the tool communication bridge (e-Series only)')
        self._declare('tool_device_name', defaults.tool_device_name, 'Tool communication device')
        self._declare('tool_tcp_port', defaults.tool_tcp_port, 'Tool communication TCP port')
        self._declare('activation_timeout_s', defaults.activation_timeout_s,
                      'Time for the driver to start and report its status on activation in s')
        self._declare('dashboard_probe_period_s', defaults.dashboard_probe_period_s,
                      'Dashboard connection probe period in s')
        self._declare('dashboard_probe_timeout_s', defaults.dashboard_probe_timeout_s,
                      'Dashboard connection probe response timeout in s')

    def _build_config(self) -> UrRobotControllerConfigDTO:
        names = (
            'flange_frame', 'tf_timeout_s', 'service_timeout_s', 'ur_type', 'robot_ip', 'controllers_file',
            'update_rate_config_file', 'tf_prefix', 'controller_spawner_timeout',
            'initial_joint_controller', 'activate_joint_controller', 'use_tool_communication', 'tool_device_name',
            'tool_tcp_port', 'activation_timeout_s', 'dashboard_probe_period_s', 'dashboard_probe_timeout_s',
        )
        return UrRobotControllerConfigDTO(**{name: self._param(name) for name in names})

    def _vendor_configure(self) -> None:
        group = self._service_group
        self._dashboard = UrDashboardClient(self, group, self.ur_config.service_timeout_s)
        self._resend_program_client = self.create_client(Trigger, self.DRIVER_RESEND_PROGRAM_SERVICE, callback_group=group)
        self._set_payload_client = self.create_client(UrSetPayload, self.DRIVER_SET_PAYLOAD_SERVICE, callback_group=group)

    def _vendor_activate(self) -> RobotStatusDTO:
        config = self.ur_config
        deadline = monotonic() + config.activation_timeout_s
        self._tracker.start(self, self._service_group)
        self._start_driver(config)

        dashboard = self._require(self._dashboard)
        if not dashboard.wait_until_available(self._remaining(deadline)):
            raise RobotControllerError(
                f'dashboard client not available within {config.activation_timeout_s} s '
                f'(is the robot reachable at {config.robot_ip}?)')
        self._tracker.update(dashboard_ok=dashboard.probe(config.dashboard_probe_timeout_s))
        if self._tracker.snapshot.dashboard_ok:
            mismatch = ur_model_mismatch(config.ur_type, dashboard.robot_model(), dashboard.polyscope_major_version())
            if mismatch:
                raise RobotControllerError(mismatch)

        self._tracker.wait_for(self._status_received, self._remaining(deadline))
        if program_restart_allowed(self._tracker.snapshot):
            self._restart_program(deadline)
        return map_ur_status(self._tracker.snapshot)

    def _vendor_start_monitoring(self) -> None:
        self._tracker.set_on_change(lambda snapshot: self._report_status(map_ur_status(snapshot)))
        self._report_status(map_ur_status(self._tracker.snapshot))
        self._probe_timer = self.create_timer(
            self.ur_config.dashboard_probe_period_s, self._on_probe_timer,
            callback_group=self._service_group, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _vendor_deactivate(self) -> None:
        if self._probe_timer is not None:
            self.destroy_timer(self._probe_timer)
            self._probe_timer = None
        self._tracker.stop()
        launch, self._launch = self._launch, None
        if launch is not None and not launch.stop(self.DRIVER_STOP_TIMEOUT_S):
            self.get_logger().error('The robot driver launch did not stop')

    def _vendor_cleanup(self) -> None:
        if self._dashboard is not None:
            self._dashboard.destroy()
            self._dashboard = None
        for client in (self._resend_program_client, self._set_payload_client):
            if client is not None:
                self.destroy_client(client)
        self._resend_program_client = None
        self._set_payload_client = None

    def _apply_payload(self, payload: PayloadDTO) -> None:
        request = UrSetPayload.Request()
        request.mass = payload.mass
        request.center_of_gravity = Vector3(
            x=payload.center_of_mass[0], y=payload.center_of_mass[1], z=payload.center_of_mass[2])
        request.ixx, request.iyy, request.izz, request.ixy, request.ixz, request.iyz = payload.inertia
        seconds = int(payload.transition_time_s)
        request.transition_time = Duration(
            sec=seconds, nanosec=int(round((payload.transition_time_s - seconds) * 1e9)))
        timeout_s = self.ur_config.service_timeout_s + payload.transition_time_s
        response = call_service(self._require(self._set_payload_client), request, timeout_s)
        if not response.success:
            raise RobotControllerError('the robot did not accept the payload')
    # endregion vendor hooks

    # region internals
    def _status_received(self, snapshot: UrStatusSnapshotDTO) -> bool:
        return not snapshot.driver_alive or None not in (
            snapshot.robot_mode, snapshot.safety_mode, snapshot.program_running)

    @staticmethod
    def _require(value):
        if value is None:
            raise RobotControllerError('node is not configured')
        return value

    @staticmethod
    def _remaining(deadline: float) -> float:
        return max(deadline - monotonic(), 0.0)

    def _start_driver(self, config: UrRobotControllerConfigDTO) -> None:
        path = os.path.join(get_package_share_directory('robot_controller'), 'launch', self.DRIVER_LAUNCH_FILE)
        launch = Ros2Launch(self.get_logger(), path, config.launch_arguments())
        if not launch.launch(completed_callback=self._on_driver_exited):
            raise RobotControllerError('the robot driver launch could not be started')
        self._launch = launch

    def _on_driver_exited(self) -> None:
        self._tracker.update(driver_alive=False)

    def _restart_program(self, deadline: float) -> None:
        self.get_logger().info('Robot is running but the external control program is not; restarting it')
        response = call_service(
            self._require(self._resend_program_client), Trigger.Request(), self.ur_config.service_timeout_s)
        if not response.success:
            raise RobotControllerError(f'restarting the external control program failed: {response.message}')
        self._tracker.wait_for(lambda s: bool(s.program_running) or not s.driver_alive, self._remaining(deadline))

    def _on_probe_timer(self) -> None:
        dashboard = self._dashboard
        if dashboard is None or not self._probe_lock.acquire(blocking=False):
            return
        try:
            self._tracker.update(dashboard_ok=dashboard.probe(self.ur_config.dashboard_probe_timeout_s))
        finally:
            self._probe_lock.release()
    # endregion internals


def main(args: list[str] | None = None) -> None:
    """Entry point of the ``ur_robot_controller`` executable."""
    run_node(UniversalRobotsRobotController, args)
