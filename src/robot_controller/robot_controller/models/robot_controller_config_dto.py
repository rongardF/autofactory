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
"""Frozen configuration of the robot controller nodes, built from their parameters."""

from __future__ import annotations

from pydantic import BaseModel, ConfigDict, Field, field_validator

from robot_controller.enums.robot_model_enum import RobotModelEnum


class BaseRobotControllerConfigDTO(BaseModel):
    """Configuration shared by every robot controller."""

    model_config = ConfigDict(frozen=True)

    flange_frame: str = Field(default='tool0', min_length=1, description='Frame the robot expects the payload in')
    tf_timeout_s: float = Field(default=1.0, gt=0.0, description='Timeout of the payload frame TF lookup in s')
    service_timeout_s: float = Field(
        default=5.0, gt=0.0, description='Timeout of a single service call to the robot driver in s'
    )


class SimulatedRobotControllerConfigDTO(BaseRobotControllerConfigDTO):
    """Configuration of the simulated robot controller."""

    controller_manager_name: str = Field(
        default='/controller_manager', min_length=1, description='Controller manager started by gz_ros2_control'
    )
    controller_manager_timeout_s: float = Field(
        default=30.0, gt=0.0, description='Time to wait for the controller manager services on activation in s'
    )
    controllers: tuple[str, ...] = Field(
        default=('joint_state_broadcaster', 'joint_trajectory_controller'),
        min_length=1,
        description='Controllers activated on activation and deactivated on deactivation',
    )


class UrRobotControllerConfigDTO(BaseRobotControllerConfigDTO):
    """Configuration of the Universal Robots robot controller."""

    ur_type: RobotModelEnum = Field(description='Expected UR model, verified against the robot on activation')
    robot_ip: str = Field(min_length=1, description='IP address of the robot')
    controllers_file: str = Field(default='', description='ros2_control controllers file; empty = driver default')
    update_rate_config_file: str = Field(
        default='', description='Controller manager update rate file; empty = driver default for ur_type'
    )
    tf_prefix: str = Field(default='', description='tf_prefix substituted into the controllers file')
    controller_spawner_timeout: int = Field(default=10, gt=0, description='Controller spawner timeout in s')
    initial_joint_controller: str = Field(
        default='joint_trajectory_controller', min_length=1, description='Initially loaded motion controller'
    )
    activate_joint_controller: bool = Field(default=True, description='Activate the initial motion controller')
    use_tool_communication: bool = Field(default=False, description='Start the tool communication bridge')
    tool_device_name: str = Field(default='/tmp/ttyUR', min_length=1, description='Tool communication device')
    tool_tcp_port: int = Field(default=54321, ge=1, le=65535, description='Tool communication TCP port')
    activation_timeout_s: float = Field(
        default=30.0, gt=0.0, description='Time for the driver to start and report its status on activation in s'
    )
    dashboard_probe_period_s: float = Field(default=1.0, gt=0.0, description='Dashboard connection probe period in s')
    dashboard_probe_timeout_s: float = Field(
        default=2.0, gt=0.0, description='Dashboard connection probe response timeout in s'
    )

    @field_validator('ur_type')
    @classmethod
    def _is_universal_robots(cls, value: RobotModelEnum) -> RobotModelEnum:
        if not value.is_universal_robots:
            raise ValueError(f"'{value.value}' is not a Universal Robots model")
        return value

    def launch_arguments(self) -> dict[str, str]:
        """Arguments of ``ur_nodes.launch.py``; empty values keep the launch defaults."""
        arguments = {
            'ur_type': self.ur_type.value,
            'robot_ip': self.robot_ip,
            'controller_spawner_timeout': str(self.controller_spawner_timeout),
            'initial_joint_controller': self.initial_joint_controller,
            'activate_joint_controller': str(self.activate_joint_controller).lower(),
            'use_tool_communication': str(self.use_tool_communication).lower(),
            'tool_device_name': self.tool_device_name,
            'tool_tcp_port': str(self.tool_tcp_port),
        }
        if self.tf_prefix:
            arguments['tf_prefix'] = self.tf_prefix
        if self.controllers_file:
            arguments['controllers_file'] = self.controllers_file
        if self.update_rate_config_file:
            arguments['update_rate_config_file'] = self.update_rate_config_file
        return arguments
