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
"""Unit tests of the robot controller configuration models."""

import pytest
from pydantic import ValidationError

from robot_controller.enums import RobotModelEnum
from robot_controller.models import SimulatedRobotControllerConfigDTO, UrRobotControllerConfigDTO


def test_ur_config_rejects_simulated_model():
    with pytest.raises(ValidationError):
        UrRobotControllerConfigDTO(ur_type=RobotModelEnum.SIMULATED, robot_ip='10.0.0.1')


def test_ur_launch_arguments_keep_launch_defaults_for_empty_values():
    arguments = UrRobotControllerConfigDTO(ur_type='ur10e', robot_ip='10.0.0.1').launch_arguments()
    assert arguments['ur_type'] == 'ur10e'
    assert arguments['robot_ip'] == '10.0.0.1'
    assert not {'controllers_file', 'update_rate_config_file', 'tf_prefix'} & arguments.keys()


def test_ur_launch_arguments_pass_set_files():
    config = UrRobotControllerConfigDTO(ur_type='ur10e', robot_ip='10.0.0.1', controllers_file='/c.yaml')
    assert config.launch_arguments()['controllers_file'] == '/c.yaml'


def test_simulated_config_requires_controllers():
    with pytest.raises(ValidationError):
        SimulatedRobotControllerConfigDTO(controllers=())
