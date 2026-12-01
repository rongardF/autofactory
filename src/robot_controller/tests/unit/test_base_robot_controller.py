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
"""Unit tests of the lifecycle skeleton shared by the robot controllers."""

import math
from unittest.mock import MagicMock

import pytest
from geometry_msgs.msg import TransformStamped
from rclpy.lifecycle import TransitionCallbackReturn

from robot_controller.base_robot_controller import BaseRobotController
from robot_controller.enums import RobotStateEnum
from robot_controller.exceptions import RobotControllerError
from robot_controller.models import BaseRobotControllerConfigDTO, RobotStatusDTO
from robot_controller.msg import RobotState
from robot_controller.srv import SetPayload

SUCCESS = TransitionCallbackReturn.SUCCESS
FAILURE = TransitionCallbackReturn.FAILURE
OPERATIONAL = RobotStatusDTO(state=RobotStateEnum.OPERATIONAL)


class _Controller(BaseRobotController):
    def __init__(self) -> None:
        self.calls: list[str] = []
        super().__init__('robot_controller_under_test')
        self.activate_result: RobotStatusDTO | Exception = OPERATIONAL
        self.applied = []
        self.apply_error: Exception | None = None

    def _declare_vendor_parameters(self) -> None:
        self.calls.append('declare')

    def _build_config(self) -> BaseRobotControllerConfigDTO:
        return BaseRobotControllerConfigDTO(
            flange_frame=self._param('flange_frame'), tf_timeout_s=self._param('tf_timeout_s'))

    def _vendor_configure(self) -> None:
        self.calls.append('configure')

    def _vendor_activate(self) -> RobotStatusDTO:
        self.calls.append('activate')
        if isinstance(self.activate_result, Exception):
            raise self.activate_result
        return self.activate_result

    def _vendor_start_monitoring(self) -> None:
        self.calls.append('monitor')

    def _vendor_deactivate(self) -> None:
        self.calls.append('deactivate')

    def _vendor_cleanup(self) -> None:
        self.calls.append('cleanup')

    def _apply_payload(self, payload) -> None:
        if self.apply_error is not None:
            raise self.apply_error
        self.applied.append(payload)


@pytest.fixture
def node():
    node = _Controller()
    node._transition_error_publisher = MagicMock()
    yield node
    node.destroy_node()


def _errors(node) -> list[str]:
    return [c.args[0].message for c in node._transition_error_publisher.publish.call_args_list]


def _activate(node) -> TransitionCallbackReturn:
    assert node.trigger_configure() == SUCCESS
    return node.trigger_activate()


def test_invalid_parameter_fails_configure(node):
    node.set_parameters([rclpy_parameter('tf_timeout_s', -1.0)])
    assert node.trigger_configure() == FAILURE
    assert 'Invalid parameters' in _errors(node)[0]


def test_activation_creates_interfaces_and_publishes_state(node):
    assert _activate(node) == SUCCESS
    assert node.calls == ['declare', 'configure', 'activate', 'monitor']
    assert node.count_publishers('/robot_controller_under_test/robot_state') == 1
    assert node.last_status == OPERATIONAL


@pytest.mark.parametrize('result, reason', [
    (RobotStatusDTO(state=RobotStateEnum.STOPPED, description='safety_mode=PROTECTIVE_STOP'),
     'Robot not operational: STOPPED (safety_mode=PROTECTIVE_STOP)'),
    (RobotControllerError('driver did not start'), 'Activation failed: driver did not start'),
])
def test_failed_activation_cleans_up_and_reports(node, result, reason):
    node.activate_result = result
    assert _activate(node) == FAILURE
    assert node.calls[-1] == 'deactivate'
    assert _errors(node) == [reason]
    assert node.count_publishers('/robot_controller_under_test/robot_state') == 0
    assert node.last_status is None


def test_status_published_only_on_change_and_only_while_active(node, monkeypatch):
    _activate(node)
    spy = MagicMock()
    monkeypatch.setattr(node._state_publisher, 'publish', spy)
    stopped = RobotStatusDTO(state=RobotStateEnum.STOPPED, description='x')
    node._report_status(OPERATIONAL)
    node._report_status(stopped)
    node._report_status(stopped)
    assert [c.args[0].state for c in spy.call_args_list] == [RobotState.STOPPED]
    assert node.trigger_deactivate() == SUCCESS
    node._report_status(OPERATIONAL)
    assert node.count_publishers('/robot_controller_under_test/robot_state') == 0
    assert node.calls[-1] == 'deactivate'


def test_shutdown_from_active_deactivates_and_cleans_up(node):
    _activate(node)
    assert node.trigger_shutdown() == SUCCESS
    assert node.calls[-2:] == ['deactivate', 'cleanup']


def _request(frame_id='', mass=1.5, com=(0.0, 0.0, 0.1), transition=(0, 500_000_000)) -> SetPayload.Request:
    request = SetPayload.Request()
    request.payload.header.frame_id = frame_id
    request.payload.inertia.m = mass
    request.payload.inertia.com.x, request.payload.inertia.com.y, request.payload.inertia.com.z = com
    request.payload.inertia.ixx = 0.01
    request.transition_time.sec, request.transition_time.nanosec = transition
    return request


def test_set_payload_in_flange_frame(node):
    _activate(node)
    response = node._on_set_payload(_request(), SetPayload.Response())
    assert response.success, response.error_message
    (payload,) = node.applied
    assert payload.frame_id == 'tool0'
    assert payload.transition_time_s == pytest.approx(0.5)


def test_set_payload_transforms_from_rigid_frame(node):
    _activate(node)
    transform = TransformStamped()
    transform.header.frame_id = 'tool0'
    transform.child_frame_id = 'tcp'
    transform.transform.translation.z = 0.2
    transform.transform.rotation.z = math.sin(math.pi / 4)
    transform.transform.rotation.w = math.cos(math.pi / 4)
    node._tf_buffer.set_transform_static(transform, 'test')
    response = node._on_set_payload(_request(frame_id='tcp', com=(0.1, 0.0, 0.0)), SetPayload.Response())
    assert response.success, response.error_message
    assert node.applied[0].center_of_mass == pytest.approx((0.0, 0.1, 0.2), abs=1e-12)


@pytest.mark.parametrize('request_kwargs, error, expected', [
    ({'mass': -1.0}, None, 'Set payload failed'),
    ({'frame_id': 'unknown_frame'}, None, "cannot transform 'unknown_frame'"),
    ({}, RobotControllerError('robot rejected payload'), 'robot rejected payload'),
])
def test_set_payload_failures_are_reported(node, request_kwargs, error, expected):
    node.set_parameters([rclpy_parameter('tf_timeout_s', 0.05)])
    _activate(node)
    node.apply_error = error
    response = node._on_set_payload(_request(**request_kwargs), SetPayload.Response())
    assert not response.success
    assert expected in response.error_message


def rclpy_parameter(name, value):
    from rclpy.parameter import Parameter
    return Parameter(name, value=value)
