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
"""Unit tests of the simulated robot controller."""

from unittest.mock import MagicMock

import pytest
from rclpy.lifecycle import TransitionCallbackReturn

from robot_controller.exceptions import RobotControllerError
from robot_controller.msg import RobotState
from robot_controller.simulated_robot_controller import SimulatedRobotController
from robot_controller.srv import SimulatedRobotError

SUCCESS = TransitionCallbackReturn.SUCCESS
FAILURE = TransitionCallbackReturn.FAILURE
CONTROLLERS = ('joint_state_broadcaster', 'joint_trajectory_controller')


@pytest.fixture
def node():
    node = SimulatedRobotController('simulated_under_test')
    node._transition_error_publisher = MagicMock()
    assert node.trigger_configure() == SUCCESS
    node._controller_manager.destroy()
    node._controller_manager = MagicMock()
    node._controller_manager.wait_until_available.return_value = True
    yield node
    node.destroy_node()


def _errors(node) -> list[str]:
    return [c.args[0].message for c in node._transition_error_publisher.publish.call_args_list]


def _inject(node, state, description='') -> SimulatedRobotError.Response:
    request = SimulatedRobotError.Request(state=state, description=description)
    return node._on_simulated_robot_error(request, SimulatedRobotError.Response())


def test_activation_activates_controllers(node):
    assert node.trigger_activate() == SUCCESS
    node._controller_manager.ensure_active.assert_called_once_with(CONTROLLERS)
    assert node.last_status.is_operational


def test_activation_fails_without_controller_manager(node):
    node._controller_manager.wait_until_available.return_value = False
    assert node.trigger_activate() == FAILURE
    assert 'not available' in _errors(node)[0]
    node._controller_manager.deactivate.assert_not_called()


def test_activation_fails_when_controller_cannot_be_activated(node):
    node._controller_manager.ensure_active.side_effect = RobotControllerError('switching controllers failed')
    assert node.trigger_activate() == FAILURE
    assert 'switching controllers failed' in _errors(node)[0]
    node._controller_manager.deactivate.assert_called_once_with(CONTROLLERS)


def test_deactivation_deactivates_all_controllers(node):
    node.trigger_activate()
    assert node.trigger_deactivate() == SUCCESS
    node._controller_manager.deactivate.assert_called_once_with(CONTROLLERS)


def test_injected_error_is_reported_while_active(node, monkeypatch):
    node.trigger_activate()
    spy = MagicMock()
    monkeypatch.setattr(node._state_publisher, 'publish', spy)
    assert _inject(node, RobotState.STOPPED, 'protective stop').success
    (msg,) = [c.args[0] for c in spy.call_args_list]
    assert (msg.state, msg.description) == (RobotState.STOPPED, 'protective stop')


def test_injected_error_persists_until_cleared(node):
    assert _inject(node, RobotState.CONNECTION_LOSS).success
    assert node.trigger_activate() == FAILURE
    assert _errors(node) == ['Robot not operational: CONNECTION_LOSS (simulated connection loss)']
    node._controller_manager.ensure_active.assert_not_called()
    assert node.trigger_activate() == FAILURE
    assert _inject(node, RobotState.OPERATIONAL).success
    assert node.trigger_activate() == SUCCESS


def test_unknown_state_is_rejected(node):
    response = _inject(node, 42)
    assert not response.success
    assert node.injected_status.is_operational


def test_cleanup_clears_injected_error(node):
    _inject(node, RobotState.ERROR)
    node._controller_manager = MagicMock()
    assert node.trigger_cleanup() == SUCCESS
    assert node.injected_status.is_operational
