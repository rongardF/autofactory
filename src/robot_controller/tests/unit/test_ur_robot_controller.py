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
"""Unit tests of the Universal Robots robot controller with the driver, dashboard and services faked."""

from unittest.mock import MagicMock

import pytest
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger
from ur_msgs.srv import SetPayload as UrSetPayload

import robot_controller.ur_robot_controller as module
from robot_controller.msg import RobotState
from robot_controller.srv import SetPayload
from robot_controller.ur_robot_controller import UniversalRobotsRobotController

SUCCESS = TransitionCallbackReturn.SUCCESS
FAILURE = TransitionCallbackReturn.FAILURE
RUNNING, IDLE = 7, 5
NORMAL, PROTECTIVE_STOP = 1, 3


class _FakeLaunch:
    instances: list['_FakeLaunch'] = []
    start_ok = True
    on_launch = None

    def __init__(self, logger, path, arguments) -> None:
        self.path = path
        self.arguments = arguments
        self.stopped = False
        self.completed_callback = None
        _FakeLaunch.instances.append(self)

    def launch(self, completed_callback=None) -> bool:
        self.completed_callback = completed_callback
        if _FakeLaunch.on_launch is not None:
            _FakeLaunch.on_launch()
        return _FakeLaunch.start_ok

    def stop(self, timeout_s: float = 10.0) -> bool:
        self.stopped = True
        return True


@pytest.fixture
def services(monkeypatch):
    """Fake of every call_service target; records requests and returns configurable responses."""
    calls = {'resend': [], 'payload': []}
    responses = {'resend': Trigger.Response(success=True), 'payload': UrSetPayload.Response(success=True)}

    def fake_call_service(client, request, timeout_s, cancel=None):
        key = 'resend' if isinstance(request, Trigger.Request) else 'payload'
        calls[key].append(request)
        return responses[key]

    monkeypatch.setattr(module, 'call_service', fake_call_service)
    return calls, responses


@pytest.fixture
def node(monkeypatch, services):
    _FakeLaunch.instances = []
    _FakeLaunch.start_ok = True
    monkeypatch.setattr(module, 'Ros2Launch', _FakeLaunch)
    node = UniversalRobotsRobotController('ur_under_test')
    node._transition_error_publisher = MagicMock()
    node.set_parameters([
        Parameter('ur_type', value='ur10e'), Parameter('robot_ip', value='192.168.1.9'),
        Parameter('activation_timeout_s', value=0.3),
    ])
    assert node.trigger_configure() == SUCCESS
    node._dashboard.destroy()
    node._dashboard = MagicMock()
    node._dashboard.wait_until_available.return_value = True
    node._dashboard.probe.return_value = True
    node._dashboard.robot_model.return_value = 'UR10'
    node._dashboard.polyscope_major_version.return_value = 5
    _driver_reports(node, robot_mode=RUNNING, safety_mode=NORMAL, program_running=True)
    yield node
    _FakeLaunch.on_launch = None
    node.destroy_node()


def _driver_reports(node, **status) -> None:
    _FakeLaunch.on_launch = lambda: node._tracker.update(**status)


def _errors(node) -> list[str]:
    return [c.args[0].message for c in node._transition_error_publisher.publish.call_args_list]


def test_activation_starts_driver_and_succeeds(node):
    assert node.trigger_activate() == SUCCESS
    (launch,) = _FakeLaunch.instances
    assert launch.path.endswith('ur_nodes.launch.py')
    assert launch.arguments['ur_type'] == 'ur10e'
    assert launch.arguments['robot_ip'] == '192.168.1.9'
    assert node.last_status.is_operational
    assert node._probe_timer is not None


def test_deactivation_stops_driver(node):
    node.trigger_activate()
    assert node.trigger_deactivate() == SUCCESS
    assert _FakeLaunch.instances[0].stopped
    assert node._probe_timer is None


def test_driver_launch_failure(node):
    _FakeLaunch.start_ok = False
    assert node.trigger_activate() == FAILURE
    assert 'could not be started' in _errors(node)[0]


def test_dashboard_unavailable_fails_and_stops_driver(node):
    node._dashboard.wait_until_available.return_value = False
    assert node.trigger_activate() == FAILURE
    assert 'dashboard client not available' in _errors(node)[0]
    assert _FakeLaunch.instances[0].stopped


def test_model_mismatch_fails(node):
    node._dashboard.polyscope_major_version.return_value = 3
    assert node.trigger_activate() == FAILURE
    assert "expected robot model 'ur10e'" in _errors(node)[0]
    assert _FakeLaunch.instances[0].stopped


def test_protective_stop_fails_without_restarting_program(node, services):
    _driver_reports(node, robot_mode=RUNNING, safety_mode=PROTECTIVE_STOP, program_running=False)
    assert node.trigger_activate() == FAILURE
    assert _errors(node) == [
        'Robot not operational: STOPPED (safety_mode=PROTECTIVE_STOP, external control program not running)']
    assert services[0]['resend'] == []


def test_powered_off_robot_is_not_powered_on(node, services):
    _driver_reports(node, robot_mode=IDLE, safety_mode=NORMAL, program_running=False)
    assert node.trigger_activate() == FAILURE
    assert 'robot_mode=IDLE' in _errors(node)[0]
    assert services[0]['resend'] == []


def test_program_is_restarted_when_it_is_the_only_problem(node, services, monkeypatch):
    calls, _ = services
    _driver_reports(node, robot_mode=RUNNING, safety_mode=NORMAL, program_running=False)
    original = module.call_service

    def restart_starts_program(client, request, timeout_s, cancel=None):
        response = original(client, request, timeout_s, cancel)
        node._tracker.update(program_running=True)
        return response

    monkeypatch.setattr(module, 'call_service', restart_starts_program)
    assert node.trigger_activate() == SUCCESS
    assert len(calls['resend']) == 1


def test_missing_status_times_out_as_connection_loss(node):
    _driver_reports(node)
    assert node.trigger_activate() == FAILURE
    assert 'CONNECTION_LOSS' in _errors(node)[0]
    assert 'robot_mode not received' in _errors(node)[0]


@pytest.mark.parametrize('trigger', ['driver_exit', 'probe_failure'])
def test_connection_loss_while_active_is_reported(node, monkeypatch, trigger):
    node.trigger_activate()
    spy = MagicMock()
    monkeypatch.setattr(node._state_publisher, 'publish', spy)
    if trigger == 'driver_exit':
        _FakeLaunch.instances[0].completed_callback()
    else:
        node._dashboard.probe.return_value = False
        node._on_probe_timer()
    (msg,) = [c.args[0] for c in spy.call_args_list]
    assert msg.state == RobotState.CONNECTION_LOSS


def test_protective_stop_while_active_is_reported(node, monkeypatch):
    node.trigger_activate()
    spy = MagicMock()
    monkeypatch.setattr(node._state_publisher, 'publish', spy)
    node._tracker.update(safety_mode=PROTECTIVE_STOP)
    (msg,) = [c.args[0] for c in spy.call_args_list]
    assert (msg.state, msg.description) == (RobotState.STOPPED, 'safety_mode=PROTECTIVE_STOP')


@pytest.mark.parametrize('accepted', [True, False])
def test_payload_is_forwarded_to_driver(node, services, accepted):
    calls, responses = services
    responses['payload'] = UrSetPayload.Response(success=accepted)
    node.trigger_activate()
    request = SetPayload.Request()
    request.payload.inertia.m = 3.0
    request.payload.inertia.com.z = 0.1
    request.payload.inertia.izz = 0.02
    request.transition_time.sec, request.transition_time.nanosec = 1, 250_000_000
    response = node._on_set_payload(request, SetPayload.Response())
    assert response.success is accepted
    (sent,) = calls['payload']
    assert sent.mass == pytest.approx(3.0)
    assert sent.center_of_gravity.z == pytest.approx(0.1)
    assert sent.izz == pytest.approx(0.02)
    assert (sent.transition_time.sec, sent.transition_time.nanosec) == (1, 250_000_000)
