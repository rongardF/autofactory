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
"""Unit tests of the robot controller supervision (supervisor and movement controller integration)."""

import time
from unittest.mock import MagicMock, patch

import pytest
import rclpy
from rclpy.action import GoalResponse
from rclpy.lifecycle.node import LifecycleState, TransitionCallbackReturn
from rclpy.node import Node
from robot_controller.msg import RobotState
from station_utils.enums import LifecycleStateEnum
from station_utils.models.node_manager_result_dto import GetStateResultDTO, NodeManagerResultDTO

from movement_controller.movement_controller import MovementController
from movement_controller.services.robot_controller_supervisor import RobotControllerSupervisor

OK = NodeManagerResultDTO(success=True)


@pytest.fixture(scope='module')
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def manager():
    with patch('movement_controller.services.robot_controller_supervisor.NodeManager') as cls:
        instance = cls.return_value
        instance.get_state.return_value = GetStateResultDTO(success=True, state=LifecycleStateEnum.ACTIVE)
        instance.configure.return_value = OK
        instance.activate.return_value = OK
        instance.deactivate.return_value = OK
        instance.cleanup.return_value = OK
        instance.register_state_callback.return_value = 1
        yield instance


@pytest.fixture
def supervisor(ros_context, manager):
    node = Node('supervisor_test_node')
    events = {'fault': [], 'recovered': 0}
    sup = RobotControllerSupervisor(
        node, 'robot_controller', retry_period_s=0.05, transition_timeout_s=1.0,
        on_fault=events['fault'].append,
        on_recovered=lambda: events.__setitem__('recovered', events['recovered'] + 1))
    sup.events = events
    yield sup
    sup.destroy()
    node.destroy_node()


def _state(manager, *states):
    manager.get_state.side_effect = [GetStateResultDTO(success=True, state=s) for s in states] + [
        GetStateResultDTO(success=True, state=states[-1])] * 100


def _robot_state(state: int, description: str = '') -> RobotState:
    return RobotState(state=state, description=description)


def _wait(predicate, timeout=2.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return predicate()


def test_ensure_active_configures_and_activates_unconfigured(supervisor, manager):
    _state(manager, LifecycleStateEnum.UNCONFIGURED)
    assert supervisor.ensure_active().success
    manager.configure.assert_called_once()
    manager.activate.assert_called_once()


def test_ensure_active_leaves_active_controller_alone(supervisor, manager):
    assert supervisor.ensure_active().success
    manager.activate.assert_not_called()


def test_ensure_active_returns_transition_error(supervisor, manager):
    _state(manager, LifecycleStateEnum.INACTIVE)
    manager.activate.return_value = NodeManagerResultDTO(success=False, error_message='protective stop')
    result = supervisor.ensure_active()
    assert (result.success, result.error_message) == (False, 'protective stop')


def test_non_operational_state_is_a_fault_and_deactivates(supervisor, manager):
    supervisor.start()
    _state(manager, LifecycleStateEnum.ACTIVE, LifecycleStateEnum.INACTIVE)
    manager.activate.return_value = NodeManagerResultDTO(success=False, error_message='still stopped')
    supervisor._on_robot_state(_robot_state(RobotState.STOPPED, 'safety_mode=PROTECTIVE_STOP'))
    assert not supervisor.is_operational
    assert supervisor.events['fault'][0] == 'Robot controller reported STOPPED (safety_mode=PROTECTIVE_STOP)'
    assert _wait(lambda: manager.deactivate.called)
    assert _wait(lambda: 'still stopped' in supervisor.events['fault'])
    assert supervisor.fault_message == 'still stopped'


def test_operational_state_is_not_a_fault(supervisor):
    supervisor.start()
    supervisor._on_robot_state(_robot_state(RobotState.OPERATIONAL))
    assert supervisor.is_operational
    assert supervisor.events['fault'] == []


def test_retry_recovers(supervisor, manager):
    supervisor.start()
    _state(manager, LifecycleStateEnum.ACTIVE, LifecycleStateEnum.INACTIVE)
    supervisor._on_robot_state(_robot_state(RobotState.CONNECTION_LOSS))
    assert _wait(lambda: supervisor.events['recovered'] == 1)
    assert supervisor.is_operational
    assert supervisor.fault_message == ''


def test_failed_retry_without_detail_reports_unknown_fault(supervisor, manager):
    supervisor.start()
    _state(manager, LifecycleStateEnum.ACTIVE, LifecycleStateEnum.INACTIVE)
    manager.activate.return_value = NodeManagerResultDTO(success=False, error_message='')
    supervisor._on_robot_state(_robot_state(RobotState.ERROR))
    assert _wait(lambda: RobotControllerSupervisor.UNKNOWN_FAULT_MESSAGE in supervisor.events['fault'])


def test_robot_controller_going_offline_is_a_fault(supervisor):
    supervisor.start()
    supervisor._on_lifecycle_state(LifecycleStateEnum.OFFLINE)
    assert 'is not running' in supervisor.events['fault'][0]


def test_no_fault_reported_after_stop(supervisor):
    supervisor.start()
    supervisor.stop()
    supervisor._on_robot_state(_robot_state(RobotState.STOPPED))
    assert supervisor.events['fault'] == []
    assert not supervisor.is_operational


def test_cleanup_deactivates_first(supervisor, manager):
    _state(manager, LifecycleStateEnum.ACTIVE, LifecycleStateEnum.INACTIVE)
    assert supervisor.cleanup_robot_controller().success
    manager.deactivate.assert_called_once()
    manager.cleanup.assert_called_once()


# region movement controller integration
@pytest.fixture
def node(ros_context):
    n = MovementController()
    n._transition_error_publisher = MagicMock()
    n._supervisor = MagicMock()
    n._supervisor.is_operational = True
    n._supervisor.fault_message = ''
    yield n
    n.destroy_node()


def _published_faults(node):
    return [(c.args[0].fault, c.args[0].message) for c in node._fault_pub.publish.call_args_list]


def test_activation_fails_with_robot_controller_error(node):
    node._supervisor.ensure_active.return_value = NodeManagerResultDTO(
        success=False, error_message="Transition 'activate' of /robot_controller failed: Robot not operational")
    result = node.on_activate(LifecycleState(label='inactive', state_id=2))
    assert result == TransitionCallbackReturn.FAILURE
    (msg,) = [c.args[0].message for c in node._transition_error_publisher.publish.call_args_list]
    assert msg == "Robot controller activation failed: Transition 'activate' of /robot_controller failed: " \
                  'Robot not operational'


def test_fault_stops_motion_and_publishes_fault_once(node):
    node._fault_pub = MagicMock()
    node._planner_service = MagicMock()
    node._cancellation_pub = MagicMock()
    node._on_robot_fault('Robot controller reported STOPPED (x)')
    node._on_robot_fault('Robot controller reported STOPPED (x)')
    node._planner_service.cancel.assert_called()
    assert node._cancellation_pub.publish.call_args.args[0].data == 'stop'
    assert _published_faults(node) == [(True, 'Robot controller reported STOPPED (x)')]
    node._on_robot_recovered()
    assert _published_faults(node)[-1] == (False, '')


def test_goal_rejected_while_robot_not_operational(node):
    node._supervisor.is_operational = False
    node._supervisor.fault_message = 'protective stop'
    assert node._goal_callback(MagicMock()) == GoalResponse.REJECT


def test_deactivate_and_cleanup_cascade_to_robot_controller(node):
    supervisor = node._supervisor
    supervisor.deactivate_robot_controller.return_value = OK
    supervisor.cleanup_robot_controller.return_value = OK
    with patch('movement_controller.movement_controller.sleep'):
        assert node.on_deactivate(LifecycleState(label='active', state_id=3)) == TransitionCallbackReturn.SUCCESS
    supervisor.stop.assert_called_once()
    supervisor.deactivate_robot_controller.assert_called_once()
    assert node.on_cleanup(LifecycleState(label='inactive', state_id=2)) == TransitionCallbackReturn.SUCCESS
    supervisor.cleanup_robot_controller.assert_called_once()
    supervisor.destroy.assert_called_once()
    assert node._supervisor is None
# endregion movement controller integration
