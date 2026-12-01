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
"""End-to-end test in a headless simulation: movement controller supervising the simulated robot controller.

Starts the movement controller launch (Gazebo, MoveIt, world managers) and the robot
controller launch with the testbench assets, then checks activation, motion, fault
injection, goal rejection and recovery.
"""

import os
import signal
import uuid
from pathlib import Path
from shutil import copytree, which
from subprocess import DEVNULL, Popen
from time import monotonic, sleep

from geometry_msgs.msg import PoseStamped
from movement_controller.action import ExecuteTrajectory
from movement_controller.msg import TrajectoryPath
from pytest import fixture, mark
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from station_utils.enums import LifecycleStateEnum
from station_utils.msg import Fault
from station_utils.services.node_manager import NodeManager
from tf2_ros import Buffer, TransformListener

from robot_controller.msg import RobotState
from robot_controller.srv import SimulatedRobotError

ASSETS = Path(__file__).resolve().parents[1] / 'testbench' / 'assets'
REPO_ASSETS = Path(__file__).resolve().parents[4] / 'assets'
WORLD_FILE = REPO_ASSETS / 'station.world'
MODELS_DIR = Path('/tmp/station/object_models')
RETRY_PERIOD_S = 2.0
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)

pytestmark = [mark.gazebo, mark.skipif(which('gz') is None, reason='gz is not installed')]


def _wait(predicate, timeout_s: float, period_s: float = 0.2) -> bool:
    deadline = monotonic() + timeout_s
    while monotonic() < deadline:
        if predicate():
            return True
        sleep(period_s)
    return predicate()


def _start(command: list[str], log: Path) -> Popen:
    return Popen(command, stdout=log.open('w'), stderr=-2, stdin=DEVNULL, start_new_session=True)


def _stop(process: Popen) -> None:
    for sig, timeout in ((signal.SIGINT, 20), (signal.SIGKILL, 10)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            return
        try:
            process.wait(timeout=timeout)
            break
        except Exception:  # noqa: BLE001 - escalate on any wait failure
            continue
    try:
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass


@fixture(scope='module')
def stack(tmp_path_factory):
    logs = tmp_path_factory.mktemp('logs')
    # The URDF meshes and the world's model URIs are read from MODELS_DIR
    copytree(REPO_ASSETS / 'models', MODELS_DIR, dirs_exist_ok=True)
    movement = _start([
        'ros2', 'launch', 'movement_controller', 'launch.py', 'simulated:=true',
        f'urdf_file_path:={ASSETS / "simulated_station.urdf"}', f'srdf_file_path:={ASSETS / "station.srdf"}',
        f'world_file:={WORLD_FILE}',
    ], logs / 'movement_controller.log')
    robot = _start(['ros2', 'launch', 'robot_controller', 'simulated_robot_controller.launch.py'],
                   logs / 'robot_controller.log')
    try:
        yield logs
    finally:
        _stop(robot)
        _stop(movement)


class _Probe:
    """Test-side node: lifecycle managers, action client, /fault and robot state observers, TF."""

    def __init__(self, executor) -> None:
        self.node = Node('supervision_test_probe')
        executor.add_node(self.node)
        self.movement = NodeManager(self.node, 'movement_controller', transition_timeout_s=60.0)
        self.robot = NodeManager(self.node, 'robot_controller', service_timeout_s=10.0)
        self.action = ActionClient(self.node, ExecuteTrajectory, 'movement_controller/execute_trajectory')
        self.error_client = self.node.create_client(SimulatedRobotError, '/robot_controller/simulated_robot_error')
        self.faults: list[Fault] = []
        self.node.create_subscription(Fault, '/fault', self.faults.append, LATCHED)
        self.robot_states: list[RobotState] = []
        self.node.create_subscription(RobotState, '/robot_controller/robot_state', self.robot_states.append, LATCHED)
        self.tf = Buffer()
        self._listener = TransformListener(self.tf, self.node)

    def robot_state(self) -> LifecycleStateEnum | None:
        return self.robot.get_state().state

    def last_fault(self) -> Fault | None:
        return self.faults[-1] if self.faults else None

    def inject(self, state: int, description: str = '') -> None:
        assert self.error_client.wait_for_service(timeout_sec=10.0)
        future = self.error_client.call_async(SimulatedRobotError.Request(state=state, description=description))
        assert _wait(future.done, 10.0, 0.05)
        assert future.result().success

    def send_square(self, side_m: float = 0.1):
        """Send a square (4 LIN segments) in the base_link XY plane starting at the current tool0 pose."""
        assert _wait(lambda: self.tf.can_transform('base_link', 'tool0', Time()), 30.0)
        start = self.tf.lookup_transform('base_link', 'tool0', Time()).transform
        paths = []
        for dx, dy in ((side_m, 0.0), (side_m, side_m), (0.0, side_m), (0.0, 0.0)):
            pose = PoseStamped()
            pose.header.frame_id = 'base_link'
            pose.pose.position.x = start.translation.x + dx
            pose.pose.position.y = start.translation.y + dy
            pose.pose.position.z = start.translation.z
            pose.pose.orientation = start.rotation
            paths.append(TrajectoryPath(path_id=str(uuid.uuid4()), motion_type='LIN', target_pose=pose,
                                        tool_frame='tool0'))
        return self.send(ExecuteTrajectory.Goal(paths=paths))

    def send(self, goal: ExecuteTrajectory.Goal):
        assert self.action.wait_for_server(timeout_sec=30.0)
        future = self.action.send_goal_async(goal)
        assert _wait(future.done, 30.0, 0.05)
        return future.result()

    @staticmethod
    def result(handle, timeout_s: float = 120.0):
        future = handle.get_result_async()
        assert _wait(future.done, timeout_s, 0.1)
        return future.result().result


@fixture(scope='module')
def probe(stack, executor):
    probe = _Probe(executor)
    assert _wait(lambda: probe.movement.get_state().state == LifecycleStateEnum.UNCONFIGURED, 90.0, 1.0), \
        f'movement_controller did not come up, see {stack}'
    assert probe.movement.set_parameter(
        'robot_controller_retry_period_s', Parameter('x', value=RETRY_PERIOD_S).get_parameter_value()).success
    return probe


def test_activation_activates_robot_controller(probe):
    assert probe.movement.configure().success
    result = probe.movement.activate()
    assert result.success, result.error_message
    assert probe.robot_state() == LifecycleStateEnum.ACTIVE
    assert _wait(lambda: probe.last_fault() is not None and not probe.last_fault().fault, 10.0)
    assert _wait(lambda: probe.robot_states and probe.robot_states[-1].state == RobotState.OPERATIONAL, 10.0)


def test_square_motion_succeeds(probe):
    handle = probe.send_square()
    assert handle.accepted
    result = probe.result(handle)
    assert result.success, result.error_message
    assert len(result.trajectory_paths_completed) == 4


def test_injected_fault_deactivates_robot_controller_and_rejects_goals(probe):
    probe.inject(RobotState.STOPPED, 'protective stop (test)')
    assert _wait(lambda: probe.robot_state() == LifecycleStateEnum.INACTIVE, 15.0)
    assert _wait(lambda: probe.last_fault() is not None and probe.last_fault().fault, 10.0)
    assert 'STOPPED (protective stop (test))' in probe.last_fault().message
    assert probe.last_fault().source_node == '/movement_controller'
    pose = PoseStamped()
    pose.header.frame_id = 'base_link'
    pose.pose.orientation.w = 1.0
    goal = ExecuteTrajectory.Goal(paths=[TrajectoryPath(
        path_id=str(uuid.uuid4()), motion_type='LIN', target_pose=pose, tool_frame='tool0')])
    assert not probe.send(goal).accepted
    sleep(2 * RETRY_PERIOD_S)
    assert probe.robot_state() == LifecycleStateEnum.INACTIVE
    assert "Transition 'activate' of /robot_controller failed" in probe.last_fault().message


def test_clearing_fault_recovers(probe):
    probe.inject(RobotState.OPERATIONAL)
    assert _wait(lambda: probe.robot_state() == LifecycleStateEnum.ACTIVE, 4 * RETRY_PERIOD_S + 20.0)
    assert _wait(lambda: not probe.last_fault().fault, 10.0)
    handle = probe.send_square()
    assert handle.accepted
    assert probe.result(handle).success


def test_deactivation_and_cleanup_cascade(probe):
    assert probe.movement.deactivate().success
    assert probe.robot_state() == LifecycleStateEnum.INACTIVE
    assert probe.movement.cleanup().success
    assert probe.robot_state() == LifecycleStateEnum.UNCONFIGURED
