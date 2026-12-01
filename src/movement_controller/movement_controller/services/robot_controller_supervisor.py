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
"""Drive the lifecycle of the robot controller node and react to the robot state it reports.

While supervising, a robot state other than ``OPERATIONAL`` (or the robot controller
leaving ``active``) is a fault: the robot controller is deactivated and re-activated
periodically until an activation succeeds again.
"""

from __future__ import annotations

from collections.abc import Callable
from threading import Event, Lock, Thread

from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from robot_controller.msg import RobotState
from robot_controller.models.robot_status_dto import RobotStatusDTO
from station_utils.enums import LifecycleStateEnum
from station_utils.models.node_manager_result_dto import NodeManagerResultDTO
from station_utils.services.node_manager import NodeManager
from station_utils.utils.node_names import fully_qualified_name


FaultCallback = Callable[[str], None]
RecoveredCallback = Callable[[], None]


class RobotControllerSupervisor:
    """Configure/activate the robot controller and keep it operational while supervising."""

    UNKNOWN_FAULT_MESSAGE = 'Unknown fault with robot controller'
    ROBOT_STATE_QOS = QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
    )

    def __init__(
        self,
        node: Node,
        robot_controller_node_name: str,
        retry_period_s: float,
        transition_timeout_s: float,
        on_fault: FaultCallback,
        on_recovered: RecoveredCallback,
    ) -> None:
        """Create the lifecycle manager of the robot controller; nothing is started yet.

        :param node: Owning node, spun by a multi-threaded executor.
        :param robot_controller_node_name: Name of the robot controller node.
        :param retry_period_s: Wall-clock period of the re-activation attempts while faulted.
        :param transition_timeout_s: Bound for one lifecycle transition of the robot controller.
        :param on_fault: Called with a fault description when a fault is detected and after every
            failed re-activation attempt.
        :param on_recovered: Called after a successful re-activation.
        """
        self._node = node
        self._logger = node.get_logger()
        self._name = fully_qualified_name(robot_controller_node_name)
        self._retry_period_s = retry_period_s
        self._on_fault = on_fault
        self._on_recovered = on_recovered
        self._manager = NodeManager(node, self._name, transition_timeout_s=transition_timeout_s)
        self._manager.monitor_transition_errors(True)
        self._callback_group = ReentrantCallbackGroup()
        self._lock = Lock()
        self._supervising = False
        self._operational = False
        self._fault_message = ''
        self._wake = Event()
        self._stop = Event()
        self._worker: Thread | None = None
        self._subscription = None
        self._state_callback_handle: int | None = None

    @property
    def robot_controller_name(self) -> str:
        """Fully qualified name of the robot controller node."""
        return self._name

    @property
    def is_operational(self) -> bool:
        """True while supervising and the robot controller is active and operational."""
        with self._lock:
            return self._supervising and self._operational

    @property
    def fault_message(self) -> str:
        """Description of the current fault; empty if there is none."""
        with self._lock:
            return '' if self._operational else self._fault_message

    def ensure_active(self) -> NodeManagerResultDTO:
        """Configure (if needed) and activate the robot controller; blocks until done."""
        state = self._manager.get_state()
        if not state.success:
            return NodeManagerResultDTO(success=False, error_message=state.error_message)
        if state.state == LifecycleStateEnum.ACTIVE:
            return NodeManagerResultDTO(success=True)
        if state.state == LifecycleStateEnum.UNCONFIGURED:
            result = self._manager.configure()
            if not result.success:
                return result
        elif state.state != LifecycleStateEnum.INACTIVE:
            return NodeManagerResultDTO(
                success=False, error_message=f'Robot controller {self._name} is {state.state.value}')
        return self._manager.activate()

    def deactivate_robot_controller(self) -> NodeManagerResultDTO:
        """Deactivate the robot controller if it is active."""
        state = self._manager.get_state()
        if state.success and state.state == LifecycleStateEnum.ACTIVE:
            return self._manager.deactivate()
        return NodeManagerResultDTO(success=True)

    def cleanup_robot_controller(self) -> NodeManagerResultDTO:
        """Deactivate (if needed) and clean up the robot controller."""
        result = self.deactivate_robot_controller()
        if not result.success:
            return result
        state = self._manager.get_state()
        if state.success and state.state == LifecycleStateEnum.INACTIVE:
            return self._manager.cleanup()
        return NodeManagerResultDTO(success=True)

    def start(self) -> None:
        """Start supervising an active, operational robot controller."""
        self.stop()
        with self._lock:
            self._supervising = True
            self._operational = True
            self._fault_message = ''
        self._stop.clear()
        self._wake.clear()
        self._subscription = self._node.create_subscription(
            RobotState, f'{self._name}/robot_state', self._on_robot_state, self.ROBOT_STATE_QOS,
            callback_group=self._callback_group)
        self._state_callback_handle = self._manager.register_state_callback(self._on_lifecycle_state)
        self._worker = Thread(target=self._run, name='robot_controller_supervisor', daemon=True)
        self._worker.start()

    def stop(self) -> None:
        """Stop supervising; the robot controller's lifecycle state is left unchanged."""
        with self._lock:
            self._supervising = False
        self._stop.set()
        self._wake.set()
        worker, self._worker = self._worker, None
        if worker is not None:
            worker.join()
        if self._state_callback_handle is not None:
            self._manager.unregister_state_callback(self._state_callback_handle)
            self._state_callback_handle = None
        if self._subscription is not None:
            self._node.destroy_subscription(self._subscription)
            self._subscription = None

    def destroy(self) -> None:
        """Stop supervising and release the lifecycle manager."""
        self.stop()
        self._manager.destroy()

    # region internals
    def _on_robot_state(self, msg: RobotState) -> None:
        status = RobotStatusDTO.from_msg(msg)
        if not status.is_operational:
            self._report_fault(f'Robot controller reported {status.summary()}')

    def _on_lifecycle_state(self, state: LifecycleStateEnum) -> None:
        if state == LifecycleStateEnum.OFFLINE:
            self._report_fault(f'Robot controller {self._name} is not running')
        elif state != LifecycleStateEnum.ACTIVE:
            self._report_fault(f'Robot controller {self._name} became {state.value}')

    def _report_fault(self, message: str) -> None:
        with self._lock:
            if not self._supervising or not self._operational:
                return
            self._operational = False
            self._fault_message = message
        self._logger.error(f'Robot fault: {message}')
        self._wake.set()
        self._on_fault(message)

    def _run(self) -> None:
        """Worker: deactivate the robot controller on a fault, then re-activate it periodically."""
        while not self._stop.is_set():
            self._wake.wait()
            self._wake.clear()
            if self._stop.is_set() or self.is_operational:
                continue
            result = self.deactivate_robot_controller()
            if not result.success:
                self._logger.error(f'Deactivating the robot controller failed: {result.error_message}')
            while not self._stop.wait(self._retry_period_s):
                result = self.ensure_active()
                if result.success:
                    with self._lock:
                        if not self._supervising:
                            return
                        self._operational = True
                        self._fault_message = ''
                    self._logger.info('Robot controller re-activated, robot is operational again')
                    self._on_recovered()
                    break
                message = result.error_message or self.UNKNOWN_FAULT_MESSAGE
                with self._lock:
                    self._fault_message = message
                self._logger.warning(f'Re-activating the robot controller failed: {message}')
                self._on_fault(message)
    # endregion internals
