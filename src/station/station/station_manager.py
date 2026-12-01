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
"""``station_manager`` lifecycle node.

Configures and activates the lifecycle nodes of a station in dependency order,
returns them to ``unconfigured`` in reverse order and reports on ``/fault`` while
any of them is not in its expected state.
"""

from __future__ import annotations

from threading import Lock

import rclpy
from pydantic import ValidationError
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import State, TransitionCallbackReturn
from rclpy.parameter import Parameter
from rclpy.publisher import Publisher
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from station.models import ManagedNodeDTO, StationManagerConfigDTO
from station_utils.autofactory_base_node import AutofactoryBaseNode
from station_utils.enums import LifecycleStateEnum
from station_utils.msg import Fault
from station_utils.services.node_manager import NodeManager


class StationManager(AutofactoryBaseNode):
    """Lifecycle node that brings up, supervises and tears down the station's lifecycle nodes."""

    FAULT_QOS = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    
    def __init__(self, node_name: str = 'station_manager') -> None:
        """Declare the parameters; resources are created by lifecycle transitions."""
        super().__init__(node_name)
        self.declare_parameter(
            'nodes.names',
            Parameter.Type.STRING_ARRAY,
            ParameterDescriptor(
                description='Fully-qualified names of the managed lifecycle nodes, in the order they are '
                'configured and activated; dependencies must come first.',
            ),
        )
        self.declare_parameter(
            'nodes.expected_state',
            Parameter.Type.INTEGER_ARRAY,
            ParameterDescriptor(
                description="Lifecycle state id each node of 'nodes.names' must be in once this node is active: "
                '2 (inactive) or 3 (active).',
            ),
        )

        self._config: StationManagerConfigDTO | None = None
        self._managers: list[NodeManager] = []
        self._state_handles: list[tuple[NodeManager, int]] = []

        # Guards the fault state and the publisher, which state callbacks use from executor threads.
        self._fault_lock = Lock()
        self._fault_publisher: Publisher | None = None
        self._faulty_nodes: dict[str, str] = {}
        self._fault_active = False

    # region lifecycle transitions
    def on_configure(self, state: State) -> TransitionCallbackReturn:
        """Validate the parameters into a frozen configuration and create one manager per node."""
        try:
            config = StationManagerConfigDTO.from_parameters(
                list(self.get_parameter('nodes.names').value or []),
                list(self.get_parameter('nodes.expected_state').value or []),
            )
        except ValidationError as error:
            for item in error.errors():
                location = '.'.join(str(part) for part in item['loc'])
                self.get_logger().error(f"Invalid parameters '{location}': {item['msg']}")
            self._publish_transition_error('Invalid parameters: ' + '; '.join(item['msg'] for item in error.errors()))
            return TransitionCallbackReturn.FAILURE
        except ValueError as error:
            self.get_logger().error(f'Invalid parameters: {error}')
            self._publish_transition_error(f'Invalid parameters: {error}')
            return TransitionCallbackReturn.FAILURE

        self._config = config
        self._managers = [NodeManager(self, node.name) for node in config.nodes]
        self.get_logger().info(f'Configured: {config}')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        """Configure and activate the managed nodes one by one; roll back if one fails."""
        config = self._config
        if config is None:
            self.get_logger().error('Activation failed: node is not configured')
            self._publish_transition_error('Activation failed: node is not configured')
            return TransitionCallbackReturn.FAILURE

        succeeded: list[NodeManager] = []
        for node, manager in zip(config.nodes, self._managers, strict=True):
            operation, error = self._bring_up(node, manager)
            if operation is not None:
                message = (
                    f'Station activation failed because activating "{node.name}" node failed. '
                    f'Node "{node.name}" failed to {operation}: {error}. Please contact station technician.'
                )
                self.get_logger().error(message)
                self._publish_transition_error(message)
                self._roll_back(succeeded)
                return TransitionCallbackReturn.FAILURE
            succeeded.append(manager)

        self._start_monitoring()
        self.get_logger().info('Activated')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        """Return all managed nodes to ``unconfigured`` in reverse order, whatever fails."""
        self._stop_monitoring()
        failures = self._roll_back(self._managers)
        if failures:
            # The node stays active after a failed deactivation, so supervision must go on.
            self._start_monitoring()
            message = f'Deactivation incomplete: {"; ".join(failures)}'
            self.get_logger().error(message)
            self._publish_transition_error(message)
            return TransitionCallbackReturn.FAILURE
        self.get_logger().info('Deactivated')
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        """Drop the configuration and the node managers."""
        self._release()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        """Shut down the managed nodes (best effort, reverse order) and release everything."""
        self._stop_monitoring()
        for manager in reversed(self._managers):
            result = manager.shutdown()
            if not result.success:
                self.get_logger().error(f'Shutdown of {manager.node_name} failed: {result.error_message}')
        self._release()
        return TransitionCallbackReturn.SUCCESS
    # endregion lifecycle transitions

    # region node handling
    def _bring_up(self, node: ManagedNodeDTO, manager: NodeManager) -> tuple[str | None, str]:
        """Configure and, if expected active, activate one node.

        :returns: ``(None, '')`` on success, otherwise the failed operation and its reason.
        """
        error = self._transition(manager, manager.configure)
        if error is not None:
            return 'configure', error
        if node.expected_state == LifecycleStateEnum.ACTIVE:
            error = self._transition(manager, manager.activate)
            if error is not None:
                return 'activate', error
        return None, ''

    def _transition(self, manager: NodeManager, request) -> str | None:
        """Request a transition; on failure return the node's own ``/transition_error`` text if it sent one."""
        # Enabling the monitor starts from an empty error list.
        manager.monitor_transition_errors(True)
        try:
            result = request()
            if result.success:
                return None
            errors = manager.transition_errors
            return errors[0].message if errors else result.error_message
        finally:
            manager.monitor_transition_errors(False)

    def _roll_back(self, managers: list[NodeManager]) -> list[str]:
        """Return ``managers`` to ``unconfigured`` in reverse order; never stops at a failure.

        :returns: One description per node that could not be returned.
        """
        failures: list[str] = []
        for manager in reversed(managers):
            error = self._return_to_unconfigured(manager)
            if error is not None:
                self.get_logger().error(f'Could not return {manager.node_name} to unconfigured: {error}')
                failures.append(f'{manager.node_name}: {error}')
        return failures

    def _return_to_unconfigured(self, manager: NodeManager) -> str | None:
        """Deactivate and clean up a node as far as its current state requires.

        :returns: ``None`` on success, otherwise the reason.
        """
        current = manager.get_state()
        if not current.success:
            return current.error_message
        node_state = current.state
        if node_state == LifecycleStateEnum.ACTIVE:
            result = manager.deactivate()
            if not result.success:
                return result.error_message
            node_state = LifecycleStateEnum.INACTIVE
        if node_state == LifecycleStateEnum.INACTIVE:
            result = manager.cleanup()
            return None if result.success else result.error_message
        if node_state == LifecycleStateEnum.UNCONFIGURED:
            return None
        return f'node is {node_state.value}'

    def _release(self) -> None:
        for manager in self._managers:
            manager.destroy()
        self._managers = []
        self._config = None
    # endregion node handling

    # region fault supervision
    def _start_monitoring(self) -> None:
        """Create the ``/fault`` publisher and watch the managed nodes for unexpected states."""
        config = self._config
        if config is None:
            return
        with self._fault_lock:
            self._faulty_nodes = {}
            self._fault_active = False
            self._fault_publisher = self.create_publisher(Fault, "/fault", self.FAULT_QOS)
        for node, manager in zip(config.nodes, self._managers, strict=True):
            handle = manager.register_state_callback(
                lambda observed, node=node: self._on_node_state(node, observed)
            )
            self._state_handles.append((manager, handle))
        # State callbacks only report changes; check the state the nodes are in right now.
        for node, manager in zip(config.nodes, self._managers, strict=True):
            current = manager.get_state()
            self._on_node_state(node, current.state if current.success else LifecycleStateEnum.OFFLINE)

    def _stop_monitoring(self) -> None:
        """Stop watching the managed nodes and remove the ``/fault`` publisher."""
        for manager, handle in self._state_handles:
            manager.unregister_state_callback(handle)
        self._state_handles = []
        with self._fault_lock:
            if self._fault_publisher is not None:
                self.destroy_publisher(self._fault_publisher)
                self._fault_publisher = None
            self._faulty_nodes = {}
            self._fault_active = False

    def _on_node_state(self, node: ManagedNodeDTO, observed: LifecycleStateEnum) -> None:
        """Publish ``True`` when the first node leaves its expected state and ``False`` when all are back."""
        with self._fault_lock:
            if self._fault_publisher is None:
                return
            if observed == node.expected_state:
                self._faulty_nodes.pop(node.name, None)
            else:
                self._faulty_nodes[node.name] = (
                    f'Node "{node.name}" is {observed.value}, expected {node.expected_state.value}'
                )

            if self._faulty_nodes and not self._fault_active:
                source_node, message = next(iter(self._faulty_nodes.items()))
                self._publish_fault(True, message, source_node)
            elif not self._faulty_nodes and self._fault_active:
                self._publish_fault(False, '', '')

    def _publish_fault(self, fault: bool, message: str, source_node: str) -> None:
        """Publish the fault state; the caller holds ``_fault_lock`` and the publisher exists."""
        msg = Fault()
        msg.fault = fault
        msg.message = message
        msg.source_node = source_node
        self._fault_publisher.publish(msg)
        self._fault_active = fault
        if fault:
            self.get_logger().error(f'Fault: {message}')
        else:
            self.get_logger().info('Fault resolved')
    # endregion fault supervision


def main(args: list[str] | None = None) -> None:
    """Spin the node on a multi-threaded executor until shutdown."""
    rclpy.init(args=args)
    node = StationManager()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
